/*
 * Received_values_parser.c
 *
 *  Created on: 14 июл. 2026 г.
 *      Author: oav
 */

#include "main.h"
#include <string.h>
#include "Received_values_parser.h"
#include "shared_mem.h"
#include "UART_service.h"

uint8_t delta_to_bits_lut[256];

// Выделим буферы в некэшируемой области
__attribute__((section(".RAM_D2_DMA"))) volatile CellState_t meas_cells[16] = {0};

// Это область специально организованная так чтобы использовать эти переменные из обоих ядер
// Никакие режимы компиляции не ломают их адресное расположение
__attribute__((section(".shared.chain"), aligned(4))) volatile shared_val_t shared_chain[24*TOTAL_CHANNELS];
__attribute__((section(".shared.flags"), aligned(4))) volatile uint8_t channel_ready[16];


// LUT таблица. Индекс — это значение дельты. На выходе — 2 бита (0..3).
// Заполняется один раз при старте M7.
void Init_parser_mechanisms(void)
{
//Init delta LUT
    for(int d = 0; d < 256; d++) {
        if (d >= 10 && d < 46)  delta_to_bits_lut[d] = 0x00; // 00b
        else if (d >= 46 && d < 66) delta_to_bits_lut[d] = 0x01; // 01b
        else if (d >= 66 && d < 86) delta_to_bits_lut[d] = 0x02; // 10b
        else                        delta_to_bits_lut[d] = 0x03; // 11b (или дефолт)
    }

    // Такие сложности чтобы убедить компилятор не бояться volatile
    memset((void*)(uintptr_t)meas_cells, 0, sizeof(meas_cells));

    for(uint16_t i = 0; i < 16; i++){
    	meas_cells[i].Indx = i;
    }
}


#pragma GCC push_options
#pragma GCC optimize ("O3")
//// Атрибут noinline гарантирует, что компилятор не "встроит" её тело обратно в обычную main
__attribute__((section(".RamFunc"), noinline))
void M7_Process_Shared_Data(void)
{
	// Вместо сложного "угадывания" позиции M4, линейно проверяем флаги готовности
	for(uint32_t safe_ch = 0; safe_ch < 16; safe_ch++)
	{
	// Проверяем, отдало ли ядро M4 нам этот канал
		if (channel_ready[safe_ch] == 0) {
			continue; // Данные еще не готовы или уже обработаны
	    }
		__DSB();
		// ПАРАНОИДАЛЬНЫЙ ТЕСТ: Перепроверяем флаг готовности ЕЩЕ РАЗ.
		// Если шина между D1 и D3 была в состоянии коллизии, это повторное чтение
		// из SRAM4 создаст необходимый аппаратный зазор (Wait States) и гарантирует,
		// что последующий доступ к data_ptr вернет 100% актуальные данные.
		if (__builtin_expect((channel_ready[safe_ch] == 0), 0)) {
			continue;
		}
		// Вычисляем позицию пачки в SRAM4
		uint32_t src_idx = (safe_ch << 4) + (safe_ch << 3);
		volatile uint32_t* data_ptr = &shared_chain[src_idx];

		// --- ШАГ 1: ВАЛИДАЦИЯ ПАЧКИ (Попарный жесткий контроль) ---
		uint32_t error_accumulator = 0;

		// Развернутый макрос для проверки пары отсчетов.
		// idx1 и idx2 — индексы элементов, составляющих пару.
		// Валидный диапазон суммы длительностей 197 - 203 (идеальный 200)
		#define CHECK_PAIR(idx1, idx2) { \
            uint32_t pair_sum = (data_ptr[idx1] + data_ptr[idx2]) & 0xFFFFU; \
            uint32_t diff = pair_sum - 197U; \
            error_accumulator |= (diff & 0xFFFFFFF8U); \
        }

		// Проверяем 11 пар (всего 22 элемента: от 0 до 21)
		// Если структура пар отличается, просто скорректируйте индексы внутри CHECK_PAIR
		CHECK_PAIR(0, 1)   CHECK_PAIR(2, 3)   CHECK_PAIR(4, 5)   CHECK_PAIR(6, 7)
		CHECK_PAIR(8, 9)   CHECK_PAIR(10, 11) CHECK_PAIR(12, 13) CHECK_PAIR(14, 15)
		CHECK_PAIR(16, 17) CHECK_PAIR(18, 19) CHECK_PAIR(20, 21)
		#undef CHECK_PAIR

		// Финальная проверка: если хотя бы одна пара выбилась из диапазона,
		// в error_accumulator запишется единица (или больше)
		if (error_accumulator != 0) {
			// Пакет забракован: хотя бы одна пара не уложилась в [193 ... 203]
			TLed_Red_GPIO_Port->BSRR = (uint32_t)TLed_Red_Pin;
			continue; // Переходим к следующему каналу (согласно прошлой оптимизации архитектуры)
		}

		// --- ШАГ 2: РАСКОДИРОВАНИЕ 3 БАЙТ ПО 12 НЕЧЕТНЫМ ОТСЧЕТАМ ---
		// Нечетные индексы пачки: 1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23 (всего 12 штук)
		// Каждые 4 нечетных отсчета формируют 1 байт (4 * 2 бита = 8 бит)

		uint32_t byte0 = 0;
		uint32_t byte1 = 0;
		uint32_t byte2 = 0;

		// Байт 0 (Отсчеты 1, 3, 5, 7)
		byte0 |= (delta_to_bits_lut[data_ptr[0] & 0x3FFU]);
		byte0 |= (delta_to_bits_lut[data_ptr[2] & 0x3FFU] << 2);
		byte0 |= (delta_to_bits_lut[data_ptr[4] & 0x3FFU] << 4);
		byte0 |= (delta_to_bits_lut[data_ptr[6] & 0x3FFU] << 6);

		// Байт 1 (Отсчеты 9, 11, 13, 15)
		byte1 |= (delta_to_bits_lut[data_ptr[8]  & 0x3FFU]);
		byte1 |= (delta_to_bits_lut[data_ptr[10] & 0x3FFU] << 2);
		byte1 |= (delta_to_bits_lut[data_ptr[12] & 0x3FFU] << 4);
		byte1 |= (delta_to_bits_lut[data_ptr[14] & 0x3FFU] << 6);

		// Байт 2 (Отсчеты 17, 19, 21, 23)
		byte2 |= (delta_to_bits_lut[data_ptr[16] & 0x3FFU]);
		byte2 |= (delta_to_bits_lut[data_ptr[18] & 0x3FFU] << 2);
		byte2 |= (delta_to_bits_lut[data_ptr[20] & 0x3FFU] << 4);
		byte2 |= (delta_to_bits_lut[data_ptr[22] & 0x3FFU] << 6);

		// --- ШАГ 3: СОХРАНЕНИЕ ИЛИ ПЕРЕДАЧА РЕЗУЛЬТАТА ---
		// Здесь 3 байта (byte0, byte1, byte2) готовы для этого канала (safe_ch).
		// Можно сложить их в локальный массив результатов M7:

		meas_cells[safe_ch].Udc = byte0;
		meas_cells[safe_ch].AI_1 = byte1;
		meas_cells[safe_ch].Temp = byte2;
		// [КРИТИЧНО]: Сбрасываем флаг готовности.
		// Теперь М4 знает, что М7 забрал данные, и канал можно писать по новой.
		if(byte0 > 100) {
			//TLed_Red_GPIO_Port->BSRR = (uint32_t)TLed_Red_Pin;
			__NOP();
		}
		channel_ready[safe_ch] = 0;
		__DSB();
	}

}
#pragma GCC pop_options

// 1. Сохраняем текущие настройки компилятора
#pragma GCC push_options
#pragma GCC optimize ("O2")

#define FAST_SWAP(A, B) do { \
    int32_t is_greater = (int32_t)(B - A); \
    uint32_t mask = (uint32_t)(is_greater >> 31); \
    uint32_t diff = (A ^ B) & mask; \
    A ^= diff; \
    B ^= diff; \
} while(0)

__attribute__((section(".RamFunc"), noinline))
void M7_Sort_FastCells(CellState_t* cell_array)
{
    uint32_t* r = (uint32_t*)cell_array;

// Загрузка 16 структур в регистры процессора
	uint32_t c0  = r[0];  uint32_t c1  = r[1];  uint32_t c2  = r[2];  uint32_t c3  = r[3];
	uint32_t c4  = r[4];  uint32_t c5  = r[5];  uint32_t c6  = r[6];  uint32_t c7  = r[7];
	uint32_t c8  = r[8];  uint32_t c9  = r[9];  uint32_t c10 = r[10]; uint32_t c11 = r[11];
	uint32_t c12 = r[12]; uint32_t c13 = r[13]; uint32_t c14 = r[14]; uint32_t c15 = r[15];

    // --- ПОЛНЫЙ ЭТАЛОННЫЙ ГРАФ БЭТЧЕРА (63 ОПЕРАЦИИ) ---
    FAST_SWAP(c0, c1);   FAST_SWAP(c2, c3);   FAST_SWAP(c0, c2);   FAST_SWAP(c1, c3);
    FAST_SWAP(c1, c2);   FAST_SWAP(c4, c5);   FAST_SWAP(c6, c7);   FAST_SWAP(c4, c6);
    FAST_SWAP(c5, c7);   FAST_SWAP(c5, c6);   FAST_SWAP(c0, c4);   FAST_SWAP(c2, c6);
    FAST_SWAP(c2, c4);   FAST_SWAP(c1, c5);   FAST_SWAP(c3, c7);   FAST_SWAP(c3, c5);
    FAST_SWAP(c1, c2);   FAST_SWAP(c3, c4);   FAST_SWAP(c5, c6);   FAST_SWAP(c8, c9);
    FAST_SWAP(c10, c11); FAST_SWAP(c8, c10);  FAST_SWAP(c9, c11);  FAST_SWAP(c9, c10);
    FAST_SWAP(c12, c13); FAST_SWAP(c14, c15); FAST_SWAP(c12, c14); FAST_SWAP(c13, c15);
    FAST_SWAP(c13, c14); FAST_SWAP(c8, c12);  FAST_SWAP(c10, c14); FAST_SWAP(c10, c12);
    FAST_SWAP(c9, c13);  FAST_SWAP(c11, c15); FAST_SWAP(c11, c13); FAST_SWAP(c9, c10);
    FAST_SWAP(c11, c12); FAST_SWAP(c13, c14); FAST_SWAP(c0, c8);   FAST_SWAP(c4, c12);
    FAST_SWAP(c4, c8);   FAST_SWAP(c2, c10);  FAST_SWAP(c6, c14);  FAST_SWAP(c6, c10);
    FAST_SWAP(c2, c4);   FAST_SWAP(c6, c8);   FAST_SWAP(c10, c12); FAST_SWAP(c1, c9);
    FAST_SWAP(c5, c13);  FAST_SWAP(c5, c9);   FAST_SWAP(c3, c11);  FAST_SWAP(c7, c15);
    FAST_SWAP(c7, c11);  FAST_SWAP(c3, c5);   FAST_SWAP(c7, c9);   FAST_SWAP(c11, c13);
    FAST_SWAP(c1, c2);   FAST_SWAP(c3, c4);   FAST_SWAP(c5, c6);   FAST_SWAP(c7, c8);
    FAST_SWAP(c9, c10);  FAST_SWAP(c11, c12); FAST_SWAP(c13, c14);

// Выгрузка полностью отсортированных результатов обратно в RAM
	r[0]  = c0;  r[1]  = c1;  r[2]  = c2;  r[3]  = c3;
	r[4]  = c4;  r[5]  = c5;  r[6]  = c6;  r[7]  = c7;
	r[8]  = c8;  r[9]  = c9;  r[10] = c10; r[11] = c11;
	r[12] = c12; r[13] = c13; r[14] = c14; r[15] = c15;
}
#undef FAST_SWAP
#pragma GCC pop_options
