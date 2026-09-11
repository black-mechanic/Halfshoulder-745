/*
 * Received_values_parser.c
 *
 *  Created on: 14 июл. 2026 г.
 *      Author: oav
 */

#include "main.h"
#include <string.h>
#include "shared_mem.h"
#include "Received_values_parser.h"
#include "DMA_data_grabber.h"


// Это область специально организованная так чтобы использовать эти переменные из обоих ядер
// Никакие режимы компиляции не ломают их адресное расположение
volatile SharedMemory_t shared_data __attribute__((section(".SHARE_SRAM4"), aligned(4)));

uint32_t overrun_m7_counters[TOTAL_CHANNELS] = {0};
uint32_t overrun_lp_counters[TOTAL_CHANNELS] = {0};
uint32_t overrun_bp_counters[TOTAL_CHANNELS] = {0};
uint32_t channel_bp_counters[TOTAL_CHANNELS] = {0};
uint32_t channel_bpause_counters[TOTAL_CHANNELS] = {0};

// LUT таблица. Индекс — это значение дельты. На выходе — 2 бита (0..3).
// Заполняется один раз при старте M7.
uint8_t delta_to_bits_lut[256];

void Init_parser_mechanisms(void)
{
//Init delta LUT
    for(int d = 0; d < 256; d++) {
        if (d >= 10 && d < 46)  delta_to_bits_lut[d] = 0x00; // 00b
        else if (d >= 46 && d < 66) delta_to_bits_lut[d] = 0x01; // 01b
        else if (d >= 66 && d < 86) delta_to_bits_lut[d] = 0x02; // 10b
        else                        delta_to_bits_lut[d] = 0x03; // 11b (или дефолт)
    }
}

#pragma GCC push_options
#pragma GCC optimize ("O3") // Включаем максимальную скорость и развертывание циклов
__attribute__((section(".RamFunc")))
// Мы определили, что half == 0 — это строго M0AR (Пинг), а half == 1 — это строго M1AR (Понг),
// адресация внутри функции обработки пачки на M7 должна жестко это отражать:
void Process_Single_Channel_DMA(uint8_t ch, uint8_t half)
{
	// 1. Вычисляем указатель на сырые данные ТОЛЬКО для этого канала и этой половины
	uint32_t* ch_raw_data = &dma_buffers[half][ch * DMA_RAW_BUF_SIZE];

// Число импульсов таймера на частоте 200МГц для длительности паузы 3.5мкСек ~700
	int16_t pause_idx = -1;     // Если не нашли, то -1
	const uint32_t pause_valid_threshold = 700U; // Порог обнаружения паузы
	const uint32_t pause_delta = 100U;			// Максимальная пауза 800

	const uint32_t pulse_valid_threshold = 195U; // Порог обнаружения периода
	const uint32_t pulse_delta = 10U;			// Максимально для периода 205

	// 2. Ищем первую паузу в этой пачке
	for (int i = 0; i < (DMA_RAW_BUF_SIZE - 1); i++)
	{
		uint32_t pause = ch_raw_data[i + 1] - ch_raw_data[i];
		if ((uint32_t)(pause - pause_valid_threshold) <= pause_delta)	// Соглашаемся с погрешностью от 700 до 800 импульсов
		{
			pause_idx = i + 1; // Позиция, откуда начинаются полезные данные
			break;             // МГНОВЕННО выходим из цикла поиска! Пауза найдена!
		}
	}
	// Если буфер докрутился до конца, но паузу мы так и не встретили (шум или оборванный кадр)
	if (pause_idx == -1){
		channel_bpause_counters[ch]++;
		return; }	// Выходим из прерывания этого канала, применяя парадигму Drop Old

	// Проверяем, помещаются ли физически 12 импульсов (24 отсчета фронтов/спадов) в оставшуюся часть буфера после найденной паузы
	if ((pause_idx + 24) > DMA_RAW_BUF_SIZE){ return;}	// Полезные данные обрезаны концом буфера. Выбрасываем кадр (Drop Old)

//	TLed_Red_GPIO_Port->BSRR = TLed_Red_Pin;

    // 3. Декодируем 12 импульсов в 3 байта
    uint8_t decoded_bytes[4] = {0, 0, 0, 0};
    decoded_bytes[0] = ch;
    uint32_t R_edge = ch_raw_data[pause_idx];
    for (int p = 0; p < 11; p++)	// В цикле крутим на 1 пару меньше т.к. последняя пара не полная и не даёт проверку на 200
    {
    	uint32_t Next_R_edge = (ch_raw_data[pause_idx + (p * 2) + 2]);

    	if((uint32_t)((Next_R_edge - R_edge) - pulse_valid_threshold) > pulse_delta) {
    		uint32_t bpulse = Next_R_edge - R_edge;
    		overrun_bp_counters[ch]++;
    		__NOP();
    		return;
    	}	// Выходим из прерывания. В пакете испорченный импульс

    	uint32_t F_edge = ch_raw_data[pause_idx + (p * 2) + 1];

    	uint32_t PositivePulseLen = (F_edge - R_edge) ;
    	R_edge = Next_R_edge;	// Подготовка к следующей итерации

    	// Мгновенное чтение из L1-кэша за 1 такт
		uint32_t pulse_bits = delta_to_bits_lut[PositivePulseLen];

		// --- МАГИЯ ОПТИМИЗАЦИИ ПОД CORTEX-M7 ---
		// Компилятор превратит это в две быстрейшие инструкции: LSR и AND (всего 2 такта)
		uint32_t byte_idx = p >> 2;			// p >> 2  — это p разделить на 4 (дает индексы байт: 0, 1, 2)
		uint32_t bit_shift = (p & 3) * 2;	// p & 3   — это остаток от деления на 4 (дает 0, 1, 2, 3)
		decoded_bytes[byte_idx+1] |= (pulse_bits << bit_shift);
	}
    uint32_t Last_F_edge = ch_raw_data[pause_idx + 23];
    uint32_t LastPositivePulseLen = Last_F_edge - R_edge; // Спад(23) - Подъем(22)
    if(LastPositivePulseLen > 220){
    	__NOP();
    	LastPositivePulseLen = 0;
    	overrun_lp_counters[ch]++;
    }else{
    	__NOP();
    }
    uint32_t bits = delta_to_bits_lut[LastPositivePulseLen];
    decoded_bytes[3] |= (bits << 6); // Импульс 11 -> Байт 3 (Temp)

    if(ch == 2){
    	__NOP();
    }
    channel_bp_counters[ch]++;
	// Неблокирующий атомарный выстрел в общую память обмена с M4
	if (HAL_HSEM_Take(ch, 0) == HAL_OK)
	{
		*(volatile uint32_t*)&shared_data.channels[ch] = *(uint32_t*)&decoded_bytes;
		__DSB(); // Выталкиваем транзакцию на системную шину из буферов записи ядра M7
		HAL_HSEM_Release(ch, 0);
	}
    else
    {
        // Семафор занят ядром M4 (он как раз в эту микросекунду формирует SPI пакет).
        // Срабатывает правило Drop Old: мы просто выходим.
        // Данные обновятся при следующем прерывании этого же DMA.
        overrun_m7_counters[ch]++;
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
