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
//volatile SharedMemory_t shared_data __attribute__((section(".SHARE_SRAM4"), aligned(4)));

uint32_t NoPause_counters[TOTAL_CHANNELS] = {0};
uint32_t BadPulse_counters[TOTAL_CHANNELS] = {0};
uint32_t BadLastPulse_counters[TOTAL_CHANNELS] = {0};
uint32_t Overrun_M7_counters[TOTAL_CHANNELS] = {0};
uint32_t GoodAttempt_counters[TOTAL_CHANNELS] = {0};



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
#pragma GCC optimize ("O3")

__attribute__((section(".RamFunc")))
void Process_Single_Channel_DMA_16(uint8_t ch, uint8_t local_ch)
{
    // Читаем из 16-битного буфера
	uint16_t* ch_raw_data = &dma_buffers_16[local_ch][0];

    int16_t pause_idx = -1;
    const uint16_t pause_valid_threshold = 550U;
    const uint16_t pause_max_threshold = 850U;

    const uint16_t pulse_valid_threshold = 195U;
    const uint16_t pulse_delta = 10U;

    // 2. Ищем первую паузу в этой пачке
    for (int i = 0; i < (DMA_RAW_BUF_SIZE - 1); i++)
    {
        // Разность uint16_t автоматически корректно обрабатывает переполнение счетчика 0xFFFF -> 0x0000
    	uint16_t pause = (uint16_t)(ch_raw_data[i + 1] - ch_raw_data[i]);
        if (pause >= pause_valid_threshold && pause <= pause_max_threshold)
        {
            pause_idx = i + 1;
            break;
        }
    }

    if (pause_idx == -1){
        NoPause_counters[ch]++;
        return;
    }

    if ((pause_idx + 24) > DMA_RAW_BUF_SIZE){ return; }

    // 3. Декодируем 12 импульсов в 4 байта
    uint8_t decoded_bytes[4] = {0, 0, 0, 0}; // ch — на нулевой позиции
    decoded_bytes[0] = ch;
    uint16_t R_edge = ch_raw_data[pause_idx];

    for (int p = 0; p < 11; p++)
    {
        uint16_t Next_R_edge = ch_raw_data[pause_idx + (p * 2) + 2];

        // Проверка периода в рамках 16-битной арифметики
        if ((uint16_t)((Next_R_edge - R_edge) - pulse_valid_threshold) > pulse_delta) {
            BadPulse_counters[ch]++;
            return;
        }

        uint16_t F_edge = ch_raw_data[pause_idx + (p * 2) + 1];
        uint16_t PositivePulseLen = (uint16_t)(F_edge - R_edge);
        R_edge = Next_R_edge;

        uint32_t pulse_bits = delta_to_bits_lut[PositivePulseLen & 0xFF]; // Маска безопасности для LUT[256]

        uint32_t byte_idx = p >> 2;
        uint32_t bit_shift = (p & 3) * 2;
        decoded_bytes[byte_idx + 1] |= (pulse_bits << bit_shift);
    }

    uint16_t Last_F_edge = ch_raw_data[pause_idx + 23];
    uint16_t LastPositivePulseLen = (uint16_t)(Last_F_edge - R_edge);

    if (LastPositivePulseLen > 220) {
        LastPositivePulseLen = 0;
        BadLastPulse_counters[ch]++;
    }

    uint32_t bits = delta_to_bits_lut[LastPositivePulseLen & 0xFF];
    decoded_bytes[3] |= (bits << 6);

    GoodAttempt_counters[ch]++;

    // Атомарная запись в SHARED RAM (SRAM4) для ядра M4
    // Чтение регистра 2-step lock (R) автоматически пытается захватить семафор за 1 такт.
	// Если результат равен 0 — захват УСПЕШЕН.
	if ((HSEM->R[ch] & HSEM_R_LOCK) == 0)
	{
		// Атомарно пишем в общую память
		*(volatile uint32_t*)&shared_data.channels[ch] = *(uint32_t*)&decoded_bytes;
		__DSB(); // Выталкиваем транзакцию на шину

		// Быстрое освобождение: пишем наш Core ID (для M7 это всегда 3) и Process ID (0)
		HSEM->R[ch] = (3U << HSEM_R_COREID_Pos);
	}
//    if (HAL_HSEM_Take(ch, 0) == HAL_OK)
//    {
//        *(volatile uint32_t*)&shared_data.channels[ch] = *(uint32_t*)&decoded_bytes;
//        __DSB();
//        HAL_HSEM_Release(ch, 0);
//    }
    else
    {
        Overrun_M7_counters[ch]++;
    }
}
#pragma GCC pop_options


#pragma GCC push_options
#pragma GCC optimize ("O3")

__attribute__((section(".RamFunc")))
void Process_Single_Channel_DMA_32(uint8_t ch, uint8_t local_ch)
{
    // Читаем из 32-битного буфера
	uint32_t* ch_raw_data = &dma_buffers_32[local_ch][0];

    int16_t pause_idx = -1;
    const uint32_t pause_valid_threshold = 550U;
    const uint32_t pause_max_threshold = 850U;

    const uint32_t pulse_valid_threshold = 195U;
    const uint32_t pulse_delta = 10U;

    // 2. Ищем первую паузу в этой пачке
    for (int i = 0; i < (DMA_RAW_BUF_SIZE - 1); i++)
    {
        uint32_t pause = ch_raw_data[i + 1] - ch_raw_data[i];
        if (pause >= pause_valid_threshold && pause <= pause_max_threshold)
        {
            pause_idx = i + 1;
            break;
        }
    }

    if (pause_idx == -1){
        NoPause_counters[ch]++;
        return;
    }

    if ((pause_idx + 24) > DMA_RAW_BUF_SIZE){ return; }

    // 3. Декодируем 12 импульсов в 4 байта
    uint8_t decoded_bytes[4] = {0, 0, 0, 0};
    decoded_bytes[0] = ch;
    uint32_t R_edge = ch_raw_data[pause_idx];

    for (int p = 0; p < 11; p++)
    {
        uint32_t Next_R_edge = ch_raw_data[pause_idx + (p * 2) + 2];

        if ((uint32_t)((Next_R_edge - R_edge) - pulse_valid_threshold) > pulse_delta) {
            BadPulse_counters[ch]++;
            return;
        }

        uint32_t F_edge = ch_raw_data[pause_idx + (p * 2) + 1];
        uint32_t PositivePulseLen = F_edge - R_edge;
        R_edge = Next_R_edge;

        uint32_t pulse_bits = delta_to_bits_lut[PositivePulseLen & 0xFF];

        uint32_t byte_idx = p >> 2;
        uint32_t bit_shift = (p & 3) * 2;
        decoded_bytes[byte_idx + 1] |= (pulse_bits << bit_shift);
    }

    uint32_t Last_F_edge = ch_raw_data[pause_idx + 23];
    uint32_t LastPositivePulseLen = Last_F_edge - R_edge;

    if (LastPositivePulseLen > 200) {
        LastPositivePulseLen = 0;
        BadLastPulse_counters[ch]++;
    }

    uint32_t bits = delta_to_bits_lut[LastPositivePulseLen & 0xFF];
    decoded_bytes[3] |= (bits << 6);

    GoodAttempt_counters[ch]++;

    // Атомарный выстрел в ТУ ЖЕ САМУЮ общую память shared_data
	if ((HSEM->R[ch] & HSEM_R_LOCK) == 0)
	{
		// Атомарно пишем в общую память
		*(volatile uint32_t*)&shared_data.channels[ch] = *(uint32_t*)&decoded_bytes;
		__DSB(); // Выталкиваем транзакцию на шину

		// Быстрое освобождение: пишем наш Core ID (для M7 это всегда 3) и Process ID (0)
		HSEM->R[ch] = (3U << HSEM_R_COREID_Pos);
	}
//    if (HAL_HSEM_Take(ch, 0) == HAL_OK)
//    {
//        *(volatile uint32_t*)&shared_data.channels[ch] = *(uint32_t*)&decoded_bytes;
//        __DSB();
//        HAL_HSEM_Release(ch, 0);
//    }
    else
    {
    	Overrun_M7_counters[ch]++;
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
