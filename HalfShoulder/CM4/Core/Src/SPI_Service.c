/*
 * SPI_Service.c
 *
 *  Created on: 7 сент. 2026 г.
 *      Author: oav
 */

#include "main.h"
#include "crc.h"
#include "spi.h"
#include <string.h>
#include "SPI_Service.h"
#include "Issues_checking.h"


// Локальный буфер, куда M4 собирает стабильный срез данных перед отправкой по SPI
__attribute__((aligned(4))) Packet_t tx_buffers[2];


volatile uint8_t write_idx = 0;      // Индекс буфера, в который сейчас пишет M4
volatile uint8_t ready_idx = 0;      // Индекс буфера, готового к отправке
volatile uint8_t has_ready_data = 0; // 1 = подготовлен свежий пакет, ждет освобождения SPI
volatile uint8_t spi_busy = 0;       // 1 = SPI сейчас ведет передачу

// Отладочные переменные для статистики
volatile uint32_t channel_m4_skipped_counters[16] = {0};


void Init_Buffers_M4(void)
{
    memset(tx_buffers, 0, sizeof(tx_buffers));
    for (uint8_t b = 0; b < 2; b++)
    {
        for (uint8_t ch = 0; ch < 16; ch++)
        {
            tx_buffers[b].cells[ch].Indx = ch;
            tx_buffers[b].cells[ch].State = 0x80;
        }
        tx_buffers[b].res1 = 0x55;
        tx_buffers[b].res2 = 0xAA;
        tx_buffers[b].spi_sync = 0xA5;
    }
    has_ready_data = 0;
    spi_busy = 0;
}

// =========================================================================
// 1. ОТПРАВКА ГОТОВОГО ПАКЕТА (если прошлый SPI-обмен только что завершился)
// =========================================================================
void Start_SPI2_Packet_Transmission(void)
{
	if (has_ready_data && !spi_busy)
	{
		//TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin << 16; Подхват собранных данных < 300nS
		spi_busy = 1;
		has_ready_data = 0;

		if (HAL_SPI_Transmit_IT(&hspi2, (uint8_t*)&tx_buffers[ready_idx], sizeof(Packet_t)) != HAL_OK)
		{
			spi_busy = 0;
		}
		//TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin;	// Start -> Int 32uS
	}
}

// =========================================================================
// 2. ПОДГОТОВКА НОВОГО ПАКЕТА (выполняется параллельно с работой SPI)
// =========================================================================
void Collect_Shared_Data_M4(void)
{
	if (!has_ready_data)
	{
		//TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin << 16;
		uint8_t cur = write_idx;
		uint8_t prev = cur ^ 1;

		// Копируем прошлый пакет для сохранения логики Keep Last при пропуске семафоров
		memcpy(&tx_buffers[cur], &tx_buffers[prev], sizeof(Packet_t));

		// Сбор данных по 16 каналам из SRAM4 (0x38000000)
		for (uint8_t ch = 0; ch < 16; ch++)
		{
			if (HAL_HSEM_Take(ch, 0) == HAL_OK)
			{
				uint32_t raw_data = *(volatile uint32_t*)&shared_data.channels[ch];
				__DMB();
				HAL_HSEM_Release(ch, 0);

				*(uint32_t*)&tx_buffers[cur].cells[ch] = raw_data;
			}
			else
			{
				channel_m4_skipped_counters[ch]++;
			}
		}

		tx_buffers[cur].res1 = 0x55;
		tx_buffers[cur].res2 = 0xAA;
		tx_buffers[cur].spi_sync = 0xA5;

		// Сортировка графом Бэтчера
		// Сортируем ячейки по возрастанию значений напряжениям
		//CellState_t* sort_cells = tx_buffers[cur].cells;
		//M4_Sort_FastCells(sort_cells);

		// Проверка на аварийные значения (при аварии зависает внутри, ниже не пойдет)
		//Overload_based_on_max_checks(sort_cells);

		// Программный расчет CRC-8 по 68 байтам пакета
		tx_buffers[cur].packet_crc = 0; // Обнуляем для расчета
		uint32_t crc_result = HAL_CRC_Calculate(&hcrc, (uint32_t*)&tx_buffers[cur], sizeof(Packet_t)/4);
		tx_buffers[cur].packet_crc = (uint8_t)(crc_result & 0xFF);

		// Переключаем индексы: текущий буфер готов к отправке, M4 переходит на второй
		ready_idx = cur;
		write_idx = cur ^ 1;
		//has_ready_data = 1;
		//TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin;	// Занимает 44uS. Период 50uS.
	}
}

// Функция обратного вызова окончания передачи.
// HAL сам вызовет её из своего прерывания, когда зафиксирует аппаратный флаг EOT (End of Transfer).
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI2)
    {
        spi_busy = 0;
        //TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin << 16;	// Start -> Int 32uS
    }
}

// Колбэк на случай аппаратной ошибки (Overrun/Underrun)
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI2)
    {
    	spi_busy = 0; // Сбрасываем флаг, чтобы не повесить систему

        #ifdef DEBUG
        __NOP();
        //__asm("BKPT #0"); // Точка останова для отладки в Live Watch
        #endif
    }
}

// Быстрый алгоритм сортировки ячеек
// Сохраняем текущие настройки компилятора
#pragma GCC push_options
#pragma GCC optimize ("O3")

#define SWAP_UDC(A, B) do { \
    uint32_t keyA = (A >> 8) & 0xFF; \
    uint32_t keyB = (B >> 8) & 0xFF; \
    if (keyA > keyB) {               \
        uint32_t tmp = A;            \
        A = B;                       \
        B = tmp;                     \
    }                                \
} while(0)

__attribute__((section(".RamFunc"), noinline))
void M4_Sort_FastCells(CellState_t* cell_array)
{
    uint32_t* r = (uint32_t*)cell_array;

// Загрузка 16 структур в регистры процессора
	uint32_t c0  = r[0];  uint32_t c1  = r[1];  uint32_t c2  = r[2];  uint32_t c3  = r[3];
	uint32_t c4  = r[4];  uint32_t c5  = r[5];  uint32_t c6  = r[6];  uint32_t c7  = r[7];
	uint32_t c8  = r[8];  uint32_t c9  = r[9];  uint32_t c10 = r[10]; uint32_t c11 = r[11];
	uint32_t c12 = r[12]; uint32_t c13 = r[13]; uint32_t c14 = r[14]; uint32_t c15 = r[15];

    // --- ПОЛНЫЙ ЭТАЛОННЫЙ ГРАФ БЭТЧЕРА (63 ОПЕРАЦИИ) ---
    SWAP_UDC(c0, c1);   SWAP_UDC(c2, c3);   SWAP_UDC(c0, c2);   SWAP_UDC(c1, c3);
    SWAP_UDC(c1, c2);   SWAP_UDC(c4, c5);   SWAP_UDC(c6, c7);   SWAP_UDC(c4, c6);
    SWAP_UDC(c5, c7);   SWAP_UDC(c5, c6);   SWAP_UDC(c0, c4);   SWAP_UDC(c2, c6);
    SWAP_UDC(c2, c4);   SWAP_UDC(c1, c5);   SWAP_UDC(c3, c7);   SWAP_UDC(c3, c5);
    SWAP_UDC(c1, c2);   SWAP_UDC(c3, c4);   SWAP_UDC(c5, c6);   SWAP_UDC(c8, c9);
    SWAP_UDC(c10, c11); SWAP_UDC(c8, c10);  SWAP_UDC(c9, c11);  SWAP_UDC(c9, c10);
    SWAP_UDC(c12, c13); SWAP_UDC(c14, c15); SWAP_UDC(c12, c14); SWAP_UDC(c13, c15);
    SWAP_UDC(c13, c14); SWAP_UDC(c8, c12);  SWAP_UDC(c10, c14); SWAP_UDC(c10, c12);
    SWAP_UDC(c9, c13);  SWAP_UDC(c11, c15); SWAP_UDC(c11, c13); SWAP_UDC(c9, c10);
    SWAP_UDC(c11, c12); SWAP_UDC(c13, c14); SWAP_UDC(c0, c8);   SWAP_UDC(c4, c12);
    SWAP_UDC(c4, c8);   SWAP_UDC(c2, c10);  SWAP_UDC(c6, c14);  SWAP_UDC(c6, c10);
    SWAP_UDC(c2, c4);   SWAP_UDC(c6, c8);   SWAP_UDC(c10, c12); SWAP_UDC(c1, c9);
    SWAP_UDC(c5, c13);  SWAP_UDC(c5, c9);   SWAP_UDC(c3, c11);  SWAP_UDC(c7, c15);
    SWAP_UDC(c7, c11);  SWAP_UDC(c3, c5);   SWAP_UDC(c7, c9);   SWAP_UDC(c11, c13);
    SWAP_UDC(c1, c2);   SWAP_UDC(c3, c4);   SWAP_UDC(c5, c6);   SWAP_UDC(c7, c8);
    SWAP_UDC(c9, c10);  SWAP_UDC(c11, c12); SWAP_UDC(c13, c14);

// Выгрузка полностью отсортированных результатов обратно в RAM
	r[0]  = c0;  r[1]  = c1;  r[2]  = c2;  r[3]  = c3;
	r[4]  = c4;  r[5]  = c5;  r[6]  = c6;  r[7]  = c7;
	r[8]  = c8;  r[9]  = c9;  r[10] = c10; r[11] = c11;
	r[12] = c12; r[13] = c13; r[14] = c14; r[15] = c15;
}
#undef SWAP_UDC
#pragma GCC pop_options
