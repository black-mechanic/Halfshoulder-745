/*
 * SPI_Service.h
 *
 *  Created on: 7 сент. 2026 г.
 *      Author: oav
 */

#ifndef INC_SPI_SERVICE_H_
#define INC_SPI_SERVICE_H_

#include "shared_mem.h"


typedef struct {
    CellState_t cells[16]; // Данные 16-ти ячеек (16 * 4 = 64 байта)
    uint8_t res1;          // Резервный байт 1
    uint8_t res2;          // Резервный байт 2
    uint8_t spi_sync;          // Резервный байт 3
    uint8_t packet_crc;    // Байт для аппаратного CRC-8 (68-й байт пакета)
} Packet_t;

extern volatile uint8_t write_idx;      // Индекс буфера, в который сейчас пишет M4
extern volatile uint8_t ready_idx;      // Индекс буфера, готового к отправке
extern volatile uint8_t has_ready_data; // 1 = подготовлен свежий пакет, ждет освобождения SPI
extern volatile uint8_t spi_busy;       // 1 = SPI сейчас ведет передачу
// Локальный буфер, куда M4 собирает стабильный срез данных перед отправкой по SPI
extern __attribute__((aligned(4))) Packet_t tx_buffers[2];

extern void Init_Buffers_M4(void);
extern void Start_SPI2_Packet_Transmission(void);
extern void Collect_Shared_Data_M4(void);

__attribute__((section(".RamFunc"), noinline)) void M4_Sort_FastCells(CellState_t* cell_array);


#endif /* INC_SPI_SERVICE_H_ */
