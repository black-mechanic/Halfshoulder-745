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

extern void Collect_Shared_Data_M4(void);
extern void Start_SPI2_TX_Interrupt(void);
extern void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi);
extern void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi);

//extern void Update_TX_Packet_Data(void);
//extern void M4_SPI2_Master_Send_Packet(void);
//void Send_SPI_Packet(void);


#endif /* INC_SPI_SERVICE_H_ */
