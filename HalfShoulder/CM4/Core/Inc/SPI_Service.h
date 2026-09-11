/*
 * SPI_Service.h
 *
 *  Created on: 7 сент. 2026 г.
 *      Author: oav
 */

#ifndef INC_SPI_SERVICE_H_
#define INC_SPI_SERVICE_H_


typedef struct {
    CellState_t cells[16]; // Массив из 16 ячеек (64 байта)
    uint8_t res1;          // Резерв 1
    uint8_t res2;          // Резерв 2
    uint8_t res3;          // Резерв 3
    uint8_t packet_crc;    // Байт под CRC-8 (68-й байт)
} Packet_t;

extern void Update_TX_Packet_Data(void);
extern void M7_SPI2_Master_Send_Packet(void);
void Send_SPI_Packet(void);


#endif /* INC_SPI_SERVICE_H_ */
