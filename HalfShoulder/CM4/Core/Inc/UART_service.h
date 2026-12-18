/*
 * UART_service.h
 *
 *  Created on: 15 июл. 2026 г.
 *      Author: oav
 */

#ifndef INC_UART_SERVICE_H_
#define INC_UART_SERVICE_H_

#include <stdint.h>
#include "stm32h7xx.h"

/* Упакованная структура полупакета ровно на 11 байт */
typedef struct __attribute__((packed))
{
    uint8_t header;      // 0xFF
    uint8_t meta;        // Бит 7: полупакет (0 или 1), Биты 6..0: счётчик (0..126)
    uint8_t voltage[8];  // 8 значений напряжения (0x00..0xA0)
    uint8_t crc8;        // CRC-8 от meta + voltage[0..7]
} LogHalfPacket_t;

_Static_assert(sizeof(LogHalfPacket_t) == 11U, "Packet size must be 11 bytes!");

/* Инициализация и проверка состояния */
void Log_Init(void);
uint8_t Log_IsTxReady(void);

/* Отправка одного полупакета (11 байт) через аппаратный TXFIFO */
uint8_t Log_SendHalfPacket(uint8_t half_idx, uint8_t frame_cnt, const uint8_t *volt_8bytes);


#endif /* INC_UART_SERVICE_H_ */
