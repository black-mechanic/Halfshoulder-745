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

/* Состояния автомата отправки двух полупакетов */
typedef enum
{
    TX_IDLE = 0,       // Ожидаем новые данные для отправки
    TX_WAIT_SECOND     // Первый полупакет отправлен, ждём освобождения FIFO для второго
} TxState_t;

//_Static_assert(sizeof(LogHalfPacket_t) == 11U, "Packet size must be 11 bytes!");

extern TxState_t tx_state;
extern uint8_t frame_counter;
//extern __attribute__((aligned(4)))
extern uint8_t voltages_part1[8]; // Первые 8 напряжений
//extern __attribute__((aligned(4)))
extern uint8_t voltages_part2[8]; // Вторые 8 напряжений

/* Инициализация и проверка состояния */
void UART_Log_Init(void);
uint8_t UART_Log_IsTxReady(void);
void Update_Voltages(uint8_t *voltages_part1, uint8_t *voltages_part2);

/* Отправка одного полупакета (11 байт) через аппаратный TXFIFO */
uint8_t UART_Log_SendHalfPacket(uint8_t half_idx, uint8_t frame_cnt, const uint8_t *volt_8bytes);


#endif /* INC_UART_SERVICE_H_ */
