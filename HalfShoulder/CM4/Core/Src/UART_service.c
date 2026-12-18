/*
 * UART_service.c
 *
 *  Created on: 15 июл. 2026 г.
 *      Author: oav
 */

#include "main.h"
#include <stdio.h>
#include <string.h>
#include "UART_service.h"
#include "SPI_Service.h"


//------------------------ 18.12.26 ---------------------------
TxState_t tx_state = TX_IDLE;
uint8_t frame_counter = 0U; // Счётчик кадров: 0..126

//__attribute__((aligned(4)))
uint8_t voltages_part1[8] = {0}; // Первые 8 напряжений
//__attribute__((aligned(4)))
uint8_t voltages_part2[8] = {0}; // Вторые 8 напряжений

/* Флаг готовности аппаратного TXFIFO: 1 = свободен, 0 = идёт передача */
volatile uint8_t tx_fifo_ready = 1U;

/* Буфер текущего полупакета */
static LogHalfPacket_t tx_pkt;



/* Быстрый программный CRC-8 (полином 0x07, не конфликтует с аппаратным CRC для SPI) */
static uint8_t Calc_CRC8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0x00U;
    for (uint8_t i = 0U; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((crc << 1U) ^ 0x07U);
            }
            else
            {
                crc <<= 1U;
            }
        }
    }
    return crc;
}

void UART_Log_Init(void)
{
    /* Убеждаемся, что прерывание пустого FIFO выключено до начала первой передачи */
    USART3->CR1 &= ~USART_CR1_TXFEIE;
    tx_fifo_ready = 1U;
}

uint8_t UART_Log_IsTxReady(void)
{
    return tx_fifo_ready;
}

void Update_Voltages(uint8_t *voltages_part1, uint8_t *voltages_part2)
{
	voltages_part1[0] = (uint8_t)50;
	voltages_part1[1] = (uint8_t)100;
	voltages_part1[2] = (uint8_t)150;
//    // Читаем из ГОТОВОГО буфера (ready_idx), а не из рабочего (write_idx)!
//    const CellState_t *cells = tx_buffers[ready_idx].cells;
//    uint32_t w0, w1, c0, c1, c2, c3;
//
//    // --- Первые 8 напряжений (индексы 0..7) ---
//    memcpy(&c0, &cells[0], 4);
//    memcpy(&c1, &cells[1], 4);
//    memcpy(&c2, &cells[2], 4);
//    memcpy(&c3, &cells[3], 4);
//
//    w0 = ((c0 >> 8) & 0x000000FFU) |
//         ((c1)      & 0x0000FF00U) |
//         ((c2 << 8) & 0x00FF0000U) |
//         ((c3 << 16)& 0xFF000000U);
//
//    memcpy(&c0, &cells[4], 4);
//    memcpy(&c1, &cells[5], 4);
//    memcpy(&c2, &cells[6], 4);
//    memcpy(&c3, &cells[7], 4);
//
//    w1 = ((c0 >> 8) & 0x000000FFU) |
//         ((c1)      & 0x0000FF00U) |
//         ((c2 << 8) & 0x00FF0000U) |
//         ((c3 << 16)& 0xFF000000U);
//
//    memcpy(&voltages_part1[0], &w0, 4);
//    memcpy(&voltages_part1[4], &w1, 4);
//
//    // --- Вторые 8 напряжений (индексы 8..15) ---
//    memcpy(&c0, &cells[8], 4);
//    memcpy(&c1, &cells[9], 4);
//    memcpy(&c2, &cells[10], 4);
//    memcpy(&c3, &cells[11], 4);
//
//    w0 = ((c0 >> 8) & 0x000000FFU) |
//         ((c1)      & 0x0000FF00U) |
//         ((c2 << 8) & 0x00FF0000U) |
//         ((c3 << 16)& 0xFF000000U);
//
//    memcpy(&c0, &cells[12], 4);
//    memcpy(&c1, &cells[13], 4);
//    memcpy(&c2, &cells[14], 4);
//    memcpy(&c3, &cells[15], 4);
//
//    w1 = ((c0 >> 8) & 0x000000FFU) |
//         ((c1)      & 0x0000FF00U) |
//         ((c2 << 8) & 0x00FF0000U) |
//         ((c3 << 16)& 0xFF000000U);
//
//    memcpy(&voltages_part2[0], &w0, 4);
//    memcpy(&voltages_part2[4], &w1, 4);
}


uint8_t UART_Log_SendHalfPacket(uint8_t half_idx, uint8_t frame_cnt, const uint8_t *volt_8bytes)
{
    /* 1. Проверяем, что предыдущий пакет уже покинул TXFIFO */
    if ((tx_fifo_ready == 0U) || ((USART3->ISR & USART_ISR_TXFE) == 0U))
    {
        return 0U;
    }

    /* 2. Формируем пакет в памяти */
    tx_pkt.header = 0xFFU;
    tx_pkt.meta = (uint8_t)(((half_idx & 0x01U) << 7U) | (frame_cnt & 0x7FU));

    for (uint8_t i = 0U; i < 8U; i++)
    {
        tx_pkt.voltage[i] = volt_8bytes[i];
    }

    /* Считаем CRC-8 по 9 байтам (meta + 8 байт напряжений) */
    tx_pkt.crc8 = Calc_CRC8(&tx_pkt.meta, 9U);

    /* 3. Защита от прерываний (Race Condition) перед загрузкой в FIFO:
          сначала сбрасываем флаг готовности, затем пишем в TDR, и только потом разрешаем IRQ */
    tx_fifo_ready = 0U;

    const uint8_t *raw = (const uint8_t *)&tx_pkt;
    for (uint8_t i = 0U; i < sizeof(LogHalfPacket_t); i++)
    {
        USART3->TDR = raw[i];
    }

    /* 4. Разрешаем прерывание TXFEIE (сработает строго когда все 11 байт уйдут из FIFO) */
    USART3->CR1 |= USART_CR1_TXFEIE;

    return 1U;
}

/* Единственный обработчик прерывания USART3 (в stm32h7xx_it.c не дублировать!) */
void USART3_IRQHandler(void)
{
    uint32_t isr = USART3->ISR;
    uint32_t cr1 = USART3->CR1;

    /* Проверяем флаг опустошения TXFIFO (TXFE) и разрешение его прерывания (TXFEIE) */
    if (((isr & USART_ISR_TXFE) != 0U) && ((cr1 & USART_CR1_TXFEIE) != 0U))
    {
        /* Отключаем прерывание TXFEIE, так как TXFE остаётся в '1' до следующей записи в TDR */
        USART3->CR1 &= ~USART_CR1_TXFEIE;

        /* Сигнализируем в main(), что FIFO пуст и можно грузить следующий полупакет */
        tx_fifo_ready = 1U;
    }
}


//---------------------------- 18.12.26 ------------------------



//void M7_Log_Channel_Data(uint32_t channel, CellState_t cell)
//{
//    char temp_buf[96]; // Временный локальный буфер на стеке (DTCM)
//
//    // Форматируем строку: номер канала, 3 байта в HEX и сумма
//    int len = snprintf(temp_buf, sizeof(temp_buf),
////                       "CH:%02lu | Data: 0x%02X 0x%02X 0x%02X |\r\n",
////					   channel, cell.Udc, cell.AI_1, cell.Temp);
//    					":%02lu| D:0x%02X 0x%02X\r\n",
//    							   channel, cell.Udc, cell.AI_1);
//
//    if (len <= 0) return;
//
//    // Быстро копируем строку в кольцевой FIFO буфер без блокировок
//    for (int i = 0; i < len; i++) {
//        uint32_t next_head = (fifo_head + 1) & (TX_FIFO_SIZE - 1);
//        if (next_head == fifo_tail) {
//            break; // Переполнение FIFO, отбрасываем остаток строки (защита от зависания)
//        }
//        tx_fifo[fifo_head] = temp_buf[i];
//        fifo_head = next_head;
//    }
//
//    // Пинаем прерывание TX. Включение бита TXEIE заставляет USART3 войти в прерывание,
//    // если оно до этого «спало» из-за пустого буфера.
//    USART3->CR1 |= USART_CR1_TXEIE_TXFNFIE;
//}

// #define BATCH_SIZE 16
// Внешний или глобальный массив, откуда функция берет актуальные 16 пар данных
//extern CellState_t cell_array[BATCH_SIZE];


//void Logout_Channels_Data(volatile CellState_t* cell_array)
//{
//	  char temp_buf[160];
//	    int offset = 0;
//
//	    // 1. Ручная сборка строки — быстро и предсказуемо
//	    for (int i = 0; i < BATCH_SIZE; i++) {
//	        // Пишем Udc
//	        offset += fast_itoa(&temp_buf[offset], cell_array[i].Udc);
//	        temp_buf[offset++] = ' '; // пробел
//
//	        // Пишем AI_1
//	        offset += fast_itoa(&temp_buf[offset], cell_array[i].AI_1);
//	        temp_buf[offset++] = ' '; // пробел
//	    }
//
//	    // 2. Добавляем перевод строки
//	    temp_buf[offset++] = '\r';
//	    temp_buf[offset++] = '\n';
//
//	    // 3. Защита от разрыва строки (вычисляем место атомарно)
//	    uint32_t current_head = fifo_head;
//	    uint32_t current_tail = fifo_tail;
//	    uint32_t free_space = (current_tail - current_head - 1) & (TX_FIFO_SIZE - 1);
//
//	    if (free_space < (uint32_t)offset) {
//	        return; // Места нет, пропускаем пачку
//	    }
//
//	    // 4. Копируем в кольцевой буфер, но НЕ меняем глобальный fifo_head прямо сейчас!
//	    uint32_t local_head = current_head;
//	    for (int i = 0; i < offset; i++) {
//	        tx_fifo[local_head] = temp_buf[i];
//	        local_head = (local_head + 1) & (TX_FIFO_SIZE - 1);
//	    }
//
//	    // 5. АТОМАРНОЕ ОБНОВЛЕНИЕ: передаем данные обработчику прерывания одной командой
//	    fifo_head = local_head;
//
//	    // 6. Активируем прерывание
//	    USART3->CR1 |= USART_CR1_TXEIE_TXFNFIE;
//}

