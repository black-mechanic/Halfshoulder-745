/*
 * UART_service.c
 *
 *  Created on: 15 июл. 2026 г.
 *      Author: oav
 */

#include "main.h"
#include "Received_values_parser.h"
#include <stdio.h>
#include "UART_service.h"

// Размер буфера FIFO (обязательно степень двойки: 256, 512, 1024)
#define TX_FIFO_SIZE  512

static char tx_fifo[TX_FIFO_SIZE];
static volatile uint32_t fifo_head = 0;
static volatile uint32_t fifo_tail = 0;

void M7_Log_Channel_Data(uint32_t channel, CellState_t cell)
{
    char temp_buf[96]; // Временный локальный буфер на стеке (DTCM)

    // Форматируем строку: номер канала, 3 байта в HEX и сумма
    int len = snprintf(temp_buf, sizeof(temp_buf),
                       "CH:%02lu | Data: 0x%02X 0x%02X 0x%02X |\r\n",
					   channel, cell.Udc, cell.AI_1, cell.Temp);

    if (len <= 0) return;

    // Быстро копируем строку в кольцевой FIFO буфер без блокировок
    for (int i = 0; i < len; i++) {
        uint32_t next_head = (fifo_head + 1) & (TX_FIFO_SIZE - 1);
        if (next_head == fifo_tail) {
            break; // Переполнение FIFO, отбрасываем остаток строки (защита от зависания)
        }
        tx_fifo[fifo_head] = temp_buf[i];
        fifo_head = next_head;
    }

    // Пинаем прерывание TX. Включение бита TXEIE заставляет USART3 войти в прерывание,
    // если оно до этого «спало» из-за пустого буфера.
    USART3->CR1 |= USART_CR1_TXEIE_TXFNFIE;
}

void USART3_IRQHandler(void)
{
    uint32_t isr = USART3->ISR;
    uint32_t cr1 = USART3->CR1;

    // 1. Проверяем, готов ли регистр передатчика принять байт (Флаг TXE / TXFNF)
    if ((isr & USART_ISR_TXE_TXFNF) && (cr1 & USART_CR1_TXEIE_TXFNFIE))
    {
        if (fifo_head != fifo_tail)
        {
            // Берем байт из FIFO и кидаем напрямую в регистр данных USART3
            USART3->TDR = tx_fifo[fifo_tail];
            fifo_tail = (fifo_tail + 1) & (TX_FIFO_SIZE - 1);
        }
        else
        {
            // Буфер FIFO полностью пуст.
            // Выключаем прерывание TXE, чтобы процессор не зациклился в ISR.
            // Включаем прерывание TC (Transfer Complete), чтобы поймать момент ухода последнего бита.
            USART3->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
            USART3->CR1 |= USART_CR1_TCIE;
        }
    }

    // 2. Прерывание полного окончания физической передачи кадра (Линия освободилась)
    if ((isr & USART_ISR_TC) && (cr1 & USART_CR1_TCIE))
    {
        USART3->ICR = USART_ICR_TCCF;   // Сбрасываем флаг TC в железе
        USART3->CR1 &= ~USART_CR1_TCIE;  // Выключаем прерывание TC

        // Магия RS-485: В этот момент аппаратный сигнал DE на ножке PB14
        // автоматически упадет в ноль силами самого кристалла USART3!
    }
}
