/*
 * UART_service.c
 *
 *  Created on: 15 июл. 2026 г.
 *      Author: oav
 */

#include "main.h"
#include <stdio.h>
#include "UART_service.h"

// Размер буфера FIFO (обязательно степень двойки: 256, 512, 1024)
#define TX_FIFO_SIZE  2048

static char tx_fifo[TX_FIFO_SIZE];
static volatile uint32_t fifo_head = 0;
static volatile uint32_t fifo_tail = 0;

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

#define BATCH_SIZE 16
// Внешний или глобальный массив, откуда функция берет актуальные 16 пар данных
//extern CellState_t cell_array[BATCH_SIZE];

// Быстрая вспомогательная функция для перевода uint8_t в строку без snprintf
// Возвращает количество записанных символов
static inline int fast_itoa(char *dst, uint8_t val) {
    if (val >= 100) {
        dst[0] = '0' + (val / 100);
        dst[1] = '0' + ((val / 10) % 10);
        dst[2] = '0' + (val % 10);
        return 3;
    } else if (val >= 10) {
        dst[0] = '0' + (val / 10);
        dst[1] = '0' + (val % 10);
        return 2;
    } else {
        dst[0] = '0' + val;
        return 1;
    }
}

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
