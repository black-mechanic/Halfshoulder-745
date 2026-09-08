/*
 * SPI_Service.c
 *
 *  Created on: 7 сент. 2026 г.
 *      Author: oav
 */

#include "crc.h"
#include "spi.h"
#include "SPI_Service.h"
#include "Received_values_parser.h"


extern CRC_HandleTypeDef hcrc;
extern SPI_HandleTypeDef hspi2; // Замените на ваш индекс SPI (например, hspi1 или hspi4)

// Буфер для отправки, выровнен по границе 32 бит для DMA

__attribute__((aligned(4),section(".RAM_D2_DMA"))) volatile Packet_t tx_packet = {0};

// Функция заполнения полезной нагрузки (вызывайте её по мере обновления данных ячеек)
void Update_TX_Packet_Data(void)
{
    for(int i = 0; i < 16; i++)
    {
        // Заполняем ваши реальные данные
        tx_packet.cells[i].Indx = i;
        tx_packet.cells[i].Udc  = meas_cells[i].Udc;
        tx_packet.cells[i].AI_1 = meas_cells[i].AI_1;
        tx_packet.cells[i].Temp = meas_cells[i].Temp; // Температура в безопасности
    }
    tx_packet.res1 = 0; // Обязательно обнуляем или используем резерв под кастомные флаги
    tx_packet.res2 = 0;
    tx_packet.res3 = 0;
}


void Send_SPI_Packet(void)
{
    // 1. Проверяем, что прошлый пакет полностью улетел (CSTART == 0)
    if ((SPI2->CR1 & SPI_CR1_CSTART) == 0)
    {
        // 2. Готовим маркер и CRC
        tx_packet.cells[0].Indx = 0xA5;
        tx_packet.packet_crc = 0;
        uint32_t crc_result = HAL_CRC_Calculate(&hcrc, (uint32_t*)&tx_packet, 17);
        tx_packet.packet_crc = (uint8_t)(crc_result & 0xFF);

        // 3. СБРОС И ИНИЦИАЛИЗАЦИЯ SPI2
        CLEAR_BIT(SPI2->CR1, SPI_CR1_SPE);
        SPI2->IFCR = 0xFFFFFFFF; // Очищаем старые флаги EOT / TXC

        // 4. КОНФИГУРАЦИЯ РАЗМЕРА И ВКЛЮЧЕНИЕ
        SPI2->CR2 = sizeof(Packet_t); // Нам нужно передать строго 68 байт

        // ВАЖНО: Выключаем TXDMAEN, так как мы пишем процессором, а не DMA
        CLEAR_BIT(SPI2->CFG1, SPI_CFG1_TXDMAEN);

        SET_BIT(SPI2->CR1, SPI_CR1_SPE);
        SET_BIT(SPI2->CR1, SPI_CR1_CSTART); // Запускаем автомат генерации клока

        // 5. ПРЯМАЯ ПОБАЙТОВАЯ ЗАПИСЬ В FIFO (Замена MDMA)
        // Массив данных tx_packet приводим к побайтовому указателю
        uint8_t *p_data = (uint8_t*)&tx_packet;

        for (uint32_t i = 0; i < sizeof(Packet_t); i++)
        {
            // Ждем, пока в FIFO SPI2 освободится место для следующего байта (флаг TXP)
            // Бит 1 (TXP) в регистре SR равен 1, когда FIFO готово принять данные
            while ((SPI2->SR & SPI_SR_TXP) == 0)
            {
                // Защита от зависания (Таймаут не нужен, так как Master сам крутит клок)
            }

            // Внимание: пишем строго байтом!
            // Приведение типа к __IO uint8_t заставляет компилятор сгенерировать
            // инструкцию STRB (Store Byte), которая корректно продвигает FIFO H7 на 1 байт
            *(__IO uint8_t *)&SPI2->TXDR = p_data[i];
        }
    }
}


