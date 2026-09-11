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

void M7_SPI2_Master_Send_Packet(void);
// Буфер для отправки, выровнен по границе 32 бит для DMA

__attribute__((aligned(4),section(".RAM_D2_DMA"))) Packet_t tx_packet = {0};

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
    tx_packet.cells[0].Indx = 0xA5;
    tx_packet.packet_crc = 0;
    uint32_t crc_result = HAL_CRC_Calculate(&hcrc, (uint32_t*)&tx_packet, sizeof(Packet_t));
    tx_packet.packet_crc = (uint8_t)(crc_result & 0xFF);
}


void Send_SPI_Packet(void)
{
    // 1. Создаем ЛОКАЛЬНЫЙ буфер в обычном стеке процессора (чистые 68 байт)
    // С обычной памятью стека функция HAL_SPI_Transmit работает со скоростью света и без сбоев шины
    __attribute__((aligned(4))) Packet_t local_buffer;

    // 2. Заполняем маркер и CRC в глобальной tx_packet (как обычно)
//    tx_packet.cells.Indx = 0xA5;
//    tx_packet.packet_crc = 0;
//    uint32_t crc_result = HAL_CRC_Calculate(&hcrc, (uint32_t*)&tx_packet, sizeof(Packet_t));
//    tx_packet.packet_crc = (uint8_t)(crc_result & 0xFF);

    // 3. МГНОВЕННОЕ КОПИРОВАНИЕ
    // Копируем готовый пакет из RAM D2 в локальный буфер стека.
    // Так как оптимизация -O2 включена, процессор M7 сделает это за пару тактов через регистры
    local_buffer = tx_packet;

    // 4. СТАНДАРТНАЯ ОТПРАВКА ЧЕРЕЗ HAL
    // Передаем локальный буфер. HAL сам настроит CR2, IFCR, SPE, CSTART и побайтово всё отправит.
    // Таймаут 10 мс — более чем достаточно для 68 байт.
    if (HAL_SPI_Transmit(&hspi2, (uint8_t*)&local_buffer, sizeof(Packet_t), 10) != HAL_OK)
    {
        // Если что-то пошло не так (например, задержка на линии), HAL сам сбросит все ошибки.
        // Мы можем просто зафиксировать ошибку в статистику: spi_tx_errors++;

        // ВНИМАНИЕ: Не вызывайте здесь Error_Handler(), чтобы прибор не завис наглухо
        // из-за случайной помехи. Просто пропускайте кадр.
    }
}

void M7_SPI2_Master_Send_Packet(void)
{
	if (HAL_SPI_Transmit(&hspi2, (uint8_t*)meas_cells, sizeof(meas_cells), 100) != HAL_OK)
	{
	/* Обработка ошибки отправки (например, если линия занята) */
		Error_Handler();
	}
}


