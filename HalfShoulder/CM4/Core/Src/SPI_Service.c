/*
 * SPI_Service.c
 *
 *  Created on: 7 сент. 2026 г.
 *      Author: oav
 */

#include "main.h"
#include "crc.h"
#include "spi.h"
#include "SPI_Service.h"


__attribute__((aligned(4))) Packet_t tx_packet = {0};
// Локальный буфер, куда M4 собирает стабильный срез данных перед отправкой по SPI
uint8_t spi_tx_buffer[SPI_PACKET_SIZE];
// Вспомогательные переменные для фоновой отправки через прерывание SPI2
//volatile uint8_t* spi_tx_ptr = NULL;
//volatile uint32_t spi_tx_counter = 0;
volatile uint8_t  spi_tx_busy = 0; // Флаг: 1 — идет отправка, 0 — SPI свободен
// Отладочные переменные для статистики
uint32_t channel_m4_skipped_counters[16] = {0};

extern CRC_HandleTypeDef hcrc;
extern SPI_HandleTypeDef hspi2; // Замените на ваш индекс SPI (например, hspi1 или hspi4)

void Collect_Shared_Data_M4(void);
void Start_SPI2_TX_Interrupt(void);
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi);
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi);
uint8_t Software_CRC8_Calculate(const uint8_t *pBuffer, uint32_t BufferLength);


void Collect_Shared_Data_M4(void)
{
  // Забирать данные в буфер отправки можно только если предыдущая отправка SPI завершена!
  if (spi_tx_busy) { return; }

  for (uint8_t ch = 0; ch < 16; ch++)
  {
	  // Неблокирующая попытка взять семафор для канала 'ch'
	  if (HAL_HSEM_Take(ch, 0) == HAL_OK)
	  {
		  // Читаем все 4 байта за ОДНУ неделимую 32-битную транзакцию шины
		  uint32_t raw_data = *(volatile uint32_t*)&shared_data.channels[ch];

		  // Заставляем процессор завершить чтение до освобождения семафора
		  __DMB();

		  // Мгновенно отпускаем семафор, чтобы M7 не ждал
		  HAL_HSEM_Release(ch, 0);

		  // Копируем 4 байта в соответствующее смещение локального SPI-буфера
		  *(uint32_t*)&tx_packet.cells[ch] = raw_data;
		  //*(uint32_t*)&spi_tx_buffer[ch * 4] = raw_data;
	  }
	  else
	  {
		  // Семафор занят ядром M7 (идет запись прерывания прямо сейчас).
		  // Применяем парадигму: не ждем, в буфере spi_tx_buffer остаются
		  // данные от прошлого успешного опроса этого канала (Drop Old / Keep Last).
		  channel_m4_skipped_counters[ch]++;
	  }
  }

  tx_packet.res1 = 0x55; // Обязательно обнуляем или используем резерв под кастомные флаги
  tx_packet.res2 = 0xAA;
  tx_packet.res3 = 0x00;
  tx_packet.cells[0].Indx = 0xA5;
  tx_packet.packet_crc = 0;
  //uint32_t crc_result = Software_CRC8_Calculate((uint8_t*)&tx_packet, sizeof(Packet_t));
  uint32_t crc_result = HAL_CRC_Calculate(&hcrc, (uint32_t*)&tx_packet, sizeof(Packet_t)/4);
  tx_packet.packet_crc = (uint8_t)(crc_result & 0xFF);
}

void Start_SPI2_TX_Interrupt(void)
{
    if (spi_tx_busy) { return; }

    spi_tx_busy = 1;

    // Вызываем официальный неблокирующий запуск прерывания HAL.
    // Функция сама настроит FIFO, TSIZE и пнет CSTART на уровне железа STM32H7.
    if (HAL_SPI_Transmit_IT(&hspi2, (uint8_t*)&tx_packet, sizeof(tx_packet)) != HAL_OK)
    {
        // Если HAL вернул ошибку (например, SPI занят), аварийно сбрасываем флаг
        spi_tx_busy = 0;
    }
}

// Колбэк (функция обратного вызова) окончания передачи.
// HAL сам вызовет её из своего прерывания, когда зафиксирует аппаратный флаг EOT (End of Transfer).
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI2)
    {
        // Пакет физически улетел по проводу, SPI2 полностью свободен!
        spi_tx_busy = 0;
    }
}

// Колбэк на случай аппаратной ошибки (Overrun/Underrun)
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI2)
    {
        spi_tx_busy = 0; // Сбрасываем флаг, чтобы не повесить систему
        #ifdef DEBUG
        __NOP();
        //__asm("BKPT #0"); // Точка останова для отладки в Live Watch
        #endif
    }
}

uint8_t Software_CRC8_Calculate(const uint8_t *pBuffer, uint32_t BufferLength)
{
    uint8_t crc = 0xFF; // Начальное значение (DEFAULT_INIT_VALUE_ENABLE для 8-бит дает 0xFF)

    for (uint32_t i = 0; i < BufferLength; i++)
    {
        crc ^= pBuffer[i]; // Накладываем текущий байт

        for (uint8_t bit = 0; bit < 8; bit++)
        {
            if (crc & 0x80)
            {
                crc = (crc << 1) ^ 0x07; // Сдвиг и XOR с вашим полиномом 7
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}
//=============================================================================
// Функция заполнения полезной нагрузки
//void Update_TX_Packet_Data(void)
//{
//    for(int i = 0; i < 16; i++)
//    {
//        // Заполняем ваши реальные данные
//        tx_packet.cells[i].Indx = i;
//        tx_packet.cells[i].Udc  = meas_cells[i].Udc;
//        tx_packet.cells[i].AI_1 = meas_cells[i].AI_1;
//        tx_packet.cells[i].Temp = meas_cells[i].Temp; // Температура в безопасности
//    }
//    tx_packet.res1 = 0; // Обязательно обнуляем или используем резерв под кастомные флаги
//    tx_packet.res2 = 0;
//    tx_packet.res3 = 0;
//    tx_packet.cells[0].Indx = 0xA5;
//    tx_packet.packet_crc = 0;
//    uint32_t crc_result = HAL_CRC_Calculate(&hcrc, (uint32_t*)&tx_packet, sizeof(Packet_t));
//    tx_packet.packet_crc = (uint8_t)(crc_result & 0xFF);
//}
//
//
//void Send_SPI_Packet(void)
//{
//    // 1. Создаем ЛОКАЛЬНЫЙ буфер в обычном стеке процессора (чистые 68 байт)
//    // С обычной памятью стека функция HAL_SPI_Transmit работает со скоростью света и без сбоев шины
//    __attribute__((aligned(4))) Packet_t local_buffer;
//
//    // 2. Заполняем маркер и CRC в глобальной tx_packet (как обычно)
//    tx_packet.cells.Indx = 0xA5;
//    tx_packet.packet_crc = 0;
//    uint32_t crc_result = HAL_CRC_Calculate(&hcrc, (uint32_t*)&tx_packet, sizeof(Packet_t));
//    tx_packet.packet_crc = (uint8_t)(crc_result & 0xFF);
//
//    // 3. МГНОВЕННОЕ КОПИРОВАНИЕ
//    // Копируем готовый пакет из RAM D2 в локальный буфер стека.
//    // Так как оптимизация -O2 включена, процессор M7 сделает это за пару тактов через регистры
//    local_buffer = tx_packet;
//
//    // 4. СТАНДАРТНАЯ ОТПРАВКА ЧЕРЕЗ HAL
//    // Передаем локальный буфер. HAL сам настроит CR2, IFCR, SPE, CSTART и побайтово всё отправит.
//    // Таймаут 10 мс — более чем достаточно для 68 байт.
//    if (HAL_SPI_Transmit(&hspi2, (uint8_t*)&local_buffer, sizeof(Packet_t), 10) != HAL_OK)
//    {
//        // Если что-то пошло не так (например, задержка на линии), HAL сам сбросит все ошибки.
//        // Мы можем просто зафиксировать ошибку в статистику: spi_tx_errors++;
//
//        // ВНИМАНИЕ: Не вызывайте здесь Error_Handler(), чтобы прибор не завис наглухо
//        // из-за случайной помехи. Просто пропускайте кадр.
//    }
//}
//
//void M4_SPI2_Master_Send_Packet(void)
//{
//	if (HAL_SPI_Transmit(&hspi2, (uint8_t*)spi_tx_buffer, sizeof(spi_tx_buffer), 100) != HAL_OK)
//	{
//	/* Обработка ошибки отправки (например, если линия занята) */
//		__NOP();
//		//Error_Handler();
//	}
//}
//
//
//void Start_SPI2_TX_Interrupt(void)
//{
//    if (spi_tx_busy) {
//    	__NOP();
//    	return;
//    }
//
//// Защита: обходим внутренние блокировки HAL, принудительно выставляя стейт «Готов»
//	hspi2.State = HAL_SPI_STATE_READY;
//
//	spi_tx_ptr = spi_tx_buffer;
//	spi_tx_counter = SPI_PACKET_SIZE; // 64 байта
//	spi_tx_busy = 1;
//
//	// --- ПАРАНОИДАЛЬНЫЙ СБРОС И НАСТРОЙКА SPI2 ПО DATASHEET H7 ---
//
//	// 1. Выключаем SPI, так как менять TSIZE можно только при SPE = 0
//	SPI2->CR1 &= ~SPI_CR1_SPE;
//	while(SPI2->CR1 & SPI_CR1_SPE); // Ждем физического отключения автомата
//
//	// 2. Очищаем старую конфигурацию количества байт в CR2
//	SPI2->CR2 &= ~SPI_CR2_TSIZE;
//
//	// 3. Жестко прописываем размер пакета (64 байта) в биты TSIZE
//	SPI2->CR2 |= (SPI_PACKET_SIZE & SPI_CR2_TSIZE);
//
//	// 4. Очищаем все возможные накопившиеся флаги прерываний и ошибок
//	SPI2->IFCR = 0xFFFFFFFF;
//
//	// 5. Включаем прерывание TXPIE (место для пакета в FIFO свободно)
//	SPI2->IER |= SPI_IER_TXPIE;
//
//	// 6. Снова включаем сам модуль SPI2
//	SPI2->CR1 |= SPI_CR1_SPE;
//
//	// 7. ДЛЯ МАСТЕРА SPI НА H7: Даем аппаратный пинок для старта генерации тактов SCK!
//	// Бит CSTART заставляет мастер физически начать транзакцию.
//	SPI2->CR1 |= SPI_CR1_CSTART;
//}
//
//void SPI2_IRQHandler(void)
//{
//    // Читаем регистр статуса
//    uint32_t sr = SPI2->SR;
//
//    // Проверяем флаг готовности к передаче
//    if ((sr & SPI_SR_TXP) && (SPI2->IER & SPI_IER_TXPIE))
//    {
//        if (spi_tx_counter > 0)
//        {
//            // Передаем строго 1 байт в 32-битный регистр TXDR
//            *(volatile uint8_t*)&SPI2->TXDR = *spi_tx_ptr;
//
//            spi_tx_ptr++;
//            spi_tx_counter--;
//        }
//
//        // ВАЖНО: Если мы загрузили ПОСЛЕДНИЙ байт пакета, мы выключаем прерывание.
//        // Но флаг spi_tx_busy сбрасывать ЕЩЕ РАНЬШЕ НЕЛЬЗЯ!
//        // Данные только легли в FIFO, но еще физически не улетели по проводу.
//        if (spi_tx_counter == 0)
//        {
//            SPI2->IER &= ~SPI_IER_TXPIE; // Выключаем прерывание, FIFO заполнен
//        }
//    }
//
//    // --- ПАРАНОЙЯ №2: ОПРЕДЕЛЯЕМ ИСТИННЫЙ КОНЕЦ ТРАНЗАКЦИИ ПО ПРОВОДУ ---
//    // В STM32H7 для этого заведен специальный аппаратный флаг EOT (End Of Transfer).
//    // Он взводится ровно тогда, когда последний бит 64-го байта физически покинул ножку MOSI.
//    if (sr & SPI_SR_EOT)
//    {
//        SPI2->IFCR = SPI_IFCR_EOTC; // Сбрасываем флаг EOT в регистре IFCR
//
//        // Вот теперь SPI полностью свободен и линия CS (если она аппаратная) поднялась!
//        spi_tx_busy = 0;
//    }
//
//    // Параноидальный чек на критические ошибки шины SPI (Overrun / Underrun)
//    if (sr & (SPI_SR_OVR | SPI_SR_UDR))
//    {
//        SPI2->IFCR = (SPI_IFCR_OVRC | SPI_IFCR_UDRC); // Очистка флагов ошибок
//
//        // Если произошел сбой, аварийно сбрасываем флаг занятости, чтобы система не встала намертво
//        spi_tx_busy = 0;
//
//        __asm("BKPT #0"); // Точка останова для Live Watch отладки
//    }
//}
//
