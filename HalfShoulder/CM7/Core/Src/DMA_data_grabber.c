/*
 * UT_data_grabber.c
 *
 *  Created on: 7 июл. 2026 г.
 *      Author: oav
 */
#include <DMA_data_grabber.h>
#include "main.h"
#include "tim.h"
#include "core_cm4.h"
#include <string.h>
#include "shared_mem.h"


__attribute__((section(".DMA_SRAM3"), aligned(4))) uint32_t dma_buffer0[TOTAL_BUFF_SIZE];
__attribute__((section(".DMA_SRAM3"), aligned(4))) uint32_t dma_buffer1[TOTAL_BUFF_SIZE];

//--------------------------------------------

uint32_t Error_DMA_HandleTypeDef = 0;
uint32_t Error_HAL_TIM_IC_Start_DMA = 0;
//--------------------------------------------

// Карта соответствия каналов таймеров каналам DMA. 16 каналов
const CaptureMap_t capture_map[TOTAL_CHANNELS] = {
    // Канал 0..3 TIM2
    { &htim2, TIM_CHANNEL_1, TIM_DMA_ID_CC1 },
    { &htim2, TIM_CHANNEL_2, TIM_DMA_ID_CC2 },
    { &htim2, TIM_CHANNEL_3, TIM_DMA_ID_CC3 },
    { &htim2, TIM_CHANNEL_4, TIM_DMA_ID_CC4 },

    // Канал 4..7 TIM3
    { &htim3, TIM_CHANNEL_1, TIM_DMA_ID_CC1 },
    { &htim3, TIM_CHANNEL_2, TIM_DMA_ID_CC2 },
    { &htim3, TIM_CHANNEL_3, TIM_DMA_ID_CC3 },
    { &htim3, TIM_CHANNEL_4, TIM_DMA_ID_CC4 },

    // Канал 8..10 TIM4 без четвертого канала!
    { &htim4, TIM_CHANNEL_1, TIM_DMA_ID_CC1 },
    { &htim4, TIM_CHANNEL_2, TIM_DMA_ID_CC2 },
    { &htim4, TIM_CHANNEL_3, TIM_DMA_ID_CC3 },

    // Канал 11 (НАШ НОВЫЙ TIM8_CH1 взамен дефектного)
    { &htim8, TIM_CHANNEL_1, TIM_DMA_ID_CC1 }, // Индекс dma_id для CH1 всегда 0

    // Канал 12..15 TIM5
    { &htim5, TIM_CHANNEL_1, TIM_DMA_ID_CC1 },
    { &htim5, TIM_CHANNEL_2, TIM_DMA_ID_CC2 },
    { &htim5, TIM_CHANNEL_3, TIM_DMA_ID_CC3 },
    { &htim5, TIM_CHANNEL_4, TIM_DMA_ID_CC4 }
};


void DMA_DataGrabber_Init(void)
{
    // 1. Обнуляем сырые буферы в DMA-памяти
    memset(dma_buffer0, 0, sizeof(dma_buffer0));
    memset(dma_buffer1, 0, sizeof(dma_buffer1));

    // 2. Инициализируем нашу структуру обмена в SRAM4 (0x38000000)
    // Зануляем всю память shared_data
    memset((void*)&shared_data, 0, sizeof(shared_data));

    // Один элегантный цикл по карте каналов
    for (int ch_idx = 0; ch_idx < TOTAL_CHANNELS; ch_idx++)
    {
        TIM_HandleTypeDef* htim = capture_map[ch_idx].htim;
        uint32_t tim_channel    = capture_map[ch_idx].channel;
        uint8_t dma_id          = capture_map[ch_idx].dma_id;

        DMA_HandleTypeDef* hdma = htim->hdma[dma_id];
        if (hdma == NULL || hdma->Instance == NULL){
            Error_DMA_HandleTypeDef++; continue;
        }

        DMA_Stream_TypeDef* stream = (DMA_Stream_TypeDef*)hdma->Instance;

        // Сбрасываем стейт для обхода блокировок HAL
        htim->State = HAL_TIM_STATE_READY;

        // Рассчитываем адреса буферов
        uint32_t addr_buf0 = (uint32_t)&dma_buffer0[ch_idx * DMA_RAW_BUF_SIZE];
        uint32_t addr_buf1 = (uint32_t)&dma_buffer1[ch_idx * DMA_RAW_BUF_SIZE];

        // Старт через HAL (он настраивает внутренности таймера и связку с DMA)
        if (HAL_TIM_IC_Start_DMA(htim, tim_channel, (uint32_t*)addr_buf0, DMA_RAW_BUF_SIZE) != HAL_OK) {
            Error_HAL_TIM_IC_Start_DMA++; continue;
        }

        // Врезка Double Buffer Mode (DBM)
        __HAL_DMA_DISABLE(hdma);
        while(stream->CR & DMA_SxCR_EN); // Ждем физического выключения стрима

        stream->M0AR = addr_buf0; // Буфер 0 (Пинг)
        stream->M1AR = addr_buf1; // Буфер 1 (Понг)

        // Включаем DBM и режим Circular
        stream->CR |= (DMA_SxCR_DBM | DMA_SxCR_CIRC);
        stream->CR &= ~DMA_SxCR_DIR; // Направление: Peripheral-to-Memory

        // Фиксируем разрядность шины 32x32 бит (унификация)
        stream->CR &= ~(DMA_SxCR_MSIZE | DMA_SxCR_PSIZE);
        stream->CR |= (DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1);

        // --- ПАРАНОИДАЛЬНАЯ ПРАВКА №1 ---
        // Разрешаем прерывания от DMA по заполнению буферов M0 и M1 в самом контроллере DMA
        // В режиме DBM: TCIE отвечает за буфер M1, HTIE отвечает за буфер M0
        stream->CR |= (DMA_SxCR_TCIE | DMA_SxCR_HTIE | DMA_SxCR_TEIE);

        // --- ПАРАНОИДАЛЬНАЯ ПРАВКА №2 ---
        // Полностью очищаем ВСЕ флаги прерываний данного стрима перед запуском
        // (Используем макрос HAL, который сбрасывает TC, HT, TE, DME флагов)
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_HT_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TE_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_GI_FLAG_INDEX(hdma));

        // --- ПАРАНОИДАЛЬНАЯ ПРАВКА №3 ---
        // УДАЛЕНО: HAL_NVIC_DisableIRQ(dma_irq);
        // Прерывания в NVIC должны остаться включенными, чтобы M7 заходил в ISR!

        // Запуск стрима DMA
        __HAL_DMA_ENABLE(hdma);
    }

    // Активируем сами таймеры после полной настройки DMA каналов
    for (int ch_idx = 0; ch_idx < TOTAL_CHANNELS; ch_idx++)
    {
        TIM_HandleTypeDef* htim = capture_map[ch_idx].htim;
        htim->Instance->SR = 0;     // Сброс флагов таймера
        __HAL_TIM_ENABLE(htim);     // Физический запуск счета
    }
}

// Младшая половина потоков
void DMA1_Stream0_IRQHandler(void)
{
    // 1. Параноидально кэшируем регистры статуса DMA1 во внутренние регистры ядра (стек)
    // Это защищает нас от изменения флагов железом, пока мы выполняем if-ы
    uint32_t lisr = DMA1->LISR;
    // Определяем ID канала, который привязан к этому стриму (для карты capture_map)
    const uint8_t channel_id = 0;
    // 2. Проверяем флаг HTIF0 (Буфер M0 / Пинг полностью заполнился)
    if (lisr & DMA_LISR_HTIF0)
    {
        // СНАЧАЛА сбрасываем флаг в железе, чтобы контроллер мог выставить его снова на следующем круге
        DMA1->LIFCR = DMA_LIFCR_CHTIF0;
        // Передаем в обработку буфер M0 (Пинг).
        // В этот момент DMA УЖЕ автономно пишет в M1, поэтому буфер M0 полностью в нашем распоряжении!
        Process_Single_Channel_DMA(channel_id, 0);
    }
    // 3. Проверяем флаг TCIF0 (Буфер M1 / Понг полностью заполнился)
    if (lisr & DMA_LISR_TCIF0)
    {
        // СНАЧАЛА сбрасываем флаг в железе
        DMA1->LIFCR = DMA_LIFCR_CTCIF0;

        // Передаем в обработку буфер M1 (Понг).
        // В этот момент DMA УЖЕ пишет в M0.
        Process_Single_Channel_DMA(channel_id, 1);
    }
    // 4. Параноидальный чек на ошибки шины или управления (Transfer Error)
#ifdef DEBUG_DMA_ERRORS
	 if (lisr & DMA_LISR_TEIF0)
	 {
		 DMA1->LIFCR = DMA_LIFCR_CTEIF0;
		 DMA1_Error_Counters[channel_id]++; // Увидим в Live Watch при отладке

		 // Тут можно поставить точку останова программно, чтобы сразу понять, где сбой:
		 __asm("BKPT #0");
	 }
 #endif
}
void DMA1_Stream1_IRQHandler(void)
{
    // Читаем строго LISR, так как это Stream 1
    uint32_t lisr = DMA1->LISR;
    const uint8_t channel_id = 1;
    if (lisr & DMA_LISR_HTIF1) // Проверка Пинга (M0)
    {
        DMA1->LIFCR = DMA_LIFCR_CHTIF1; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (lisr & DMA_LISR_TCIF1) // Проверка Понга (M1)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF1; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 1);
    }
}
void DMA1_Stream2_IRQHandler(void)
{
    // Читаем строго LISR, так как это Stream 2
    uint32_t lisr = DMA1->LISR;
    const uint8_t channel_id = 2;
    if (lisr & DMA_LISR_HTIF2) // Проверка Пинга (M0)
    {
        DMA1->LIFCR = DMA_LIFCR_CHTIF2; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (lisr & DMA_LISR_TCIF2) // Проверка Понга (M1)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF2; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 1);
    }
}
void DMA1_Stream3_IRQHandler(void)
{
    // Читаем строго LISR, так как это Stream 3
    uint32_t lisr = DMA1->LISR;
    const uint8_t channel_id = 3;
    if (lisr & DMA_LISR_HTIF3) // Проверка Пинга (M0)
    {
        DMA1->LIFCR = DMA_LIFCR_CHTIF3; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (lisr & DMA_LISR_TCIF3) // Проверка Понга (M1)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF3; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 1);
    }
}
// Старшая половина потоков
void DMA1_Stream4_IRQHandler(void)
{
    // // Читаем строго HISR, так как это Stream 4
    uint32_t hisr = DMA1->HISR;
    const uint8_t channel_id = 4; // Индекс канала в capture_map
    if (hisr & DMA_HISR_HTIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CHTIF4;	// Мгновенно аппаратно гасим флаг прерывания
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (hisr & DMA_HISR_TCIF4)	    // 3. Проверяем буфер M1 (Флаг полной передачи TCIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF4;
        Process_Single_Channel_DMA(channel_id, 1);	// Обрабатываем готовый буфер M1
    }
}
void DMA1_Stream5_IRQHandler(void)
{
    // // Читаем строго HISR, так как это Stream 4
    uint32_t hisr = DMA1->HISR;
    const uint8_t channel_id = 5; // Индекс канала в capture_map
    if (hisr & DMA_HISR_HTIF5)
    {
        DMA1->HIFCR = DMA_HIFCR_CHTIF5;	// Мгновенно аппаратно гасим флаг прерывания
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (hisr & DMA_HISR_TCIF5)	    // 3. Проверяем буфер M1 (Флаг полной передачи TCIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF5;
        Process_Single_Channel_DMA(channel_id, 1);	// Обрабатываем готовый буфер M1
    }
}
void DMA1_Stream6_IRQHandler(void)
{
    // // Читаем строго HISR, так как это Stream 4
    uint32_t hisr = DMA1->HISR;
    const uint8_t channel_id = 6; // Индекс канала в capture_map
    if (hisr & DMA_HISR_HTIF6)
    {
        DMA1->HIFCR = DMA_HIFCR_CHTIF6;	// Мгновенно аппаратно гасим флаг прерывания
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (hisr & DMA_HISR_TCIF6)	    // 3. Проверяем буфер M1 (Флаг полной передачи TCIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF6;
        Process_Single_Channel_DMA(channel_id, 1);	// Обрабатываем готовый буфер M1
    }
}
void DMA1_Stream7_IRQHandler(void)
{
    // // Читаем строго HISR, так как это Stream 4
    uint32_t hisr = DMA1->HISR;
    const uint8_t channel_id = 7; // Индекс канала в capture_map
    if (hisr & DMA_HISR_HTIF7)
    {
        DMA1->HIFCR = DMA_HIFCR_CHTIF7;	// Мгновенно аппаратно гасим флаг прерывания
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (hisr & DMA_HISR_TCIF7)	    // 3. Проверяем буфер M1 (Флаг полной передачи TCIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF7;
        Process_Single_Channel_DMA(channel_id, 1);	// Обрабатываем готовый буфер M1
    }
}
// То же для потоков DMA2
void DMA2_Stream0_IRQHandler(void)
{
    // Читаем строго LISR, так как это Stream 1
    uint32_t lisr = DMA2->LISR;
    const uint8_t channel_id = 0;
    if (lisr & DMA_LISR_HTIF0) // Проверка Пинга (M0)
    {
        DMA2->LIFCR = DMA_LIFCR_CHTIF0; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (lisr & DMA_LISR_TCIF1) // Проверка Понга (M1)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF1; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 1);
    }
}

void DMA1_Stream1_IRQHandler(void)
{
    // Читаем строго LISR, так как это Stream 1
    uint32_t lisr = DMA1->LISR;
    const uint8_t channel_id = 1;
    if (lisr & DMA_LISR_HTIF1) // Проверка Пинга (M0)
    {
        DMA1->LIFCR = DMA_LIFCR_CHTIF1; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (lisr & DMA_LISR_TCIF1) // Проверка Понга (M1)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF1; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 1);
    }
}
void DMA1_Stream2_IRQHandler(void)
{
    // Читаем строго LISR, так как это Stream 2
    uint32_t lisr = DMA1->LISR;
    const uint8_t channel_id = 2;
    if (lisr & DMA_LISR_HTIF2) // Проверка Пинга (M0)
    {
        DMA1->LIFCR = DMA_LIFCR_CHTIF2; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (lisr & DMA_LISR_TCIF2) // Проверка Понга (M1)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF2; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 1);
    }
}
void DMA1_Stream3_IRQHandler(void)
{
    // Читаем строго LISR, так как это Stream 3
    uint32_t lisr = DMA1->LISR;
    const uint8_t channel_id = 3;
    if (lisr & DMA_LISR_HTIF3) // Проверка Пинга (M0)
    {
        DMA1->LIFCR = DMA_LIFCR_CHTIF3; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (lisr & DMA_LISR_TCIF3) // Проверка Понга (M1)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF3; // Пишем строго в LIFCR!
        Process_Single_Channel_DMA(channel_id, 1);
    }
}
// Старшая половина потоков
void DMA1_Stream4_IRQHandler(void)
{
    // // Читаем строго HISR, так как это Stream 4
    uint32_t hisr = DMA1->HISR;
    const uint8_t channel_id = 4; // Индекс канала в capture_map
    if (hisr & DMA_HISR_HTIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CHTIF4;	// Мгновенно аппаратно гасим флаг прерывания
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (hisr & DMA_HISR_TCIF4)	    // 3. Проверяем буфер M1 (Флаг полной передачи TCIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF4;
        Process_Single_Channel_DMA(channel_id, 1);	// Обрабатываем готовый буфер M1
    }
}
void DMA1_Stream5_IRQHandler(void)
{
    // // Читаем строго HISR, так как это Stream 4
    uint32_t hisr = DMA1->HISR;
    const uint8_t channel_id = 5; // Индекс канала в capture_map
    if (hisr & DMA_HISR_HTIF5)
    {
        DMA1->HIFCR = DMA_HIFCR_CHTIF5;	// Мгновенно аппаратно гасим флаг прерывания
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (hisr & DMA_HISR_TCIF5)	    // 3. Проверяем буфер M1 (Флаг полной передачи TCIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF5;
        Process_Single_Channel_DMA(channel_id, 1);	// Обрабатываем готовый буфер M1
    }
}
void DMA1_Stream6_IRQHandler(void)
{
    // // Читаем строго HISR, так как это Stream 4
    uint32_t hisr = DMA1->HISR;
    const uint8_t channel_id = 6; // Индекс канала в capture_map
    if (hisr & DMA_HISR_HTIF6)
    {
        DMA1->HIFCR = DMA_HIFCR_CHTIF6;	// Мгновенно аппаратно гасим флаг прерывания
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (hisr & DMA_HISR_TCIF6)	    // 3. Проверяем буфер M1 (Флаг полной передачи TCIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF6;
        Process_Single_Channel_DMA(channel_id, 1);	// Обрабатываем готовый буфер M1
    }
}
void DMA1_Stream7_IRQHandler(void)
{
    // // Читаем строго HISR, так как это Stream 4
    uint32_t hisr = DMA1->HISR;
    const uint8_t channel_id = 7; // Индекс канала в capture_map
    if (hisr & DMA_HISR_HTIF7)
    {
        DMA1->HIFCR = DMA_HIFCR_CHTIF7;	// Мгновенно аппаратно гасим флаг прерывания
        Process_Single_Channel_DMA(channel_id, 0);
    }
    if (hisr & DMA_HISR_TCIF7)	    // 3. Проверяем буфер M1 (Флаг полной передачи TCIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF7;
        Process_Single_Channel_DMA(channel_id, 1);	// Обрабатываем готовый буфер M1
    }
}

void volatile_memset32(volatile uint32_t* dst, uint32_t val, uint32_t count)
{
    while (count--)
    {
        *dst++ = val;
    }
}
