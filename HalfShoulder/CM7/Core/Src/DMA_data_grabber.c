/*
 * UT_data_grabber.c
 *
 *  Created on: 7 июл. 2026 г.
 *      Author: oav
 */

#include "main.h"
#include "tim.h"
#include "dma.h"
#include <string.h>
#include "shared_mem.h"
#include "DMA_data_grabber.h"
#include "Received_values_parser.h"

// Буферы для 32-битных таймеров (TIM2, TIM5)
__attribute__((section(".DMA_SRAM3"), aligned(4))) uint32_t dma_buffers_32[TOTAL_CHANNELS_32][DMA_RAW_BUF_SIZE];

// Буферы для 16-битных таймеров (TIM3, TIM4, TIM8) — ЭКОНОМИЯ ПАМЯТИ В 2 РАЗА!
__attribute__((section(".DMA_SRAM3"), aligned(2))) uint16_t dma_buffers_16[TOTAL_CHANNELS_16][DMA_RAW_BUF_SIZE];


// Карта соответствия каналов таймеров каналам DMA. 16 каналов
const CaptureMap_t capture_map[TOTAL_CHANNELS] = {
    // // Канал 0..3 TIM2 (32 бита)
    { &htim2, TIM_CHANNEL_1, TIM_DMA_ID_CC1 },
    { &htim2, TIM_CHANNEL_2, TIM_DMA_ID_CC2 },
    { &htim2, TIM_CHANNEL_3, TIM_DMA_ID_CC3 },
    { &htim2, TIM_CHANNEL_4, TIM_DMA_ID_CC4 },

	// Канал 4..7 TIM3 (16 бит)
    { &htim3, TIM_CHANNEL_1, TIM_DMA_ID_CC1 },
    { &htim3, TIM_CHANNEL_2, TIM_DMA_ID_CC2 },
    { &htim3, TIM_CHANNEL_3, TIM_DMA_ID_CC3 },
    { &htim3, TIM_CHANNEL_4, TIM_DMA_ID_CC4 },

	// Канал 8..10 TIM4 (16 бит) без четвертого канала!
    { &htim4, TIM_CHANNEL_1, TIM_DMA_ID_CC1 },
    { &htim4, TIM_CHANNEL_2, TIM_DMA_ID_CC2 },
    { &htim4, TIM_CHANNEL_3, TIM_DMA_ID_CC3 },

	// Канал 11 TIM8 (16 бит) взамен дефектного TIM4 CHANNEL 4
    { &htim8, TIM_CHANNEL_1, TIM_DMA_ID_CC1 }, // Индекс dma_id для CH1 всегда 0

	// Канал 12..15 TIM5 (32 бита)
    { &htim5, TIM_CHANNEL_1, TIM_DMA_ID_CC1 },
    { &htim5, TIM_CHANNEL_2, TIM_DMA_ID_CC2 },
    { &htim5, TIM_CHANNEL_3, TIM_DMA_ID_CC3 },
    { &htim5, TIM_CHANNEL_4, TIM_DMA_ID_CC4 }
};

// Ошибки фиксируем, но пока не используем
uint32_t Error_DMA_HandleTypeDef = 0;
uint32_t Error_HAL_TIM_IC_Start_DMA = 0;


void DMA_DataGrabber_Init(void)
{
	__HAL_RCC_HSEM_CLK_ENABLE();

	// 2. Инициализируем структуру обмена в SRAM4 (0x38000000)
	    memset((void*)&shared_data, 0, sizeof(shared_data));

	// 2. Очищаем все 16 каналов семафоров от стартового мусора, заодно впишем номера каналов
	// Если семафор был заперт до старта, эта команда принудительно его откроет.
	for (uint8_t ch = 0; ch < 16; ch++)
	{
		HAL_HSEM_Release(ch, 0); // 0 — Process ID
		shared_data.channels[ch].Indx = ch;
	}
    // 1. Обнуляем сырые буферы в DMA-памяти (оба массива раздельно)
    memset(dma_buffers_32, 0, sizeof(dma_buffers_32));
    memset(dma_buffers_16, 0, sizeof(dma_buffers_16));



    // Инициализируем локальные счетчики индексов для раздельных буферов
    uint8_t local_idx_32 = 0;
    uint8_t local_idx_16 = 0;

    // Один элегантный цикл по вашей ПРЕЖНЕЙ неизменной карте каналов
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

        // Автоматически определяем разрядность "на лету" без лишних членов структуры
        uint8_t is_32bit = (htim->Instance == TIM2 || htim->Instance == TIM5) ? 1 : 0;

        // Рассчитываем адрес буфера и фиксируем текущий локальный индекс
        uint32_t addr_buf = 0;
        if (is_32bit) {
            addr_buf = (uint32_t)&dma_buffers_32[local_idx_32];
        } else {
            addr_buf = (uint32_t)&dma_buffers_16[local_idx_16];
        }

        // Блокируем прерывания на время деликатной настройки регистров (Паранойя №1)
        __disable_irq();

        // Старт через HAL (настройка DMAMUX и базовой логики таймера)
        if (HAL_TIM_IC_Start_DMA(htim, tim_channel, (uint32_t*)addr_buf, DMA_RAW_BUF_SIZE) != HAL_OK) {
            __enable_irq();
            Error_HAL_TIM_IC_Start_DMA++; continue;
        }

        // Врезка ручной конфигурации Single-Shot (Normal Mode) поверх настроек HAL
        __HAL_DMA_DISABLE(hdma);
        while(stream->CR & DMA_SxCR_EN); // Ждем физического выключения стрима

        stream->M0AR = addr_buf;

        uint32_t cr_tmp = stream->CR;
        uint32_t fcr_tmp = stream->FCR;

        // Переводим в Normal Mode (Single-Shot)
        cr_tmp &= ~DMA_SxCR_DBM;
        cr_tmp &= ~DMA_SxCR_CIRC;
        cr_tmp &= ~DMA_SxCR_DIR;

        // В памяти данные всегда хранятся как Word (32 бита), так как это стандарт для M7
        cr_tmp &= ~(DMA_SxCR_MSIZE | DMA_SxCR_PSIZE | DMA_SxCR_PBURST | DMA_SxCR_MBURST);
        cr_tmp |= DMA_SxCR_MSIZE_1;

        // Настройка разрядности периферии и FIFO на основании вычисленного типа таймера
        if (is_32bit)
        {
            cr_tmp |= DMA_SxCR_PSIZE_1;   // PSIZE = Word (32 бита)
            fcr_tmp &= ~DMA_SxFCR_DMDIS;  // DMDIS = 0 -> Direct Mode (FIFO Выключен)
            fcr_tmp &= ~DMA_SxFCR_FEIE;

            local_idx_32++; // Инкрементируем счетчик 32-битных буферов для следующего шага
        }
        else
        {
            cr_tmp |= DMA_SxCR_PSIZE_0;   // PSIZE = Half-Word (16 бит)
            fcr_tmp |= DMA_SxFCR_DMDIS;   // DMDIS = 1 -> Включаем FIFO
            fcr_tmp &= ~DMA_SxFCR_FTH;
            fcr_tmp |= (DMA_SxFCR_FTH_0 | DMA_SxFCR_FTH_1); // Порог FULL (4 слова)
            fcr_tmp |= DMA_SxFCR_FEIE;    // Разрешаем прерывание ошибки FIFO

            local_idx_16++; // Инкрементируем счетчик 16-битных буферов
        }

        // Настраиваем прерывания: строго по финишу 64 отсчетов кадра (TCIE)
        cr_tmp &= ~DMA_SxCR_HTIE;
        cr_tmp |= (DMA_SxCR_TCIE | DMA_SxCR_TEIE);

        stream->CR = cr_tmp;
        stream->FCR = fcr_tmp;

        // Чистим все аппаратные флаги прерываний от стартового шума ног
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_HT_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TE_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_FE_FLAG_INDEX(hdma));

        // Включаем DMA обратно
        __HAL_DMA_ENABLE(hdma);

        __enable_irq();
    }

    // Активируем сами таймеры после полной настройки DMA каналов
    for (int ch_idx = 0; ch_idx < TOTAL_CHANNELS; ch_idx++)
    {
        TIM_HandleTypeDef* htim = capture_map[ch_idx].htim;

        // Включаем аппаратный антидребезг (цифровой фильтр входов) на значение 0x3
        htim->Instance->CCMR1 |= (TIM_CCMR1_IC1F_0 | TIM_CCMR1_IC1F_1 | TIM_CCMR1_IC2F_0 | TIM_CCMR1_IC2F_1);
        htim->Instance->CCMR2 |= (TIM_CCMR1_IC1F_0 | TIM_CCMR1_IC1F_1 | TIM_CCMR1_IC2F_0 | TIM_CCMR1_IC2F_1);

        htim->Instance->SR = 0;
        __HAL_TIM_ENABLE(htim);
    }
}

//===========================================================================================
//							Обработчики прерываний.
//===========================================================================================
void DMA1_Stream0_IRQHandler(void) // Имя стрима подставьте из dma.c
{
    uint32_t lisr = DMA1->LISR; // Если Stream 0..3 — читаем LISR, если 4..7 — HISR
    if (lisr & DMA_LISR_TCIF0)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF0;
        Process_Single_Channel_DMA_32(0, 0); // global_ch = 0, local_ch = 0
        DMA1_Stream0->NDTR = DMA_RAW_BUF_SIZE;
        DMA1->LIFCR = (DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0);
        DMA1_Stream0->CR |= DMA_SxCR_EN;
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
    uint32_t lisr = DMA1->LISR;
    if (lisr & DMA_LISR_TCIF1)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF1;
        Process_Single_Channel_DMA_32(1, 1); // global_ch = 1, local_ch = 1
        DMA1_Stream1->NDTR = DMA_RAW_BUF_SIZE;
        DMA1->LIFCR = (DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1);
        DMA1_Stream1->CR |= DMA_SxCR_EN;
    }
}
void DMA1_Stream2_IRQHandler(void)
{
    uint32_t lisr = DMA1->LISR;
    if (lisr & DMA_LISR_TCIF2)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF2;
        Process_Single_Channel_DMA_32(2, 2); // global_ch = 2, local_ch = 2
        DMA1_Stream2->NDTR = DMA_RAW_BUF_SIZE;
        DMA1->LIFCR = (DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2);
        DMA1_Stream2->CR |= DMA_SxCR_EN;
    }
}
void DMA1_Stream3_IRQHandler(void)
{
    uint32_t lisr = DMA1->LISR;
    if (lisr & DMA_LISR_TCIF3)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF3;
        Process_Single_Channel_DMA_32(3, 3); // global_ch = 3, local_ch = 3
        DMA1_Stream3->NDTR = DMA_RAW_BUF_SIZE;
        DMA1->LIFCR = (DMA_LIFCR_CTCIF3 | DMA_LIFCR_CHTIF3 | DMA_LIFCR_CTEIF3);
        DMA1_Stream3->CR |= DMA_SxCR_EN;
    }
}
void DMA1_Stream4_IRQHandler(void)
{
    uint32_t hisr = DMA1->HISR;
    if (hisr & DMA_HISR_TCIF4)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF4;
        Process_Single_Channel_DMA_16(4, 0); // global_ch = 4, local_ch = 0
        DMA1_Stream4->NDTR = DMA_RAW_BUF_SIZE;
        DMA1->HIFCR = (DMA_HIFCR_CTCIF4 | DMA_HIFCR_CHTIF4 | DMA_HIFCR_CTEIF4 | DMA_HIFCR_CFEIF4);
        DMA1_Stream4->CR |= DMA_SxCR_EN;
    }
}
void DMA1_Stream5_IRQHandler(void)
{
    uint32_t hisr = DMA1->HISR;
    if (hisr & DMA_HISR_TCIF5)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF5;
        Process_Single_Channel_DMA_16(5, 1); // global_ch = 5, local_ch = 1
        DMA1_Stream5->NDTR = DMA_RAW_BUF_SIZE;
        DMA1->HIFCR = (DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTEIF5 | DMA_HIFCR_CFEIF5);
        DMA1_Stream5->CR |= DMA_SxCR_EN;
    }
}
void DMA1_Stream6_IRQHandler(void)
{
    uint32_t hisr = DMA1->HISR;
    if (hisr & DMA_HISR_TCIF6)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF6;
        Process_Single_Channel_DMA_16(6, 2); // global_ch = 6, local_ch = 2
        DMA1_Stream6->NDTR = DMA_RAW_BUF_SIZE;
        DMA1->HIFCR = (DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CFEIF6);
        DMA1_Stream6->CR |= DMA_SxCR_EN;
    }
}
void DMA1_Stream7_IRQHandler(void)
{
    uint32_t hisr = DMA1->HISR;
    if (hisr & DMA_HISR_TCIF7)
    {
        DMA1->HIFCR = DMA_HIFCR_CTCIF7;
        Process_Single_Channel_DMA_16(7, 3); // global_ch = 7, local_ch = 3
        DMA1_Stream7->NDTR = DMA_RAW_BUF_SIZE;
        DMA1->HIFCR = (DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 | DMA_HIFCR_CFEIF7);
        DMA1_Stream7->CR |= DMA_SxCR_EN;
    }
}
void DMA2_Stream0_IRQHandler(void)
{
    uint32_t lisr = DMA2->LISR; // Пересчитайте LISR/HISR в зависимости от реального номера Stream
    if (lisr & DMA_LISR_TCIF0)
    {
        DMA2->LIFCR = DMA_LIFCR_CTCIF0;
        Process_Single_Channel_DMA_16(8, 4); // global_ch = 8, local_ch = 4
        DMA2_Stream0->NDTR = DMA_RAW_BUF_SIZE;
        DMA2->LIFCR = (DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CFEIF0);
        DMA2_Stream0->CR |= DMA_SxCR_EN;
    }
}
void DMA2_Stream1_IRQHandler(void)
{
    uint32_t lisr = DMA2->LISR;
    if (lisr & DMA_LISR_TCIF1)
    {
        DMA2->LIFCR = DMA_LIFCR_CTCIF1;
        Process_Single_Channel_DMA_16(9, 5); // global_ch = 9, local_ch = 5
        DMA2_Stream1->NDTR = DMA_RAW_BUF_SIZE;
        DMA2->LIFCR = (DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CFEIF1);
        DMA2_Stream1->CR |= DMA_SxCR_EN;
    }
}
void DMA2_Stream2_IRQHandler(void)
{
    uint32_t lisr = DMA2->LISR;
    if (lisr & DMA_LISR_TCIF2)
    {
        DMA2->LIFCR = DMA_LIFCR_CTCIF2;
        Process_Single_Channel_DMA_16(10, 6); // global_ch = 10, local_ch = 6
        DMA2_Stream2->NDTR = DMA_RAW_BUF_SIZE;
        DMA2->LIFCR = (DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CFEIF2);
        DMA2_Stream2->CR |= DMA_SxCR_EN;
    }
}
void DMA2_Stream3_IRQHandler(void) // Обратите внимание: TIM8 обычно сидит на контроллере DMA2!
{
    uint32_t lisr = DMA2->LISR; // Читаем регистр контроллера DMA2!
    if (lisr & DMA_LISR_TCIF3)
    {
        DMA2->LIFCR = DMA_LIFCR_CTCIF3;
        Process_Single_Channel_DMA_16(11, 7); // global_ch = 11, local_ch = 7
        DMA2_Stream3->NDTR = DMA_RAW_BUF_SIZE;
        DMA2->LIFCR = (DMA_LIFCR_CTCIF3 | DMA_LIFCR_CHTIF3 | DMA_LIFCR_CTEIF3 | DMA_LIFCR_CFEIF3);
        DMA2_Stream3->CR |= DMA_SxCR_EN;
    }
}
void DMA2_Stream4_IRQHandler(void) // Имя стрима подставьте из dma.c
{
    uint32_t hisr = DMA2->HISR;
    if (hisr & DMA_HISR_TCIF4) // Пример для Stream 4 (или другого назначенного)
    {
        DMA2->HIFCR = DMA_HIFCR_CTCIF4;
        Process_Single_Channel_DMA_32(12, 4); // global_ch = 12, local_ch = 4
        DMA2_Stream4->NDTR = DMA_RAW_BUF_SIZE;
        DMA2->HIFCR = (DMA_HIFCR_CTCIF4 | DMA_HIFCR_CHTIF4 | DMA_HIFCR_CTEIF4);
        DMA2_Stream4->CR |= DMA_SxCR_EN;
    }
}
void DMA2_Stream5_IRQHandler(void)
{
    uint32_t hisr = DMA2->HISR;
    if (hisr & DMA_HISR_TCIF5)
    {
        DMA2->HIFCR = DMA_HIFCR_CTCIF5;
        Process_Single_Channel_DMA_32(13, 5); // global_ch = 13, local_ch = 5
        DMA2_Stream5->NDTR = DMA_RAW_BUF_SIZE;
        DMA2->HIFCR = (DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTEIF5);
        DMA2_Stream5->CR |= DMA_SxCR_EN;
    }
}
void DMA2_Stream6_IRQHandler(void)
{
    uint32_t hisr = DMA2->HISR;
    if (hisr & DMA_HISR_TCIF6)
    {
        DMA2->HIFCR = DMA_HIFCR_CTCIF6;
        Process_Single_Channel_DMA_32(14, 6); // global_ch = 14, local_ch = 6
        DMA2_Stream6->NDTR = DMA_RAW_BUF_SIZE;
        DMA2->HIFCR = (DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6);
        DMA2_Stream6->CR |= DMA_SxCR_EN;
    }
}
void DMA2_Stream7_IRQHandler(void)
{
    uint32_t hisr = DMA2->HISR;
    if (hisr & DMA_HISR_TCIF7)
    {
        DMA2->HIFCR = DMA_HIFCR_CTCIF7;
        Process_Single_Channel_DMA_32(15, 7); // global_ch = 15, local_ch = 7
        DMA2_Stream7->NDTR = DMA_RAW_BUF_SIZE;
        DMA2->HIFCR = (DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7);
        DMA2_Stream7->CR |= DMA_SxCR_EN;
    }
}

void volatile_memset32(volatile uint32_t* dst, uint32_t val, uint32_t count)
{
    while (count--)
    {
        *dst++ = val;
    }
}
