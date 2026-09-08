/*
 * UT_data_grabber.c
 *
 *  Created on: 7 июл. 2026 г.
 *      Author: oav
 */
#include "main.h"
#include "tim.h"
#include <string.h>
#include "UT_data_grabber.h"
#include "shared_mem.h"


__attribute__((section(".RAM_DMA"))) uint32_t dma_buffer0[TOTAL_BUFF_SIZE];
__attribute__((section(".RAM_DMA"))) uint32_t dma_buffer1[TOTAL_BUFF_SIZE];

// Готовим цепь - это буфер в разделяемой с M7 памяти с готовыми напряжениями, токами и температурами.
__attribute__((section(".shared.chain"), aligned(4))) volatile shared_val_t shared_chain[24*TOTAL_CHANNELS] = {0};
// 0 - пусто/свободно для M4, 1 - записано ядром M4 (готово для M7)
__attribute__((section(".shared.flags"), aligned(4))) volatile uint8_t channel_ready[16] = {0};

uint32_t Error_DMA_HandleTypeDef = 0;
uint32_t Error_HAL_TIM_IC_Start_DMA = 0;

// Карта 16 каналов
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


// Функция для автоматического определения IRQn по адресу стрима DMA
IRQn_Type Get_DMA_IRQn(DMA_Stream_TypeDef* stream)
{
    if (stream >= DMA1_Stream0 && stream <= DMA1_Stream7) {
        return (IRQn_Type)((uint32_t)DMA1_Stream0_IRQn + ((uint32_t)stream - (uint32_t)DMA1_Stream0) / ((uint32_t)DMA1_Stream1 - (uint32_t)DMA1_Stream0));
    }else if (stream >= DMA2_Stream0 && stream <= DMA2_Stream7) {
        return (IRQn_Type)((uint32_t)DMA2_Stream0_IRQn + ((uint32_t)stream - (uint32_t)DMA2_Stream0) / ((uint32_t)DMA2_Stream1 - (uint32_t)DMA2_Stream0));
    }else {
    	return (IRQn_Type)0; // Ошибка, неверный стрим
    }
}

void UT_DataGrabber_Init(void)
{
// Готовим DMA буферы для сырых измеренных ширин импульсов которыми закодированы напряжения, токи и температуры.
// Буферов 2 для избегания Race condition
    memset(dma_buffer0, 0, sizeof(dma_buffer0));
    memset(dma_buffer1, 0, sizeof(dma_buffer1));
    volatile_memset32(shared_chain, 0, (24 * TOTAL_CHANNELS));
    for (size_t i = 0; i < sizeof(channel_ready); i++) {
        channel_ready[i] = 0;
    }

// Один элегантный цикл по карте каналов
    for (int ch_idx = 0; ch_idx < TOTAL_CHANNELS; ch_idx++)
    {
        TIM_HandleTypeDef* htim = capture_map[ch_idx].htim;
        uint32_t tim_channel    = capture_map[ch_idx].channel;
        uint8_t dma_id          = capture_map[ch_idx].dma_id;

        // Извлекаем нужный DMA Handle по правильному индексу
        DMA_HandleTypeDef* hdma = htim->hdma[dma_id];
        if (hdma == NULL || hdma->Instance == NULL){
        	Error_DMA_HandleTypeDef++; continue;
        }

        DMA_Stream_TypeDef* stream = (DMA_Stream_TypeDef*)hdma->Instance;

        // Сбрасываем стейт, чтобы HAL для TIM8 не вернул ошибку HAL_BUSY
        htim->State = HAL_TIM_STATE_READY;

        // Адреса в плоском массиве теперь рассчитываются идеально линейно
        uint32_t addr_buf0 = (uint32_t)&dma_buffer0[ch_idx * DMA_RAW_BUF_SIZE];
        uint32_t addr_buf1 = (uint32_t)&dma_buffer1[ch_idx * DMA_RAW_BUF_SIZE];

        // 1. Старт через HAL
        if (HAL_TIM_IC_Start_DMA(htim, tim_channel, (uint32_t*)addr_buf0, DMA_RAW_BUF_SIZE) != HAL_OK) {
        	Error_HAL_TIM_IC_Start_DMA++; continue;
        }

        // 2. Врезка Double Buffer
        __HAL_DMA_DISABLE(hdma);
        while(stream->CR & DMA_SxCR_EN);

        stream->M0AR = addr_buf0;
        stream->M1AR = addr_buf1;

        stream->CR |= (DMA_SxCR_DBM | DMA_SxCR_CIRC);
        stream->CR &= ~DMA_SxCR_DIR;

        // Фиксируем Direct Mode 32x32 бит (унификация)
        stream->CR &= ~(DMA_SxCR_MSIZE | DMA_SxCR_PSIZE);
        stream->CR |= (DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1);

        // 3. Отключаем прерывания в NVIC
        IRQn_Type dma_irq = Get_DMA_IRQn(hdma->Instance);
        if ((int)dma_irq != 0) HAL_NVIC_DisableIRQ(dma_irq);

        // 4. Запуск
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TE_FLAG_INDEX(hdma));

        __HAL_DMA_ENABLE(hdma);
    }

    // Активируем сами таймеры после настройки их каналов
    // Чтобы не дублировать включение, пробежимся по уникальным таймерам
    for (int ch_idx = 0; ch_idx < TOTAL_CHANNELS; ch_idx++)
    {
        TIM_HandleTypeDef* htim = capture_map[ch_idx].htim;
        htim->Instance->SR = 0;
        __HAL_TIM_ENABLE(htim);
    }
}

#pragma GCC push_options
#pragma GCC optimize ("O3")

__attribute__((section(".RamFunc"), noinline))
void UT_Process_PW_Data(uint32_t* buff, uint32_t channel)
{

    // 1. Смещение в SRAM4 (24 * channel)
    uint32_t share_data_ptr = (channel << 4) + (channel << 3);
    uint32_t share_data_ptr2 = share_data_ptr + 24;	// Тестовый соседний канал

    // 2. Если М7 еще не успел забрать предыдущий пакет этого канала,
    // а М4 уже принес новый — мы просто ПЕРЕЗАПИСЫВАЕМ данные сверху (ведь нам важна свежесть).
    // Никаких блокировок делать не нужно.

    uint32_t curr_val = *buff;

    // Сканируем буфер в поисках паузы
    for (int i = 0; i < (DMA_RAW_BUF_SIZE - 1); i++)
    {
        uint32_t next_val = buff[i + 1];
        uint32_t pause_val = next_val - curr_val;
        curr_val = next_val;

        // Branchless проверка диапазона паузы 601...799
        if ((uint32_t)(pause_val - 601U) < 199U)
        {
            // ЗАЩИТА ОТ ВЫХОДА ЗА ГРАНИЦЫ: Если пачка импульсов разорвана между DMA-буферами
            if (i + 24 >= DMA_RAW_BUF_SIZE)
            {
                break; // Выходим без взвода флага ready. М7 этот полупустой пакет не увидит.
            }
            TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin;
            // Указатель на точку старта сразу ПОСЛЕ паузы
            uint32_t* data_ptr = &buff[i + 1];
            uint32_t val_a = *data_ptr;
            uint32_t tmp_val;
            // Разворачиваем цикл на 24 шага через инкремент указателя *(++data_ptr)
            #define COPY_STEP(idx) \
                uint32_t val_b##idx = *(++data_ptr); \
                tmp_val = val_b##idx - val_a; \
                shared_chain[share_data_ptr2 + idx] = tmp_val; \
                shared_chain[share_data_ptr + idx] = tmp_val; \
                val_a = val_b##idx;

            COPY_STEP(0)  COPY_STEP(1)  COPY_STEP(2)  COPY_STEP(3)
            COPY_STEP(4)  COPY_STEP(5)  COPY_STEP(6)  COPY_STEP(7)
            COPY_STEP(8)  COPY_STEP(9)  COPY_STEP(10) COPY_STEP(11)
            COPY_STEP(12) COPY_STEP(13) COPY_STEP(14) COPY_STEP(15)
            COPY_STEP(16) COPY_STEP(17) COPY_STEP(18) COPY_STEP(19)
            COPY_STEP(20) COPY_STEP(21) COPY_STEP(22) COPY_STEP(23)

            #undef COPY_STEP
			__DSB();
            // 3. ФИНАЛЬНЫЙ АККОРД: Данные полностью и атомарно лежат в SRAM4.
            // Только теперь выставляем флаг готовности для ядра M7.
            channel_ready[channel] = 1;
            channel_ready[channel+1] = 1;
            __DSB();
            break; // Пачка обработана, выходим из поиска
        }
    }
    TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin << 16;
}
#pragma GCC pop_options

void volatile_memset32(volatile uint32_t* dst, uint32_t val, uint32_t count)
{
    while (count--)
    {
        *dst++ = val;
    }
}
