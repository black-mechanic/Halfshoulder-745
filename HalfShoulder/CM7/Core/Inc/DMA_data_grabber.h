/*
 * UT_data_grabber.h
 *
 *  Created on: 7 июл. 2026 г.
 *      Author: oav
 */

#ifndef INC_DMA_DATA_GRABBER_H_
#define INC_DMA_DATA_GRABBER_H_

/*
 * Вследствии ограничений по количеству каналов DMA, таймеры захватывают фронты и спады без разбора.
 * Чтобы вычленить полезную информацию необходимо найти паузу между пачками импульсов.
 * Поэтому буфер набирает практически удвоенное количество отсчётов. Пауза может быть последней в предыдущей пачке.
 * Сразу после паузы следуют 2х12 отсчётов. Вычитая из старшего младший находим 12 длительностей.
 * Каждая длительность кодирует 2 бита, итого 4 импульса на байт. Всего в пачке закодирована 3 байта.
 * Udc, AI_1 и максимальная из температур ячейки
 */

#define	TOTAL_CHANNELS		16		// Количество каналов которое обслуживает полуплечо
#define PULSES_IN_BURST		12		// Требуется извлечь 12 полезных значений
// Начальный импульс + 12 отсчётов + пауза + 12 отсчётов. Это худший сценарий
// Будут вычислены как положительные так и отрицательные импульсы. Информацию несут только длительности положительных.
// Макс буфер для этого * 2 чтобы поймать паузу
#define DMA_RAW_BUF_SIZE	64		//(2 * (1 + PULSES_IN_BURST + 1 + PULSES_IN_BURST)) округляем до 64
#define TOTAL_BUFF_SIZE		(TOTAL_CHANNELS * DMA_RAW_BUF_SIZE)
#define TOTAL_CHANNELS_32	8	// Количество каналов на 32-х битных таймерах
#define TOTAL_CHANNELS_16	8	// Количество каналов на 16-и битных таймерах


typedef struct {
    TIM_HandleTypeDef* htim;    // Указатель на таймер HAL
    uint32_t channel;           // Константа канала HAL (например, TIM_CHANNEL_1)
    uint8_t dma_id;             // Индекс в массиве hdma[] (например, TIM_DMA_ID_CC1)
} CaptureMap_t;

// Карта соответствия каналов таймеров каналам DMA. 16 каналов
extern const CaptureMap_t capture_map[TOTAL_CHANNELS];
// Локальные буферы для "сырых" данных всех 16 каналов
extern uint32_t dma_buffers_32[TOTAL_CHANNELS_32][DMA_RAW_BUF_SIZE];	// Буферы для 32-битных таймеров (TIM2, TIM5)

extern uint16_t dma_buffers_16[TOTAL_CHANNELS_16][DMA_RAW_BUF_SIZE];	// Буферы для 16-битных таймеров (TIM3, TIM4, TIM8)


extern void DMA_DataGrabber_Init(void);
// Собственны полезный memset когда стандартный не работает
void volatile_memset32(volatile uint32_t* dst, uint32_t val, uint32_t count);


#endif /* INC_DMA_DATA_GRABBER_H_ */
