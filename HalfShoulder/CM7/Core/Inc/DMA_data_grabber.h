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
#define DMA_RAW_BUF_SIZE	(2 * (1 + PULSES_IN_BURST + 1 + PULSES_IN_BURST))
#define TOTAL_BUFF_SIZE		(TOTAL_CHANNELS * DMA_RAW_BUF_SIZE)

typedef struct {
    TIM_HandleTypeDef* htim;    // Указатель на таймер HAL
    uint32_t channel;           // Константа канала HAL (например, TIM_CHANNEL_1)
    uint8_t dma_id;             // Индекс в массиве hdma[] (например, TIM_DMA_ID_CC1)
} CaptureMap_t;

// Двойные локальные буферы для "сырых" данных всех 16 каналов
extern uint32_t dma_buffer0[TOTAL_BUFF_SIZE];
extern uint32_t dma_buffer1[TOTAL_BUFF_SIZE];

// Карта соответствия каналов таймеров каналам DMA. 16 каналов
extern const CaptureMap_t capture_map[TOTAL_CHANNELS];

extern void DMA_DataGrabber_Init(void);
//--------------------------------

void Init_fast_DMA_cache(void);


void UT_Process_PW_Data(uint32_t* buff, uint32_t channel);
void volatile_memset32(volatile uint32_t* dst, uint32_t val, uint32_t count);


#endif /* INC_DMA_DATA_GRABBER_H_ */
