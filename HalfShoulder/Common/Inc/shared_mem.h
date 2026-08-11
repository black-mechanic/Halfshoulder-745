/*
 * Типы и структуры для межядерного обмена
 * *  Created on: 5 мая 2026 г.
 *      Author: oav
 */
#ifndef SHARED_MEM_H
#define SHARED_MEM_H

#include <stdint.h>

#define TOTAL_CHANNELS    16
#define HSEM_ID_DATA_READY  0

typedef uint32_t shared_val_t;
// Объявляем массив как внешний (extern) и обязательно volatile!
// Это заставит оба ядра работать с одной и той же областью памяти по имени.
extern volatile shared_val_t shared_channel;
extern volatile shared_val_t shared_chain[24*TOTAL_CHANNELS];	// Единый массив для всех 16 каналов в SRAM4 (0x38000000)
//extern uint32_t shared_channel;



#endif
