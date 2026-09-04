/*
 * Типы и структуры для межядерного обмена
 * Created on: 5 мая 2026 г.
 * Author: oav
 */
#ifndef SHARED_MEM_H
#define SHARED_MEM_H

#include <stdint.h>

#define TOTAL_CHANNELS      16
#define HSEM_ID_DATA_READY  0

typedef uint32_t shared_val_t;

// Единый массив для всех 16 каналов в SRAM4 (0x38000000)
// extern volatile гарантирует, что КАЖДЫЙ тик импульса будет читаться из физической RAM
extern volatile shared_val_t shared_chain[24 * TOTAL_CHANNELS];

// Массив флагов готовности каналов (0 - свободно для M4, 1 - готово для M7)
// Он ТАКЖЕ должен лежать в SRAM4 и быть видимым обоим ядрам!
extern volatile uint8_t channel_ready[TOTAL_CHANNELS];

#endif /* SHARED_MEM_H */

