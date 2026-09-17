/*
 * Типы и структуры для межядерного обмена
 * Created on: 5 мая 2026 г.
 * Исправлено 10 сентября 2026 г.
 * Author: oav
 */

#ifndef SHARED_DATA_H
#define SHARED_DATA_H

#include <stdint.h>

#define TOTAL_CHANNELS      16
#define HSEM_ID_BASE 0 // Используем семафоры от 0 до 15

// Строго 4 байта, упакована и выровнена по границе 32 бит
typedef struct __attribute__((packed, aligned(4))) {
    uint8_t Indx;
    uint8_t Udc;
    uint8_t AI_1;
    uint8_t Temp;
} CellState_t;

// Общая структура обмена в SRAM4 (всего 64 байта)
typedef struct {
    CellState_t channels[16];
} SharedMemory_t;

// Объявляем внешнюю переменную, привязанную к секции линкера
//extern volatile SharedMemory_t shared_data __attribute__((section(".SHARE_SRAM4"), aligned(4)));
// Базовый физический адрес SRAM4 в STM32H7
#define SHARED_RAM_ADDR   0x38000000

// Объявляем shared_data как указатель на этот адрес
#define shared_data (*(volatile SharedMemory_t *) SHARED_RAM_ADDR)

#endif
