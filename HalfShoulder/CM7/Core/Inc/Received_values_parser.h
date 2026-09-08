/*
 * Received_values_parser.h
 *
 *  Created on: 14 июл. 2026 г.
 *      Author: oav
 */

#ifndef INC_RECEIVED_VALUES_PARSER_H_
#define INC_RECEIVED_VALUES_PARSER_H_


typedef struct __attribute__((packed, aligned(4))) {
	uint8_t Indx;
	uint8_t Udc;
	uint8_t AI_1;
	uint8_t Temp;
} CellState_t;

typedef struct {
    CellState_t cells[16]; // Массив из 16 ячеек (64 байта)
    uint8_t res1;          // Резерв 1
    uint8_t res2;          // Резерв 2
    uint8_t res3;          // Резерв 3
    uint8_t packet_crc;    // Байт под CRC-8 (68-й байт)
} Packet_t;

extern volatile CellState_t meas_cells[16];

void Init_parser_mechanisms(void);
void M7_Process_Shared_Data(void);
void M7_Sort_FastCells(CellState_t* cell_array);


#endif /* INC_RECEIVED_VALUES_PARSER_H_ */
