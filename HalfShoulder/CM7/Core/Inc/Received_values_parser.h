/*
 * Received_values_parser.h
 *
 *  Created on: 14 июл. 2026 г.
 *      Author: oav
 */

#ifndef INC_RECEIVED_VALUES_PARSER_H_
#define INC_RECEIVED_VALUES_PARSER_H_

extern uint32_t overrun_m7_counters[TOTAL_CHANNELS];

void Init_parser_mechanisms(void);
void Process_Single_Channel_DMA(uint8_t ch, uint8_t half);



#endif /* INC_RECEIVED_VALUES_PARSER_H_ */
