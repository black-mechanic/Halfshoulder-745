/*
 * Received_values_parser.h
 *
 *  Created on: 14 июл. 2026 г.
 *      Author: oav
 */

#ifndef INC_RECEIVED_VALUES_PARSER_H_
#define INC_RECEIVED_VALUES_PARSER_H_

void Init_parser_mechanisms(void);
void Process_Single_Channel_DMA_16(uint8_t ch, uint8_t local_ch);
void Process_Single_Channel_DMA_32(uint8_t ch, uint8_t local_ch);



#endif /* INC_RECEIVED_VALUES_PARSER_H_ */
