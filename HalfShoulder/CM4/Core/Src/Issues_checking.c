/*
 * Issues_checking.c
 *
 *  Created on: 19 окт. 2026 г.
 *      Author: Andrey Olinchuk
 */


#include "Issues_checking.h"

// "Масштаб" для перевода значения с АЦП в вольты
#define VOLTAGE_SCALE	7.64f

// Проверка на выбросы больше нормы
#define MAXIMUM_NUMBER_OF_ERRORS	5
#define MAX_DIFF_VOLTAGE	345	// Допустимое значение разницы для ячейки (Вольт)
// Массив для накапливания ошибок по ячейкам 1 - 16
uint32_t diff_fault_counter[16] = {0};

// Массив для накапливания ошибок по разнице 1 - 16
uint32_t diff_min_max_counter = 0;


// Если требуется проверка на максимальное напряжение в любой из ячеек
#define CHECK_MAX_VOLTAGE			// Разрешает программный блок проверки
#if defined(CHECK_MAX_VOLTAGE)
#define MAX_VOLTAGE			750	// Максимально допустимое напряжение в вольтах
const uint8_t Max_Voltage = (uint8_t)(MAX_VOLTAGE / VOLTAGE_SCALE);
uint32_t max_fault_counter = 0;
#endif

// Максимально допустимая разница напряжения в ячейках. В "попугаях" АЦП.
const uint8_t Max_Voltage_diff = (uint8_t)(MAX_DIFF_VOLTAGE / VOLTAGE_SCALE);

//Соответствие индекса ячейки, номеру порта (для индикации overvoltage)
const uint8_t index_to_portN[] = {15, 14, 7, 8, 10, 11, 12, 13, 1, 2, 4, 5, 6, 3, 9, 16};

// --------------------------------------------------------
// Общие функции для внутреннего пользования

void Signal_and_Get_Stuck(uint8_t N)
{
	//Погасить пин что означает сигнал "Авария"
	HAL_GPIO_WritePin(Rx_CLK_GPIO_Port, Rx_CLK_Pin, GPIO_PIN_RESET);
	return;
	if(N == 20)
	{
		while(1){
			TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin;
			HAL_Delay(150);
			TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin << 16;
			HAL_Delay(150);
		}
	}
	if(N == 30)
	{
		while(1){
			TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin;
			HAL_Delay(500);
			TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin << 16;
			HAL_Delay(500);
		}
	}
	while(1){
		uint8_t pulses = index_to_portN[N];
		while(pulses != 0)
		{
			TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin;
			HAL_Delay(250);
			TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin << 16;
			HAL_Delay(250);
			pulses--;
		}
		HAL_Delay(2000);
	}
}

uint8_t Get_Criteria_Voltage(CellState_t* sort_cells)
{
	uint8_t mean_sum = 0;
	for(uint32_t i=4; i<12; i++)
	{
		mean_sum += sort_cells[i].Udc;
	}

	mean_sum = mean_sum / 8;
	return mean_sum;
}
// --------------------------------------------------------
// Функции вызываемые извне

void Init_Overload_protection(void)
{
	// Порты отвечающие за выдачу сигнала HALT
	// Они уже в настройке подтянуты к "1", но ставим их дополнительно.
	HAL_GPIO_WritePin(Rx_CLK_GPIO_Port, Rx_CLK_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(En_RxCLK_GPIO_Port, En_RxCLK_Pin, GPIO_PIN_SET);
	for(uint32_t i = 0; i < 16; i++)
	{
		diff_fault_counter[i] = 0;
	}
}

void Overload_based_on_average(CellState_t* sort_cells)
{
	float max = (float)(sort_cells[15].Udc);
	float min = (float)(sort_cells[0].Udc);
	float mean_sum = 0;

	for(uint32_t i=3; i<13; i++)
	{
		mean_sum += sort_cells[i].Udc;
	}

	mean_sum = mean_sum / 10;
	if ((max > mean_sum * 1.2f) || (min < mean_sum * 0.8f))
	{
		Signal_and_Get_Stuck(1);
	}
}

void Overload_based_on_cell_checks(CellState_t* sort_cells)
{
	uint8_t Criteria = Get_Criteria_Voltage(sort_cells);
	uint32_t cell_N = 15;

	while(cell_N !=0)
	{
		// Напряжение на N-ой ячейке в "попугаях"
	    uint8_t U_Cell = sort_cells[cell_N].Udc;

	    // Вычисление модуля разницы в одну строчку без ветвления на уровне процессора
	    uint8_t diff = (U_Cell > Criteria) ? (U_Cell - Criteria) : (Criteria - U_Cell);

	    if(diff > Max_Voltage_diff)
	    {	// Ячейка "больна". Накапливаем счётчик до MAXIMUM_NUMBER_OF_ERRORS
	    	diff_fault_counter[cell_N]++;
	    	if(diff_fault_counter[cell_N] > MAXIMUM_NUMBER_OF_ERRORS)
	    	{	// Программа включает HALT и зависает с ошибкой
	    		Signal_and_Get_Stuck((sort_cells[cell_N].Indx));
	    	}
	    }else{
	    	// Ошибка не подтвердилась. Сбрасываем счётчик ошибок.
	    	diff_fault_counter[cell_N] = 0;
	    }

	    cell_N--;
	}
#if defined(CHECK_MAX_VOLTAGE)
	if(sort_cells[15].Udc > MAX_VOLTAGE)
	{
		max_fault_counter++;
		if(max_fault_counter > MAXIMUM_NUMBER_OF_ERRORS)
		{
			Signal_and_Get_Stuck(20);
		}
	}else{
		max_fault_counter = 0;
	}
#endif
}

#define CELLS_COUNT    16
#define EXPECTED_STATE 0x80UL
// Ожидаемое аварийное значение State в 3-м байте 32-битного слова (little-endian)
#define STATE_ERROR_MASK 0x007F0000UL
#define EXPECTED_WORD  (EXPECTED_STATE << 16)

void Overload_based_on_max_checks(CellState_t* sort_cells)
{
	// Напряжение на N-ой ячейке в "попугаях"
	uint8_t U_Cell_max = sort_cells[15].Udc;
	uint8_t U_Cell_min = sort_cells[0].Udc;

	if((U_Cell_max - U_Cell_min) > Max_Voltage_diff)
	{
		diff_min_max_counter++;
		if(diff_min_max_counter > MAXIMUM_NUMBER_OF_ERRORS)
		{	// Программа включает HALT и зависает с ошибкой
			Signal_and_Get_Stuck(30);
		}
	}else{
		// Ошибка не подтвердилась. Сбрасываем счётчик ошибок.
		diff_min_max_counter = 0;
	}

	if(U_Cell_max > Max_Voltage)
	{
		max_fault_counter++;
		if(max_fault_counter > MAXIMUM_NUMBER_OF_ERRORS)
		{
			Signal_and_Get_Stuck(20);
		}
	}else{
		max_fault_counter = 0;
	}
	// Здесь идёт проверка на сбойную ячейку != 0x80
	// Читаем структуру как единое 32-битное слово (благодаря aligned(4))
	const uint32_t* p_word = (const uint32_t*)sort_cells;
	uint8_t fault_cell_indx = 0xFF; // 0xFF = ошибок нет (если номера ячеек 0..15)

	for (uint32_t i = 0; i < CELLS_COUNT; i++)
	{
		// Маска отбросит Indx, Udc и Temp за одну инструкцию AND.
		if (p_word[i] & STATE_ERROR_MASK)
		{
			// Младший байт (0xFF) в little-endian — это поле Indx
			fault_cell_indx = (uint8_t)(p_word[i] & 0xFFUL);
			break;
		}
	}

	if (fault_cell_indx != 0xFF)
	{
		// В fault_cell_indx лежит номер сбойной ячейки (поле Indx)
		Signal_and_Get_Stuck(fault_cell_indx);
	}

}
