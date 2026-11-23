/*
 * Issues_checking.h
 *
 *  Created on: 19 окт. 2026 г.
 *      Author: oav
 */

#ifndef INC_ISSUES_CHECKING_H_
#define INC_ISSUES_CHECKING_H_

#include "main.h"
#include "shared_mem.h"


void Init_Overload_protection(void);
void Overload_based_on_average(CellState_t* sort_cells);
void Overload_based_on_cell_checks(CellState_t* sort_cells);
void Overload_based_on_max_checks(CellState_t* sort_cells);

#endif /* INC_ISSUES_CHECKING_H_ */
