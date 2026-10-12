/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "crc.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include "SPI_Service.h"
#include "UART_service.h"
#include "shared_mem.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//#define DUAL_CORE_BOOT_SYNC_SEQUENCE
/* DUAL_CORE_BOOT_SYNC_SEQUENCE: Define for dual core boot synchronization    */
/*                             demonstration code based on hardware semaphore */
/* This define is present in both CM7/CM4 projects                            */
/* To comment when developping/debugging on a single core                     */
 //#define DUAL_CORE_BOOT_SYNC_SEQUENCE

#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
#ifndef HSEM_ID_15
#define HSEM_ID_15 (15U) /* HW semaphore 0*/
#endif
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// Объявляем маркеры из линкер-скрипта
extern uint32_t _si_fast_script;
extern uint32_t _s_fast_script;
extern uint32_t _e_fast_script;

extern __attribute__((aligned(4))) Packet_t tx_packet;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
void M4_Sort_FastCells(CellState_t* cell_array);
void Overvoltage_check(CellState_t* sort_cells);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void delay_us_test(uint32_t us) {
    uint32_t count = us * 100; // Подобрать коэффициент под частоту
    while(count !=0){
    	count--;
    	__NOP();
    }
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
// Всё это выполняется в M7
//	void SystemClock_Config(void);
//	void PeriphCommonClock_Config(void);
  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

/* USER CODE BEGIN Boot_Mode_Sequence_1 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  /*HW semaphore Clock enable*/
  __HAL_RCC_HSEM_CLK_ENABLE();
  /* Activate HSEM notification for Cortex-M4*/
  HAL_HSEM_ActivateNotification(__HAL_HSEM_SEMID_TO_MASK(HSEM_ID_15));
  /*
  Domain D2 goes to STOP mode (Cortex-M4 in deep-sleep) waiting for Cortex-M7 to
  perform system initialization (system clock config, external memory configuration.. )
  */
  HAL_PWREx_ClearPendingEvent();
  HAL_PWREx_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_STOPENTRY_WFE, PWR_D2_DOMAIN);
  /* Clear HSEM flag */
  __HAL_HSEM_CLEAR_FLAG(__HAL_HSEM_SEMID_TO_MASK(HSEM_ID_15));

#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */

/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* Configure the system clock */

  /* USER CODE END Init */

  /* USER CODE BEGIN SysInit */
  __HAL_RCC_SPI2_CLK_ENABLE();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI2_Init();
  MX_USART3_UART_Init();
  MX_CRC_Init();
  /* USER CODE BEGIN 2 */

  HAL_Delay(1000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */


  TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin << 16;

  while (1)
  {
	  TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin;
	  // Собираем данные ячеек из расшаренной с M7 памяти
	  Collect_Shared_Data_M4();

	  // Сортируем ячейки по возрастанию значений напряжениям
	  CellState_t* sort_cells = tx_packet.cells;
	  M4_Sort_FastCells(sort_cells);

	  // Расчёт контрольной суммы пакета для отправки по SPI
	  tx_packet.packet_crc = 0;
	  uint32_t crc_result = HAL_CRC_Calculate(&hcrc, (uint32_t*)&tx_packet, sizeof(Packet_t)/4);
	  tx_packet.packet_crc = (uint8_t)(crc_result & 0xFF);
	  TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin << 16;

	  // Периодически отправляем данные по SPI в STM32N647
	  Start_SPI2_TX_Interrupt();

	  // Контроль перенапряжения
	  Overvoltage_check(sort_cells);
	  // Небольшая пауза примерно 10 мкСек
	  //delay_us_test(10);

  }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

  /* USER CODE END 3 */
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_SPI2|RCC_PERIPHCLK_USART3;
  PeriphClkInitStruct.PLL3.PLL3M = 8;
  PeriphClkInitStruct.PLL3.PLL3N = 100;
  PeriphClkInitStruct.PLL3.PLL3P = 8;
  PeriphClkInitStruct.PLL3.PLL3Q = 16;
  PeriphClkInitStruct.PLL3.PLL3R = 2;
  PeriphClkInitStruct.PLL3.PLL3RGE = RCC_PLL3VCIRANGE_2;
  PeriphClkInitStruct.PLL3.PLL3VCOSEL = RCC_PLL3VCOWIDE;
  PeriphClkInitStruct.PLL3.PLL3FRACN = 0;
  PeriphClkInitStruct.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL3;
  PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_PLL3;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
// 1. Сохраняем текущие настройки компилятора
#pragma GCC push_options
#pragma GCC optimize ("O3")

#define SWAP_UDC(A, B) do { \
    uint32_t keyA = (A >> 8) & 0xFF; \
    uint32_t keyB = (B >> 8) & 0xFF; \
    if (keyA > keyB) {               \
        uint32_t tmp = A;            \
        A = B;                       \
        B = tmp;                     \
    }                                \
} while(0)

__attribute__((section(".RamFunc"), noinline))
void M4_Sort_FastCells(CellState_t* cell_array)
{
    uint32_t* r = (uint32_t*)cell_array;

// Загрузка 16 структур в регистры процессора
	uint32_t c0  = r[0];  uint32_t c1  = r[1];  uint32_t c2  = r[2];  uint32_t c3  = r[3];
	uint32_t c4  = r[4];  uint32_t c5  = r[5];  uint32_t c6  = r[6];  uint32_t c7  = r[7];
	uint32_t c8  = r[8];  uint32_t c9  = r[9];  uint32_t c10 = r[10]; uint32_t c11 = r[11];
	uint32_t c12 = r[12]; uint32_t c13 = r[13]; uint32_t c14 = r[14]; uint32_t c15 = r[15];

    // --- ПОЛНЫЙ ЭТАЛОННЫЙ ГРАФ БЭТЧЕРА (63 ОПЕРАЦИИ) ---
    SWAP_UDC(c0, c1);   SWAP_UDC(c2, c3);   SWAP_UDC(c0, c2);   SWAP_UDC(c1, c3);
    SWAP_UDC(c1, c2);   SWAP_UDC(c4, c5);   SWAP_UDC(c6, c7);   SWAP_UDC(c4, c6);
    SWAP_UDC(c5, c7);   SWAP_UDC(c5, c6);   SWAP_UDC(c0, c4);   SWAP_UDC(c2, c6);
    SWAP_UDC(c2, c4);   SWAP_UDC(c1, c5);   SWAP_UDC(c3, c7);   SWAP_UDC(c3, c5);
    SWAP_UDC(c1, c2);   SWAP_UDC(c3, c4);   SWAP_UDC(c5, c6);   SWAP_UDC(c8, c9);
    SWAP_UDC(c10, c11); SWAP_UDC(c8, c10);  SWAP_UDC(c9, c11);  SWAP_UDC(c9, c10);
    SWAP_UDC(c12, c13); SWAP_UDC(c14, c15); SWAP_UDC(c12, c14); SWAP_UDC(c13, c15);
    SWAP_UDC(c13, c14); SWAP_UDC(c8, c12);  SWAP_UDC(c10, c14); SWAP_UDC(c10, c12);
    SWAP_UDC(c9, c13);  SWAP_UDC(c11, c15); SWAP_UDC(c11, c13); SWAP_UDC(c9, c10);
    SWAP_UDC(c11, c12); SWAP_UDC(c13, c14); SWAP_UDC(c0, c8);   SWAP_UDC(c4, c12);
    SWAP_UDC(c4, c8);   SWAP_UDC(c2, c10);  SWAP_UDC(c6, c14);  SWAP_UDC(c6, c10);
    SWAP_UDC(c2, c4);   SWAP_UDC(c6, c8);   SWAP_UDC(c10, c12); SWAP_UDC(c1, c9);
    SWAP_UDC(c5, c13);  SWAP_UDC(c5, c9);   SWAP_UDC(c3, c11);  SWAP_UDC(c7, c15);
    SWAP_UDC(c7, c11);  SWAP_UDC(c3, c5);   SWAP_UDC(c7, c9);   SWAP_UDC(c11, c13);
    SWAP_UDC(c1, c2);   SWAP_UDC(c3, c4);   SWAP_UDC(c5, c6);   SWAP_UDC(c7, c8);
    SWAP_UDC(c9, c10);  SWAP_UDC(c11, c12); SWAP_UDC(c13, c14);

// Выгрузка полностью отсортированных результатов обратно в RAM
	r[0]  = c0;  r[1]  = c1;  r[2]  = c2;  r[3]  = c3;
	r[4]  = c4;  r[5]  = c5;  r[6]  = c6;  r[7]  = c7;
	r[8]  = c8;  r[9]  = c9;  r[10] = c10; r[11] = c11;
	r[12] = c12; r[13] = c13; r[14] = c14; r[15] = c15;
}
//#undef FAST_SWAP_BY_KEY
#undef SWAP_UDC
#pragma GCC pop_options

void Overvoltage_check(CellState_t* sort_cells)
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
		//Авария
		HAL_GPIO_WritePin(Rx_CLK_GPIO_Port, Rx_CLK_Pin, GPIO_PIN_RESET);

		while(1){
			TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin;
			HAL_Delay(250);
			TLed_Green_GPIO_Port->BSRR = (uint32_t)TLed_Green_Pin << 16;
			HAL_Delay(250);
		}
	}
}
/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x08100000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_512KB;
  MPU_InitStruct.SubRegionDisable = 0x0;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL1;
  MPU_InitStruct.AccessPermission = MPU_REGION_PRIV_RO;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Number = MPU_REGION_NUMBER1;
  MPU_InitStruct.BaseAddress = 0x38000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_64KB;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */

  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
