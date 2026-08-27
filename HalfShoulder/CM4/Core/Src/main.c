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
#include "tim.h"
#include "gpio.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "dma.h"
#include <string.h>
#include "UT_data_grabber.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* DUAL_CORE_BOOT_SYNC_SEQUENCE: Define for dual core boot synchronization    */
/*                             demonstration code based on hardware semaphore */
/* This define is present in both CM7/CM4 projects                            */
/* To comment when developping/debugging on a single core                     */
 //#define DUAL_CORE_BOOT_SYNC_SEQUENCE

#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U) /* HW semaphore 0*/
#endif
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
DMA_TypeDef*        fast_dma_base[TOTAL_CHANNELS];	// Порядок каналов DMA соответствует порядку таймеров в capture_map
uint32_t            fast_stream_num[TOTAL_CHANNELS]; // Вычисление для DMA_Stream_TypeDef
uint32_t            fast_tc_flag_mask[TOTAL_CHANNELS];	// Маска флага TC (Transfer Complete) для регистров LISR/HISR
DMA_Stream_TypeDef* fast_stream_ptr[TOTAL_CHANNELS];
uint32_t*           fast_buf0_ptr[TOTAL_CHANNELS];
uint32_t*           fast_buf1_ptr[TOTAL_CHANNELS];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
void Init_fast_DMA_cache(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

	HAL_InitTick(TICK_INT_PRIORITY);
	// Это позволяет остановить периферию во время отладки вместе с CPU
	// --- Для таймеров шины APB1 (Регистр APB1LFZ1) ---
//	DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM2; // Заморозка TIM2
//	DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM3; // Заморозка TIM3
//	DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM4; // Заморозка TIM4
//	DBGMCU->APB1LFZ1 |= DBGMCU_APB1LFZ1_DBG_TIM5; // Заморозка TIM5
//
//	// --- Для таймеров шины APB2 (Регистр APB2FZ) ---
//	DBGMCU->APB2FZ1  |= DBGMCU_APB2FZ1_DBG_TIM8;  // Заморозка TIM8
	HAL_Delay(1000);
  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

/* USER CODE BEGIN Boot_Mode_Sequence_1 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  /*HW semaphore Clock enable*/
  __HAL_RCC_HSEM_CLK_ENABLE();
  /* Activate HSEM notification for Cortex-M4*/
  HAL_HSEM_ActivateNotification(__HAL_HSEM_SEMID_TO_MASK(HSEM_ID_0));
  /*
  Domain D2 goes to STOP mode (Cortex-M4 in deep-sleep) waiting for Cortex-M7 to
  perform system initialization (system clock config, external memory configuration.. )
  */
  HAL_PWREx_ClearPendingEvent();
  HAL_PWREx_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_STOPENTRY_WFE, PWR_D2_DOMAIN);
  /* Clear HSEM flag */
  __HAL_HSEM_CLEAR_FLAG(__HAL_HSEM_SEMID_TO_MASK(HSEM_ID_0));

#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* Configure the system clock */
  SystemCoreClockUpdate();
  /* USER CODE END Init */

  /* USER CODE BEGIN SysInit */
  MX_DMA_Init();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
//  if(SystemCoreClock == 200000000){
//	  HAL_GPIO_WritePin(TLed_Green_GPIO_Port, TLed_Green_Pin, GPIO_PIN_SET);
//  }
  UT_DataGrabber_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  Init_fast_DMA_cache();
  uint32_t missed_requests_counter[16] = {0};
  memset(missed_requests_counter, 0, sizeof(missed_requests_counter));
  uint32_t ch_idx = 0;
  while (1)
  {
// Извлекаем базовые параметры из выровненных массивов
	DMA_TypeDef* dma_base = fast_dma_base[ch_idx];
	uint32_t stream_num   = fast_stream_num[ch_idx];
	uint32_t tc_mask      = fast_tc_flag_mask[ch_idx];

// Безопасное чтение регистра флагов (теперь без структур и указателей на указатели)
	uint32_t isr_value = (stream_num < 4U) ? dma_base->LISR : dma_base->HISR;

// Если флаг TC не взведен, сразу идем дальше
	if ((isr_value & tc_mask) == 0)
	{
		missed_requests_counter[ch_idx]++;
		if(missed_requests_counter[ch_idx] > 1024){	// За 1024 цикла while не было ни одного обращения к каналу
			__NOP();	// Принять решение об аварии или что-то ещё
		}
		ch_idx = (ch_idx + 1) & 0x0FU;
		continue;	// в текущем канале нет взведёных флагов - значит нет принятых данных
	}
// Есть данные в текущем канале
	missed_requests_counter[ch_idx] = 0;
// Читаем регистр конфигурации стрима напрямую
	DMA_Stream_TypeDef* stream = fast_stream_ptr[ch_idx];
	uint32_t cr = stream->CR;

// Высокоскоростной выбор готового буфера (Branchless)
	uint32_t* raw_data_ptr = (cr & DMA_SxCR_CT) ? fast_buf0_ptr[ch_idx] : fast_buf1_ptr[ch_idx];
// Быстрый и легальный сброс флага TC в железе
	if (stream_num < 4U) {
		dma_base->LIFCR = tc_mask;
	} else {
		dma_base->HIFCR = tc_mask;
	}
	__DSB(); // Гарантируем завершение операции записи на шине периферии

// Обработка данных
	UT_Process_PW_Data(raw_data_ptr, ch_idx);
	ch_idx = (ch_idx + 1) & 0x0FU;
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
void Init_fast_DMA_cache(void) {
    for (uint32_t i = 0; i < TOTAL_CHANNELS; i++) {
        TIM_HandleTypeDef* htim = capture_map[i].htim;
        DMA_HandleTypeDef* hdma = htim->hdma[capture_map[i].dma_id];
        DMA_Stream_TypeDef* stream = (DMA_Stream_TypeDef*)hdma->Instance;

        fast_stream_ptr[i] = stream;
        fast_buf0_ptr[i]   = &dma_buffer0[i * DMA_RAW_BUF_SIZE];
        fast_buf1_ptr[i]   = &dma_buffer1[i * DMA_RAW_BUF_SIZE];

        // Определение базы DMA
        DMA_TypeDef* dma_base = ((uint32_t)stream < (uint32_t)DMA2_Stream0) ? DMA1 : DMA2;
        fast_dma_base[i] = dma_base;

        // Безопасный расчет номера стрима для STM32H7
        // Стрим 0 начинается с адреса dma_base + 0x10. Каждый стрим занимает 0x18 байт.
        // Это физический размер блока регистров, выделенного под один конкретный поток (Stream)
        uint32_t stream_num = ((uint32_t)stream - ((uint32_t)dma_base + 0x10U)) / 0x18U;
        fast_stream_num[i] = stream_num;

        // Маска флага TC (Transfer Complete) для регистров LISR/HISR
        static const uint8_t flag_offsets[] = {5, 11, 21, 27, 5, 11, 21, 27};
        fast_tc_flag_mask[i] = 0x1U << flag_offsets[stream_num];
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
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Number = MPU_REGION_NUMBER1;
  MPU_InitStruct.BaseAddress = 0x10040000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_16KB;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;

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
