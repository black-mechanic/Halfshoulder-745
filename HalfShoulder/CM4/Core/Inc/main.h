/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define RXFB_C8_Pin GPIO_PIN_3
#define RXFB_C8_GPIO_Port GPIOA
#define RXFB_C7_Pin GPIO_PIN_10
#define RXFB_C7_GPIO_Port GPIOB
#define RXFB_C6_Pin GPIO_PIN_10
#define RXFB_C6_GPIO_Port GPIOH
#define RXFB_C3_Pin GPIO_PIN_11
#define RXFB_C3_GPIO_Port GPIOH
#define RXFB_C9_Pin GPIO_PIN_12
#define RXFB_C9_GPIO_Port GPIOH
#define RXFB_C1_Pin GPIO_PIN_12
#define RXFB_C1_GPIO_Port GPIOD
#define RXFB_C2_Pin GPIO_PIN_13
#define RXFB_C2_GPIO_Port GPIOD
#define RXFB_C4_Pin GPIO_PIN_14
#define RXFB_C4_GPIO_Port GPIOD
#define RXFB_C5_Pin GPIO_PIN_8
#define RXFB_C5_GPIO_Port GPIOJ
#define RXFB_C10_Pin GPIO_PIN_6
#define RXFB_C10_GPIO_Port GPIOC
#define RXFB_C11_Pin GPIO_PIN_7
#define RXFB_C11_GPIO_Port GPIOC
#define RXFB_C12_Pin GPIO_PIN_8
#define RXFB_C12_GPIO_Port GPIOC
#define RXFB_C13_Pin GPIO_PIN_9
#define RXFB_C13_GPIO_Port GPIOC
#define RXFB_C16_Pin GPIO_PIN_0
#define RXFB_C16_GPIO_Port GPIOI
#define RXFB_C15_Pin GPIO_PIN_15
#define RXFB_C15_GPIO_Port GPIOA
#define RXFB_C14_Pin GPIO_PIN_3
#define RXFB_C14_GPIO_Port GPIOB
#define TLed_Green_Pin GPIO_PIN_6
#define TLed_Green_GPIO_Port GPIOB
#define TBt_0_Pin GPIO_PIN_7
#define TBt_0_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
