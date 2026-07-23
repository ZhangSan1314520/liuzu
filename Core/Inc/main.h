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
#define LED1_Pin GPIO_PIN_3
#define LED1_GPIO_Port GPIOE
#define L3_TXEN_Pin GPIO_PIN_14
#define L3_TXEN_GPIO_Port GPIOE
#define L3_RXEN_Pin GPIO_PIN_15
#define L3_RXEN_GPIO_Port GPIOE
#define L1_TXEN_Pin GPIO_PIN_12
#define L1_TXEN_GPIO_Port GPIOB
#define L1_RXEN_Pin GPIO_PIN_13
#define L1_RXEN_GPIO_Port GPIOB
#define L6_TXEN_Pin GPIO_PIN_8
#define L6_TXEN_GPIO_Port GPIOC
#define L6_RXEN_Pin GPIO_PIN_9
#define L6_RXEN_GPIO_Port GPIOC
#define L4_RXEN_Pin GPIO_PIN_9
#define L4_RXEN_GPIO_Port GPIOA
#define L4_TXEN_Pin GPIO_PIN_10
#define L4_TXEN_GPIO_Port GPIOA
#define L5_TXEN_Pin GPIO_PIN_0
#define L5_TXEN_GPIO_Port GPIOD
#define L5_RXEN_Pin GPIO_PIN_1
#define L5_RXEN_GPIO_Port GPIOD
#define L2_TXEN_Pin GPIO_PIN_3
#define L2_TXEN_GPIO_Port GPIOD
#define L2_RXEN_Pin GPIO_PIN_4
#define L2_RXEN_GPIO_Port GPIOD
#define MPU9250_INT_Pin GPIO_PIN_9
#define MPU9250_INT_GPIO_Port GPIOB
#define MPU9250_INT_EXTI_IRQn EXTI9_5_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
