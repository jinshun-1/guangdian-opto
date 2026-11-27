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
#include "stm32f4xx_hal.h"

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
#define SWITCH_Pin GPIO_PIN_1
#define SWITCH_GPIO_Port GPIOC
#define CONFIRM_Pin GPIO_PIN_3
#define CONFIRM_GPIO_Port GPIOC
#define F103_TX_Pin GPIO_PIN_2
#define F103_TX_GPIO_Port GPIOA
#define F103_RX_Pin GPIO_PIN_3
#define F103_RX_GPIO_Port GPIOA
#define UP_F7_TX_Pin GPIO_PIN_9
#define UP_F7_TX_GPIO_Port GPIOA
#define UP_F7_RX_Pin GPIO_PIN_10
#define UP_F7_RX_GPIO_Port GPIOA
#define L_SERVO_Pin GPIO_PIN_15
#define L_SERVO_GPIO_Port GPIOA
#define IMU_TX_Pin GPIO_PIN_10
#define IMU_TX_GPIO_Port GPIOC
#define IMU_RX_Pin GPIO_PIN_11
#define IMU_RX_GPIO_Port GPIOC
#define K230_TX_Pin GPIO_PIN_12
#define K230_TX_GPIO_Port GPIOC
#define K230_RX_Pin GPIO_PIN_2
#define K230_RX_GPIO_Port GPIOD
#define R_SERVO_Pin GPIO_PIN_3
#define R_SERVO_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
