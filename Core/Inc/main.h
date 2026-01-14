/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#define PY_G2_Pin GPIO_PIN_13
#define PY_G2_GPIO_Port GPIOC
#define MTR_IN2_Pin GPIO_PIN_14
#define MTR_IN2_GPIO_Port GPIOC
#define MTR_IN1_Pin GPIO_PIN_15
#define MTR_IN1_GPIO_Port GPIOC
#define PY2_CONT_Pin GPIO_PIN_0
#define PY2_CONT_GPIO_Port GPIOC
#define PY_G1_Pin GPIO_PIN_2
#define PY_G1_GPIO_Port GPIOC
#define PY1_CONT_Pin GPIO_PIN_3
#define PY1_CONT_GPIO_Port GPIOC
#define Y2_PWM_Pin GPIO_PIN_2
#define Y2_PWM_GPIO_Port GPIOA
#define Y1_PWM_Pin GPIO_PIN_3
#define Y1_PWM_GPIO_Port GPIOA
#define CS_UWB_Pin GPIO_PIN_4
#define CS_UWB_GPIO_Port GPIOA
#define BATTV_Pin GPIO_PIN_4
#define BATTV_GPIO_Port GPIOC
#define CS_BARO_Pin GPIO_PIN_5
#define CS_BARO_GPIO_Port GPIOC
#define CS_MAG_Pin GPIO_PIN_0
#define CS_MAG_GPIO_Port GPIOB
#define CS_IMU_Pin GPIO_PIN_1
#define CS_IMU_GPIO_Port GPIOB
#define MTR_PWM_Pin GPIO_PIN_10
#define MTR_PWM_GPIO_Port GPIOB
#define LED_GREEN_Pin GPIO_PIN_14
#define LED_GREEN_GPIO_Port GPIOB
#define LED_RED_Pin GPIO_PIN_15
#define LED_RED_GPIO_Port GPIOB
#define LED_YELLOW_Pin GPIO_PIN_6
#define LED_YELLOW_GPIO_Port GPIOC
#define CS_RF_Pin GPIO_PIN_7
#define CS_RF_GPIO_Port GPIOC
#define RF_SW_Pin GPIO_PIN_8
#define RF_SW_GPIO_Port GPIOA
#define RF_BUSY_Pin GPIO_PIN_9
#define RF_BUSY_GPIO_Port GPIOA
#define BUZZER_PWM_Pin GPIO_PIN_10
#define BUZZER_PWM_GPIO_Port GPIOA
#define PY_G3_Pin GPIO_PIN_14
#define PY_G3_GPIO_Port GPIOA
#define X1_PWM_Pin GPIO_PIN_15
#define X1_PWM_GPIO_Port GPIOA
#define PY3_CONT_Pin GPIO_PIN_11
#define PY3_CONT_GPIO_Port GPIOC
#define SD_DETECT_Pin GPIO_PIN_5
#define SD_DETECT_GPIO_Port GPIOB
#define X2_PWM_Pin GPIO_PIN_9
#define X2_PWM_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
