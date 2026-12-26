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
#include "stm32f1xx_hal.h"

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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
// 电机方向脚：PA4=左轮方向、PA5=右轮方向（TB6612 的 IN1 / DRV8701 的 PH）
#define L_Dir_Pin GPIO_PIN_4
#define L_Dir_GPIO_Port GPIOA
#define R_Dir_Pin GPIO_PIN_5
#define R_Dir_GPIO_Port GPIOA
// OLED 软件 IIC 引脚：PB0=SCL、PB1=SDA（由 BSP/soft_iic.c 模拟时序）
#define Si2c_SCL_Pin GPIO_PIN_0
#define Si2c_SCL_GPIO_Port GPIOB
#define Si2c_SDA_Pin GPIO_PIN_1
#define Si2c_SDA_GPIO_Port GPIOB
// 状态 LED：PB8=心跳（500ms 翻转）、PB9=状态指示
#define LED_heart_Pin GPIO_PIN_8
#define LED_heart_GPIO_Port GPIOB
#define LED_state_Pin GPIO_PIN_9
#define LED_state_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
