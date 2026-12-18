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
#define grey_X3_Pin GPIO_PIN_2
#define grey_X3_GPIO_Port GPIOE
#define grey_X4_Pin GPIO_PIN_3
#define grey_X4_GPIO_Port GPIOE
#define grey_X5_Pin GPIO_PIN_4
#define grey_X5_GPIO_Port GPIOE
#define grey_X6_Pin GPIO_PIN_5
#define grey_X6_GPIO_Port GPIOE
#define grey_X7_Pin GPIO_PIN_6
#define grey_X7_GPIO_Port GPIOE
#define grey_key_Pin GPIO_PIN_2
#define grey_key_GPIO_Port GPIOC
#define grey_reset_Pin GPIO_PIN_3
#define grey_reset_GPIO_Port GPIOC
#define LED2B_Pin GPIO_PIN_4
#define LED2B_GPIO_Port GPIOC
#define LED2R_Pin GPIO_PIN_5
#define LED2R_GPIO_Port GPIOC
#define LED1R_Pin GPIO_PIN_0
#define LED1R_GPIO_Port GPIOB
#define LED1G_Pin GPIO_PIN_1
#define LED1G_GPIO_Port GPIOB
#define grey_X8_Pin GPIO_PIN_7
#define grey_X8_GPIO_Port GPIOE
#define PWMA_Pin GPIO_PIN_9
#define PWMA_GPIO_Port GPIOE
#define PWMB_Pin GPIO_PIN_11
#define PWMB_GPIO_Port GPIOE
#define LED2G_Pin GPIO_PIN_15
#define LED2G_GPIO_Port GPIOE
#define AIN2_Pin GPIO_PIN_10
#define AIN2_GPIO_Port GPIOD
#define BIN2_Pin GPIO_PIN_11
#define BIN2_GPIO_Port GPIOD
#define LED1B_Pin GPIO_PIN_8
#define LED1B_GPIO_Port GPIOA
#define AIN1_Pin GPIO_PIN_0
#define AIN1_GPIO_Port GPIOD
#define BIN1_Pin GPIO_PIN_1
#define BIN1_GPIO_Port GPIOD
#define KEY1_Pin GPIO_PIN_3
#define KEY1_GPIO_Port GPIOD
#define KEY2_Pin GPIO_PIN_4
#define KEY2_GPIO_Port GPIOD
#define KEY2_EXTI_IRQn EXTI4_IRQn
#define KEY3_Pin GPIO_PIN_5
#define KEY3_GPIO_Port GPIOD
#define KEY4_Pin GPIO_PIN_6
#define KEY4_GPIO_Port GPIOD
#define STBY_Pin GPIO_PIN_7
#define STBY_GPIO_Port GPIOD
#define MPU_SCL_Pin GPIO_PIN_6
#define MPU_SCL_GPIO_Port GPIOB
#define MPU_SDA_Pin GPIO_PIN_7
#define MPU_SDA_GPIO_Port GPIOB
#define fengming_Pin GPIO_PIN_9
#define fengming_GPIO_Port GPIOB
#define grey_X1_Pin GPIO_PIN_0
#define grey_X1_GPIO_Port GPIOE
#define grey_X2_Pin GPIO_PIN_1
#define grey_X2_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
