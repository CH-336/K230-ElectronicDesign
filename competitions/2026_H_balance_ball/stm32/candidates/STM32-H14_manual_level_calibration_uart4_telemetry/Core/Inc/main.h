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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define Buzzer_Pin GPIO_PIN_0
#define Buzzer_GPIO_Port GPIOC
#define Key1_Pin GPIO_PIN_1
#define Key1_GPIO_Port GPIOC
#define Key2_Pin GPIO_PIN_2
#define Key2_GPIO_Port GPIOC
#define Key3_Pin GPIO_PIN_3
#define Key3_GPIO_Port GPIOC
#define Trig_Pin GPIO_PIN_4
#define Trig_GPIO_Port GPIOA
#define Turn_L2_Pin GPIO_PIN_7
#define Turn_L2_GPIO_Port GPIOE
#define Turn_L1_Pin GPIO_PIN_8
#define Turn_L1_GPIO_Port GPIOE
#define Turn_M_Pin GPIO_PIN_10
#define Turn_M_GPIO_Port GPIOE
#define Turn_R1_Pin GPIO_PIN_12
#define Turn_R1_GPIO_Port GPIOE
#define Turn_R2_Pin GPIO_PIN_15
#define Turn_R2_GPIO_Port GPIOE
#define motor3_2_Pin GPIO_PIN_13
#define motor3_2_GPIO_Port GPIOB
#define motor4_1_Pin GPIO_PIN_14
#define motor4_1_GPIO_Port GPIOB
#define motor4_2_Pin GPIO_PIN_15
#define motor4_2_GPIO_Port GPIOB
#define LED5_Pin GPIO_PIN_9
#define LED5_GPIO_Port GPIOD
#define LED6_Pin GPIO_PIN_11
#define LED6_GPIO_Port GPIOD
#define LED1_Pin GPIO_PIN_0
#define LED1_GPIO_Port GPIOD
#define LED2_Pin GPIO_PIN_1
#define LED2_GPIO_Port GPIOD
#define LED3_Pin GPIO_PIN_3
#define LED3_GPIO_Port GPIOD
#define motor1_1_Pin GPIO_PIN_6
#define motor1_1_GPIO_Port GPIOD
#define motor1_2_Pin GPIO_PIN_7
#define motor1_2_GPIO_Port GPIOD
#define motor2_1_Pin GPIO_PIN_4
#define motor2_1_GPIO_Port GPIOB
#define motor2_2_Pin GPIO_PIN_5
#define motor2_2_GPIO_Port GPIOB
#define SCL_Pin GPIO_PIN_8
#define SCL_GPIO_Port GPIOB
#define SDA_Pin GPIO_PIN_9
#define SDA_GPIO_Port GPIOB
#define motor3_1_Pin GPIO_PIN_0
#define motor3_1_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
