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
#include "stm32u5xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "BG95.h"
#include "Gtracker_system.h"
#include <stdio.h>
#include "BME280.h"
#include "UART_system.h"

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
#define AP_READY_Pin GPIO_PIN_13
#define AP_READY_GPIO_Port GPIOC
#define MAIN_DTR_Pin GPIO_PIN_14
#define MAIN_DTR_GPIO_Port GPIOC
#define MAIN_DCD_Pin GPIO_PIN_15
#define MAIN_DCD_GPIO_Port GPIOC
#define BG95_GPIO1_Pin GPIO_PIN_0
#define BG95_GPIO1_GPIO_Port GPIOH
#define PWR_KEY_Pin GPIO_PIN_1
#define PWR_KEY_GPIO_Port GPIOH
#define RESET_Pin GPIO_PIN_15
#define RESET_GPIO_Port GPIOB
#define MCU_STATUS_R_Pin GPIO_PIN_11
#define MCU_STATUS_R_GPIO_Port GPIOA
#define MCU_STAUS_G_Pin GPIO_PIN_12
#define MCU_STAUS_G_GPIO_Port GPIOA
#define BG95_GPIO2_Pin GPIO_PIN_3
#define BG95_GPIO2_GPIO_Port GPIOB
#define _3V9PS_EN_Pin GPIO_PIN_4
#define _3V9PS_EN_GPIO_Port GPIOB
#define _3V9PS_PSMODE_Pin GPIO_PIN_6
#define _3V9PS_PSMODE_GPIO_Port GPIOB
#define PON_TRIG_Pin GPIO_PIN_8
#define PON_TRIG_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
