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
#define LOC_plus_Pin GPIO_PIN_13
#define LOC_plus_GPIO_Port GPIOC
#define ECG_Pin GPIO_PIN_2
#define ECG_GPIO_Port GPIOA
#define LOC_minus_Pin GPIO_PIN_3
#define LOC_minus_GPIO_Port GPIOA
#define GAIN1_Pin GPIO_PIN_4
#define GAIN1_GPIO_Port GPIOA
#define LO_minus_1_Pin GPIO_PIN_7
#define LO_minus_1_GPIO_Port GPIOA
#define mux_i_a_Pin GPIO_PIN_0
#define mux_i_a_GPIO_Port GPIOB
#define mux_i_b_Pin GPIO_PIN_1
#define mux_i_b_GPIO_Port GPIOB
#define RESET_Pin GPIO_PIN_6
#define RESET_GPIO_Port GPIOC
#define DATA_Pin GPIO_PIN_7
#define DATA_GPIO_Port GPIOC
#define LO_plus_1_Pin GPIO_PIN_8
#define LO_plus_1_GPIO_Port GPIOC
#define mux_v_a_Pin GPIO_PIN_9
#define mux_v_a_GPIO_Port GPIOC
#define mux_v_b_Pin GPIO_PIN_8
#define mux_v_b_GPIO_Port GPIOA
#define mux_m_a_Pin GPIO_PIN_15
#define mux_m_a_GPIO_Port GPIOA
#define mux_m_b_Pin GPIO_PIN_10
#define mux_m_b_GPIO_Port GPIOC
#define FQ_UD_Pin GPIO_PIN_8
#define FQ_UD_GPIO_Port GPIOB
#define W_CLK_Pin GPIO_PIN_9
#define W_CLK_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
