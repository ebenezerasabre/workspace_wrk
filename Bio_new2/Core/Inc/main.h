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
#define LO_HC_Pin GPIO_PIN_13
#define LO_HC_GPIO_Port GPIOC
#define STAT2_Pin GPIO_PIN_1
#define STAT2_GPIO_Port GPIOA
#define ADC1_IN2_Pin GPIO_PIN_2
#define ADC1_IN2_GPIO_Port GPIOA
#define LO_LC_Pin GPIO_PIN_3
#define LO_LC_GPIO_Port GPIOA
#define GAIN_Pin GPIO_PIN_4
#define GAIN_GPIO_Port GPIOA
#define PHASE_Pin GPIO_PIN_5
#define PHASE_GPIO_Port GPIOA
#define Vref_GPD_Pin GPIO_PIN_6
#define Vref_GPD_GPIO_Port GPIOA
#define LO_LV_Pin GPIO_PIN_7
#define LO_LV_GPIO_Port GPIOA
#define mux_i_a_Pin GPIO_PIN_0
#define mux_i_a_GPIO_Port GPIOB
#define mux_i_b_Pin GPIO_PIN_1
#define mux_i_b_GPIO_Port GPIOB
#define TX3_D0_Pin GPIO_PIN_10
#define TX3_D0_GPIO_Port GPIOB
#define RX3_D0_Pin GPIO_PIN_11
#define RX3_D0_GPIO_Port GPIOB
#define SPI2_CS_Pin GPIO_PIN_14
#define SPI2_CS_GPIO_Port GPIOB
#define RESET_Pin GPIO_PIN_6
#define RESET_GPIO_Port GPIOC
#define DATA_Pin GPIO_PIN_7
#define DATA_GPIO_Port GPIOC
#define LO_HV_Pin GPIO_PIN_8
#define LO_HV_GPIO_Port GPIOC
#define mux_v_a_Pin GPIO_PIN_9
#define mux_v_a_GPIO_Port GPIOC
#define mux_v_b_Pin GPIO_PIN_8
#define mux_v_b_GPIO_Port GPIOA
#define SHDN_6Vboost_Pin GPIO_PIN_12
#define SHDN_6Vboost_GPIO_Port GPIOA
#define mux_m_a_Pin GPIO_PIN_15
#define mux_m_a_GPIO_Port GPIOA
#define mux_m_b_Pin GPIO_PIN_10
#define mux_m_b_GPIO_Port GPIOC
#define lead_off_m_Pin GPIO_PIN_11
#define lead_off_m_GPIO_Port GPIOC
#define lead_off_p_Pin GPIO_PIN_5
#define lead_off_p_GPIO_Port GPIOB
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
