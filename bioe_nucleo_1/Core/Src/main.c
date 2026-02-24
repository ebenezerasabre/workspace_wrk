/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//#define AD9851_DATA_PIN_Pin GPIO_PIN_4
//#define AD9851_DATA_PIN_GPIO_Port GPIOB
//#define AD9851_RESET_PIN_Pin GPIO_PIN_5
//#define AD9851_RESET_PIN_GPIO_Port GPIOB

#define pulseHigh(pin)  { HAL_GPIO_WritePin(pin##_GPIO_Port, pin##_Pin, GPIO_PIN_SET); \
                          HAL_GPIO_WritePin(pin##_GPIO_Port, pin##_Pin, GPIO_PIN_RESET); }

#define AD9850_CLOCK                     180000000

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */



// code from prof


// --- Hardware Pin Definitions (Change these to match your PCB) ---
//#define AD9851_GPIO_PORT    GPIOA
//#define AD9851_W_CLK_PIN    GPIO_PIN_5   // Serial Clock
//#define AD9851_FQ_UD_PIN    GPIO_PIN_6   // Frequency Update
//#define AD9851_DATA_PIN     GPIO_PIN_7   // Serial Data (D7 on AD9851)
//#define AD9851_RESET_PIN    GPIO_PIN_4   // Reset Pin

// --- Constants ---
// If using a 30 MHz crystal with 6x Multiplier enabled, System Clock is 180 MHz
#define AD9851_SYSTEM_CLOCK 180000000

void AD9851_Init(void);
void AD9851_Reset_Serial_Mode(void);
void AD9851_SetFrequency(double frequency);

// Helper macro for toggling pins

#define SET_PINW(PIN)   HAL_GPIO_WritePin(AD9851_W_CLK_PIN_GPIO_Port, PIN, GPIO_PIN_SET)
#define CLR_PINW(PIN)   HAL_GPIO_WritePin(AD9851_W_CLK_PIN_GPIO_Port, PIN, GPIO_PIN_RESET)

#define SET_PINF(PIN)   HAL_GPIO_WritePin(AD9851_FQ_UD_PIN_GPIO_Port, PIN, GPIO_PIN_SET)
#define CLR_PINF(PIN)   HAL_GPIO_WritePin(AD9851_FQ_UD_PIN_GPIO_Port, PIN, GPIO_PIN_RESET)

#define SET_PIND(PIN)   HAL_GPIO_WritePin(AD9851_DATA_PIN_GPIO_Port, PIN, GPIO_PIN_SET)
#define CLR_PIND(PIN)   HAL_GPIO_WritePin(AD9851_DATA_PIN_GPIO_Port, PIN, GPIO_PIN_RESET)

#define SET_PINR(PIN)   HAL_GPIO_WritePin(AD9851_RESET_PIN_GPIO_Port, PIN, GPIO_PIN_SET)
#define CLR_PINR(PIN)   HAL_GPIO_WritePin(AD9851_RESET_PIN_GPIO_Port, PIN, GPIO_PIN_RESET)



/**
 * @brief  Initializes GPIOs and puts AD9851 into Serial Mode.
 */
void AD9851_Init(void) {
    // NOTE: Ensure you have enabled the GPIO Clock in main.c (e.g., __HAL_RCC_GPIOA_CLK_ENABLE())
    // and configured these pins as GPIO_MODE_OUTPUT_PP in your HAL_GPIO_Init structure.

    // 1. Initial State
    CLR_PINW(AD9851_W_CLK_PIN_Pin);
    CLR_PINF(AD9851_FQ_UD_PIN_Pin);
    CLR_PIND(AD9851_DATA_PIN_Pin);
    CLR_PINR(AD9851_RESET_PIN_Pin);

    HAL_Delay(10); // Wait for power stabilization

    // 2. Perform the Magic Sequence to enable Serial Mode
    AD9851_Reset_Serial_Mode();
}


/**
 * @brief  The specific sequence required to switch AD9851 from default Parallel to Serial mode.
 * Ref: Datasheet Figure 10 / Serial Load Sequence.
 */
void AD9851_Reset_Serial_Mode(void) {
    // 1. Pulse RESET
    SET_PINR(AD9851_RESET_PIN_Pin);
    HAL_Delay(1);
    CLR_PINR(AD9851_RESET_PIN_Pin);
    HAL_Delay(1);

    // 2. Pulse W_CLK (Clock)
    // This loads the parallel data (which is hardwired to 0) into the chip.
    // This specific clock pulse tells the chip "Parallel load enabled"
    // BUT since we hardwired D0-D2 to ground, it sets the mode to Serial.
    SET_PINW(AD9851_W_CLK_PIN_Pin);
    HAL_Delay(1);
    CLR_PINW(AD9851_W_CLK_PIN_Pin);
    HAL_Delay(1);

    // 3. Pulse FQ_UD (Frequency Update)
    // This latches the mode setting.
    SET_PINF(AD9851_FQ_UD_PIN_Pin);
    HAL_Delay(1);
    CLR_PINF(AD9851_FQ_UD_PIN_Pin);
    HAL_Delay(1);

    // The chip is now expecting Serial Data on pin D7.
}



void AD9851_SetFrequency(double frequency) {
    uint32_t tuning_word;
    uint8_t control_byte = 0x00;

    // 1. Calculate Tuning Word
    // Formula: TuningWord = (Frequency * 2^32) / SystemClock
    tuning_word = (uint32_t)((frequency * 4294967296.0) / AD9851_SYSTEM_CLOCK);

    // 2. Configure Control Byte
    // Bit 0 of Control Byte (LSB) = 6x Multiplier Enable.
    // If you are using a 30MHz oscillator to get 180MHz, you MUST set this bit.
    control_byte = 0x01; // Enable 6x Multiplier.
                         // Use 0x00 if you have a 180MHz external clock source directly.

    // 3. Bit-Bang the Data (LSB First)

    // --- Send 32-bit Frequency Word ---
    for (int i = 0; i < 32; i++) {
        // Output the LSB of the tuning word
        if (tuning_word & 0x01) {
            SET_PIND(AD9851_DATA_PIN_Pin);
        } else {
            CLR_PIND(AD9851_DATA_PIN_Pin);
        }

        // Pulse Clock
        SET_PINW(AD9851_W_CLK_PIN_Pin);
        // Small delay if GPIO is extremely fast (STM32F4 @ 168MHz might need a few NOPs)
        // For standard GPIO speeds, just toggling is usually fine.
        CLR_PINW(AD9851_W_CLK_PIN_Pin);

        // Shift next bit
        tuning_word >>= 1;
    }

    // --- Send 8-bit Control Byte ---
    for (int i = 0; i < 8; i++) {
        if (control_byte & 0x01) {
            SET_PIND(AD9851_DATA_PIN_Pin);
        } else {
            CLR_PIND(AD9851_DATA_PIN_Pin);
        }

        SET_PINW(AD9851_W_CLK_PIN_Pin);
        CLR_PINW(AD9851_W_CLK_PIN_Pin);

        control_byte >>= 1;
    }

    // 4. Latch the data into the output with FQ_UD
    SET_PINF(AD9851_FQ_UD_PIN_Pin);
    // Keep high for a moment (datasheet says min 7ns, one instruction is plenty)
    CLR_PINF(AD9851_FQ_UD_PIN_Pin);
}








/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */



void setup(){
	int n = 0;
	PINW(AD9851_W_CLK_PIN_Pin);
//
//	HAL_GPIO_WritePin(MUX_M_A_GPIO_Port, MUX_M_A_Pin, GPIO_PIN_SET);
//	HAL_GPIO_WritePin(MUX_M_B_GPIO_Port, MUX_M_B_Pin, GPIO_PIN_SET);
//
//
//	HAL_GPIO_WritePin(MUX_I_A_GPIO_Port, MUX_I_A_Pin, GPIO_PIN_SET);
//	HAL_GPIO_WritePin(MUX_I_B_GPIO_Port, MUX_I_B_Pin, GPIO_PIN_SET);
//
//
//	HAL_GPIO_WritePin(MUX_V_A_GPIO_Port, MUX_V_A_Pin, GPIO_PIN_SET);
//	HAL_GPIO_WritePin(MUX_V_B_GPIO_Port, MUX_V_B_Pin, GPIO_PIN_SET);

	/**
	 * Leads off detection
	 */



	/**
	 * Normal processing
	 */


	/**
	 * Calibration with mux
	 */


	/**
	// select B model for mux 1, Y0, XO
	HAL_GPIO_WritePin(MUX_I_A_GPIO_Port, MUX_I_A_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(MUX_I_B_GPIO_Port, MUX_I_B_Pin, GPIO_PIN_RESET);

	// select A model for mux 2, V
	HAL_GPIO_WritePin(MUX_V_A_GPIO_Port, MUX_V_A_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(MUX_V_B_GPIO_Port, MUX_V_B_Pin, GPIO_PIN_RESET);


	// connect to model 1
	HAL_GPIO_WritePin(MUX_M_A_GPIO_Port, MUX_M_A_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(MUX_M_B_GPIO_Port, MUX_M_B_Pin, GPIO_PIN_SET);

	// connect to model 2
	HAL_GPIO_WritePin(MUX_M_A_GPIO_Port, MUX_M_A_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(MUX_M_B_GPIO_Port, MUX_M_B_Pin, GPIO_PIN_RESET);

	// connect to model 3
	HAL_GPIO_WritePin(MUX_M_A_GPIO_Port, MUX_M_A_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(MUX_M_B_GPIO_Port, MUX_M_B_Pin, GPIO_PIN_SET);


**/



	switch(n){
	case 1:
		break;
	case 2:
		break;
	case 3:
		break;
	case 4:
		break;
	default:
		break;

	}




//	mode1, mode2, mode3
// calibration
// lead off
// process

}






void tfr_byte(uint8_t data);
void sendFrequency(double frequency);

// transfer a byte a bit at a time LSB first to DATA
void tfr_byte(uint8_t data)
{
  for (int i=0; i<8; i++, data>>=1) {
    HAL_GPIO_WritePin(AD9851_DATA_PIN_GPIO_Port, AD9851_DATA_PIN_Pin, data & 0x01);
    // pulse clock
    SET_PINW(AD9851_W_CLK_PIN_Pin);
    HAL_Delay(200);
    CLR_PINW(AD9851_W_CLK_PIN_Pin);
  }
}


// frequency of signwave (datasheet page 12) will be:
//   <sys clock> * <frequency tuning word> / 2^32
void sendFrequency(double frequency) {
  int32_t freq = frequency * 4294967295 / AD9851_SYSTEM_CLOCK;
  for (int b=0; b<4; b++, freq>>=8) {
    tfr_byte(freq & 0xFF);
  }
  tfr_byte(0x81);  // = 0x81: PLL ON + LSB-first mode
  // pulse FQ
  SET_PINF(AD9851_FQ_UD_PIN_Pin);
  HAL_Delay(200);
  CLR_PINF(AD9851_FQ_UD_PIN_Pin);
}



/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  // Initialize the AD9851
//  AD9851_Init();

  // Set Frequency to 10 MHz
//  AD9851_SetFrequency(5000);




  // init
//  CLR_PINR(AD9851_RESET_PIN_Pin);
//  CLR_PINW(AD9851_W_CLK_PIN_Pin);
//  CLR_PINF(AD9851_FQ_UD_PIN_Pin);
//  SET_PINR(AD9851_RESET_PIN_Pin);




  // pulse data
//  SET_PIND(AD9851_DATA_PIN_Pin);
//  HAL_Delay(200);
//  CLR_PIND(AD9851_DATA_PIN_Pin);
//
//  // pulse reset
//  SET_PINR(AD9851_RESET_PIN_Pin);
//  HAL_Delay(200);
//  CLR_PINR(AD9851_RESET_PIN_Pin);
//
//  // pulse clock
//  SET_PINW(AD9851_W_CLK_PIN_Pin);
//  HAL_Delay(200);
//  CLR_PINW(AD9851_W_CLK_PIN_Pin);
//
//  // pulse FQ
//  SET_PINF(AD9851_FQ_UD_PIN_Pin);
//  HAL_Delay(200);
//  CLR_PINF(AD9851_FQ_UD_PIN_Pin);


	char msg[20] = "hello world";


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//	  AD9851_SetFrequency(5000);
//	  sendFrequency(100000);
//	  HAL_Delay(100);

	  printf("hello world");


		HAL_UART_Transmit(&huart2, (uint8_t *)"Hello world", 13, HAL_MAX_DELAY);
		HAL_Delay(100);


  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_4, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, AD9851_FQ_UD_PIN_Pin|MUX_I_A_Pin|AD9851_DATA_PIN_Pin|AD9851_RESET_PIN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, AD9851_W_CLK_PIN_Pin|MUX_I_B_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_GREEN_Pin */
  GPIO_InitStruct.Pin = LED_GREEN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(LED_GREEN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PC4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : AD9851_FQ_UD_PIN_Pin AD9851_DATA_PIN_Pin AD9851_RESET_PIN_Pin */
  GPIO_InitStruct.Pin = AD9851_FQ_UD_PIN_Pin|AD9851_DATA_PIN_Pin|AD9851_RESET_PIN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : AD9851_W_CLK_PIN_Pin */
  GPIO_InitStruct.Pin = AD9851_W_CLK_PIN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(AD9851_W_CLK_PIN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MUX_I_B_Pin */
  GPIO_InitStruct.Pin = MUX_I_B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(MUX_I_B_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MUX_I_A_Pin */
  GPIO_InitStruct.Pin = MUX_I_A_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(MUX_I_A_GPIO_Port, &GPIO_InitStruct);

  /**/
  __HAL_SYSCFG_FASTMODEPLUS_ENABLE(SYSCFG_FASTMODEPLUS_PA10);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
