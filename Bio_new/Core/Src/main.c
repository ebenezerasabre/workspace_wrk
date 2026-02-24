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
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
//#include "mscounter.h"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_BUFF_LEN 20
#define R_VAL    1000.0f           // 1k Ohm
#define C_VAL    22e-9f            // 22nF
#define VIN      3.3f              // Vin peak
#define FREQ     1000.0f           // PWM frequency in Hz

#define pulseHigh(pin)  { HAL_GPIO_WritePin(pin##_GPIO_Port, pin##_Pin, GPIO_PIN_SET); \
                          HAL_GPIO_WritePin(pin##_GPIO_Port, pin##_Pin, GPIO_PIN_RESET); }

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc2;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM6_Init(void);
static void MX_ADC2_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
void MX_TIM6_extra();

uint32_t timer_tick_count = 0;

float get_phase_deg(uint16_t adc_phase);
float get_gain_db(uint16_t adc_gain);
float adc_to_voltage(uint16_t adc_value);

volatile uint8_t adc_sampling_enabled = 2;   // dont sample as default
void start_adc_sampling(void);

volatile bool timer200msFlag = false;
volatile int timer200msCnt = 0;


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
* State machine: modes of operation
* Mode is change using mobile phone
*/

typedef enum {
    STATE_IDLE = 48,        // idle mode
    STATE_LEAD = 49,       	// lead detections mode
	STATE_CALIBRATE = 50,  	// calibration with models mode
    STATE_TRANS = 51,		// Data collection and transmission mode
    STATE_END = 52,			// end program
} SystemState;
SystemState currentState = STATE_IDLE;


// lead detection structure
typedef struct __attribute__((packed)) {
	uint8_t header1;
	uint8_t header2;
	uint8_t packet_length;
	uint16_t electrodeStates;
} ProcessLeadOff_t;
ProcessLeadOff_t leads_protocol;

// data transmission structure
typedef struct __attribute__((packed)) {
	uint8_t header1;		// 1
	uint8_t header2;		// 1
	uint8_t packet_length;  // 1
	uint16_t imp_buff[20];  // 40 bytes impedance ( 20,20-gain,phase
	uint16_t ecg_buff[20];		// 40bytes ECG
	uint16_t leads_detection;			// 2bytes lead detection
	uint8_t extra_byte; // put the frequency in this byte
} Exit_data;
Exit_data exit_data;


typedef struct {
	GPIO_TypeDef* Port;
	uint16_t Pin;
}Electrode;

typedef struct {
    uint16_t imp_buff[11];  //  imp_buff[20] 20 for both gain and phase
} Imp_buff_t;
Imp_buff_t imp_buff_x;


/// this buffer is for calibration
float adc_buffx[6]; // contains calibrated values
bool state_has_changed = false; // if state changes set change and run set of functions
void process_new_state();
void set_default_params();
void check_leads();
void lead_detection(uint8_t channel);
GPIO_PinState pinstate;
void fill_imp_buffer(void);
void fill_ecg_buffer(void);
double calibrate_impedance(double Z_measured);

void const_mux();
void setup_struct();

int ndx = 0;
uint8_t whole_itr = 0;
char * trans_ptr;
char * leads_ptr;

uint8_t track_channel = 1; //
uint8_t RxData;
int uart_cnt = 0;
int fill_ecg = 0;

char uartBuf[100];
// create 3 buffers to store reference data
uint16_t ref1_buff[100];
uint16_t ref2_buff[100];
uint16_t ref3_buff[100];


// frequencies for sweeping

//Log Sweep Parameter
//Freq Sweeping Parameters (1 KHz to 9 KHz)
long unsigned int start_freq_1=1000;   //start frequency (Hz)
long unsigned int stop_freq_1=10000;  //stop frequency (Hz) (N.B.: Don't Sweep over 60 MHz and at 25 MHz)
long unsigned int freq_step_1=1000;   //frequency step size (Hz)


//Freq Sweeping Parameters (10 KHz to 100 KHz)
long unsigned int start_freq_2=10000;   //start frequency (Hz)
long unsigned int stop_freq_2= 100000;  //stop frequency (Hz) (N.B.: Don't Sweep over 60 MHz and at 25 MHz)
long unsigned int freq_step_2= 10000;   //frequency step size (Hz)


//Freq Sweeping Parameters (100 KHz to 1000 KHz)
long unsigned int start_freq_3=	100000;   //start frequency (Hz)
long unsigned int stop_freq_3=	1000000;  //stop frequency (Hz) (N.B.: Don't Sweep over 60 MHz and at 25 MHz)
long unsigned int freq_step_3=	100000;   //frequency step size (Hz)


//bioimpedance preset frequencies

int arr[] = {
    1000, 1072, 1149, 1232, 1321, 1417, 1519, 1629, 1747, 1873,
    2009, 2154, 2310, 2477, 2656, 2848, 3053, 3274, 3511, 3764,
    4037, 4328, 4641, 4977, 5336, 5722, 6135, 6579, 7054, 7564,
    8111, 8697, 9326, 10000, 10722, 11497, 12328, 13219, 14174, 15199,
    16297, 17475, 18738, 20092, 21544, 23101, 24770, 26560, 28480, 30538,
    32745, 35111, 37649, 40370, 43287, 46415, 49770, 53366, 57223, 61359,
    65793, 70548, 75646, 81113, 86974, 93260, 100000, 107226, 114975, 123284,
    132194, 141747, 151991, 162975, 174752, 187381, 200923, 215443, 231012, 247707,
    265608, 284803, 305385, 327454, 351119, 376493, 403701, 432876, 464158, 497702,
    533669, 572236, 613590, 657933, 705480, 756463, 811130, 869749, 932603, 1000000
};

long unsigned int freq; // frequency variable for sweep
uint8_t data_ready_flag = 0;


uint16_t adc_buff[ADC_BUFF_LEN];

void tfr_byte(uint8_t data);
void sendFrequency(double frequency);

// transfer a byte a bit at a time LSB first to DATA
void tfr_byte(uint8_t data)
{
  for (int i=0; i<8; i++, data>>=1) {
    HAL_GPIO_WritePin(DATA_GPIO_Port, DATA_Pin, data & 0x01);
    pulseHigh(W_CLK);
  }
}


// frequency of signwave (datasheet page 12) will be:
//   <sys clock> * <frequency tuning word> / 2^32
void sendFrequency(double frequency) {
  int32_t freq = frequency * 4294967296.0 / 180000000;
  for (int b=0; b<4; b++, freq>>=8) {
    tfr_byte(freq & 0xFF);
  }
  tfr_byte(0x81);  // = 0x81: PLL ON + LSB-first mode
  pulseHigh(FQ_UD);
}



void const_mux(){
	// T23, LC+_1 X1Y1 T29
	HAL_GPIO_WritePin(GPIOB, mux_i_a_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOB, mux_i_b_Pin, GPIO_PIN_RESET);

	// T26-HV+1,  T32-LV-1   A-HIGH, B-LOW,  X1Y1
	HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_RESET);


//	HAL_GPIO_WritePin(GPIOB, mux_i_a_Pin, GPIO_PIN_RESET);
//	HAL_GPIO_WritePin(GPIOB, mux_i_b_Pin, GPIO_PIN_SET);
//
//	// T26-HV+1,  T32-LV-1   A-HIGH, B-LOW,  X1Y1
//	HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_RESET);
//	HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_SET);


// T28, LC+_3,  T34 LC-3 X3Y3
//	HAL_GPIO_WritePin(GPIOB, mux_i_a_Pin, GPIO_PIN_SET);
//	HAL_GPIO_WritePin(GPIOB, mux_i_b_Pin, GPIO_PIN_SET);
//
//	// T25-HV+3,  T31-LV-3  X3Y3
//	HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_SET);
//	HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_SET);

}


/**
 * When operating in Data collection and transmission mode
 * These MUX should be activated
 */
void setup_data_mux(){

	switch(track_channel){
	case 1:
		// T23, LC+_1 X1Y1 T29
		HAL_GPIO_WritePin(GPIOB, mux_i_a_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, mux_i_b_Pin, GPIO_PIN_RESET);

		// T26-HV+1,  T32-LV-1   A-HIGH, B-LOW,  X1Y1
		HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_RESET);
		break;
	case 2:
		// T27, LC+_1 , T33, X1Y1
		HAL_GPIO_WritePin(GPIOB, mux_i_a_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOB, mux_i_b_Pin, GPIO_PIN_SET);

		// T26-HV+1,  T32-LV-1   A-HIGH, B-LOW,  X1Y1
		HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_SET);
		break;
	case 3:
		// T28, LC+_3,  T34 LC-3 X3Y3
		HAL_GPIO_WritePin(GPIOB, mux_i_a_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, mux_i_b_Pin, GPIO_PIN_SET);

		// T25-HV+3,  T31-LV-3  X3Y3
		HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_SET);
		break;

	case 4: // calibration
		break;

	default:
		// do nothing
		break;
	}
}



void setup_calibrate_mux(){

	uint8_t choose_model = 0;

		// select B model for mux 1, Y0, XO
		HAL_GPIO_WritePin(mux_i_a_GPIO_Port, mux_i_a_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(mux_i_b_GPIO_Port, mux_i_b_Pin, GPIO_PIN_RESET);

		// select A model for mux 2, V
		HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_RESET);

		// after each model is selected collect reference data

		if(choose_model == 1){
			// connect to model 1
			HAL_GPIO_WritePin(mux_m_a_GPIO_Port, mux_m_a_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(mux_m_b_GPIO_Port, mux_m_b_Pin, GPIO_PIN_SET);
		} else if(choose_model == 2){
			// connect to model 2
			HAL_GPIO_WritePin(mux_m_a_GPIO_Port, mux_m_a_Pin, GPIO_PIN_SET);
			HAL_GPIO_WritePin(mux_m_b_GPIO_Port, mux_m_b_Pin, GPIO_PIN_RESET);
		} else if(choose_model == 3){
			// connect to model 3
			HAL_GPIO_WritePin(mux_m_b_GPIO_Port, mux_m_a_Pin, GPIO_PIN_SET);
			HAL_GPIO_WritePin(mux_m_b_GPIO_Port, mux_m_b_Pin, GPIO_PIN_SET);
		} else {
		// do nothing
		}


}

void samp_ref_data(uint8_t * model){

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
  MX_DMA_Init();
  MX_USART3_UART_Init();
  MX_TIM6_Init();
  MX_ADC2_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  pulseHigh(DATA);
  pulseHigh(RESET);
  pulseHigh(W_CLK);
  pulseHigh(FQ_UD);

  // uart, timer
  HAL_TIM_Base_Start_IT(&htim6);
  HAL_UART_Receive_IT(&huart3, &RxData, 1);

//  HAL_ADC_Start_DMA(&hadc2, (uint32_t *)exit_data.ecg_buff, sizeof(exit_data.ecg_buff)); // fill ecg

//  sendFrequency(5000);
//  HAL_Delay(50);

//  currentState = STATE_IDLE;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

//	  process_new_state();

//	  fill_imp_buffer();
//	  check_leads();
//	  start_adc_sampling();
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_10B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc2.Init.Resolution = ADC_RESOLUTION_10B;
  hadc2.Init.ScanConvMode = DISABLE;
  hadc2.Init.ContinuousConvMode = ENABLE;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DMAContinuousRequests = ENABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 15999;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 199;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, mux_i_a_Pin|FQ_UD_Pin|W_CLK_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(mux_i_b_GPIO_Port, mux_i_b_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RESET_GPIO_Port, RESET_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, DATA_Pin|mux_v_a_Pin|mux_m_b_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, mux_v_b_Pin|mux_m_a_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : LOC_plus_Pin LO_plus_1_Pin */
  GPIO_InitStruct.Pin = LOC_plus_Pin|LO_plus_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : LOC_minus_Pin LO_minus_1_Pin */
  GPIO_InitStruct.Pin = LOC_minus_Pin|LO_minus_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : mux_i_a_Pin mux_i_b_Pin FQ_UD_Pin W_CLK_Pin */
  GPIO_InitStruct.Pin = mux_i_a_Pin|mux_i_b_Pin|FQ_UD_Pin|W_CLK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : RESET_Pin */
  GPIO_InitStruct.Pin = RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RESET_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : DATA_Pin mux_v_a_Pin mux_m_b_Pin */
  GPIO_InitStruct.Pin = DATA_Pin|mux_v_a_Pin|mux_m_b_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : mux_v_b_Pin mux_m_a_Pin */
  GPIO_InitStruct.Pin = mux_v_b_Pin|mux_m_a_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */



void fill_imp_buffer(void)
{
    ADC_ChannelConfTypeDef sConfig;
    uint32_t index = 1; // fill imp_buff_x from index1, index 0 is for frequency

    while (index < 10)
    {
        // ---- Read PA4 (ADC Channel 4): GAIN ----
        sConfig.Channel = ADC_CHANNEL_4;
        sConfig.Rank = 1;
        sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
        HAL_ADC_ConfigChannel(&hadc1, &sConfig);

        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK)
        {
            exit_data.imp_buff[index] = HAL_ADC_GetValue(&hadc1);
            imp_buff_x.imp_buff[index] = exit_data.imp_buff[index];
        }
        HAL_ADC_Stop(&hadc1);
        index++;
        HAL_Delay(5);  // Wait 100ms between readings

        /*
//         ---- Read PA5 (ADC Channel 5): PHASE ----
        sConfig.Channel = ADC_CHANNEL_5;
        HAL_ADC_ConfigChannel(&hadc1, &sConfig);

        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK)
        {
            exit_data.imp_buff[index] = HAL_ADC_GetValue(&hadc1);
            imp_buff_x.imp_buff[index] = exit_data.imp_buff[index];
        }
        HAL_ADC_Stop(&hadc1);
        index++;
        HAL_Delay(5);  // Wait another 100ms  */
    }

    if(index >= 20)
       	adc_sampling_enabled = 1;  // buffer is full_flag

//	memcpy(imp_buff_x.imp_buff, exit_data.imp_buff, sizeof(exit_data.imp_buff));
}



void fill_ecg_buffer(void){

    uint32_t index = 0;
    HAL_ADC_Start(&hadc2);  // Start continuous ADC

    while (index < 20)
    {
        // Wait for the entire sequence to complete
        if (HAL_ADC_PollForConversion(&hadc2, 100) == HAL_OK)
        {
            // Read first channel (Channel 4)
            exit_data.ecg_buff[index++] = HAL_ADC_GetValue(&hadc2);

            /*
             * This was for adc testing

    		adcVal = exit_data.ecg_buff[index - 1];
    		vout = (adcVal / 1024.0f) * 3.3f;

    		// Compute gain
    		gain = vout / VIN;

    		// Compute phase (theoretical)
    		omega = 2 * M_PI * FREQ;
    		phase_rad = -atanf(omega * R_VAL * C_VAL);
    		phase_deg = phase_rad * 180.0f / M_PI;

    		// Print result
    		snprintf(uartBuf, sizeof(uartBuf), "Vout: %.2f V | Gain: %.3f | Phase: %.2f deg\r\n", vout, gain, phase_deg);
    		HAL_UART_Transmit(&huart3, (uint8_t *)uartBuf, strlen(uartBuf), HAL_MAX_DELAY);

    		*/
        }
    }
    if(index >= 20)
    	adc_sampling_enabled = 1;  // continuous dataexit_data.ecg_buff

    HAL_ADC_Stop(&hadc2);  // Stop ADC when buffer is full
}



void setup_struct(){
    // data collection structure
    exit_data.header1 = 0xF1;
    exit_data.header2 = 0xF1;
    exit_data.packet_length = 0x3A;

    // leads detection structure
    leads_protocol.header1 = 0xF1;
    leads_protocol.header2 = 0xF1;
    leads_protocol.packet_length = 0x05;
    leads_protocol.electrodeStates = 0x0FFE; // default
}


double calibrate_impedance(double Z_measured) {
    double Z_actual;
    Z_actual = 0.9959 * Z_measured + 0.507;
    return Z_actual;
}






// UART RX Complete Callback
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
    	uart_cnt++;
    	state_has_changed = true;
        HAL_UART_Receive_IT(&huart3, &RxData, 1);
    	currentState = RxData;
    }
}


void set_default_params(){
//	state_has_changed = false;
//	adc_sampling_enabled = 2;
	currentState = STATE_IDLE;
}


void process_new_state() {
	if(state_has_changed){
		state_has_changed = false;
//		set_default_params();
		if(RxData == 48){
			currentState = STATE_IDLE; // idle mode


		} else if(RxData == 49){
			currentState = STATE_LEAD; //lead connection mode


		} else if(RxData == 50){
			currentState = STATE_CALIBRATE; // calibration mode


		} else if(RxData == 51){
			currentState = STATE_TRANS; // data transmission mode

		} else if(RxData == 52){
			currentState = STATE_END; // end mode
		} else {
			// do nothing
		}
	}
}

/*
 * Leads detection
 */

// 12 electrodes represented below
Electrode electrodes[12] = {
	{LOC_plus_GPIO_Port,    LOC_plus_Pin},
	{LOC_minus_GPIO_Port,   LOC_minus_Pin},
	{LO_minus_1_GPIO_Port,  LO_minus_1_Pin},
	{LO_plus_1_GPIO_Port,   LO_plus_1_Pin},
	{LOC_plus_GPIO_Port,    LOC_plus_Pin},
	{LOC_minus_GPIO_Port,   LOC_minus_Pin},
	{LO_minus_1_GPIO_Port,  LO_minus_1_Pin},
	{LO_plus_1_GPIO_Port,   LO_plus_1_Pin},
	{LOC_plus_GPIO_Port,    LOC_plus_Pin},
	{LOC_minus_GPIO_Port,   LOC_minus_Pin},
	{LO_minus_1_GPIO_Port,  LO_minus_1_Pin},
	{LO_plus_1_GPIO_Port,   LO_plus_1_Pin}
};


void check_leads(){
	if(currentState == STATE_LEAD){ // check lead offs
//		setup_mux(1);
		setup_calibrate_mux();
		lead_detection(1);
		HAL_Delay(1);

//		setup_mux(2);
		setup_calibrate_mux();
		lead_detection(2);
		HAL_Delay(1);

//		setup_mux(3);
		setup_calibrate_mux();
		lead_detection(3);
		HAL_Delay(1);

		HAL_UART_Transmit(&huart3, (uint8_t *)&leads_protocol, sizeof(ProcessLeadOff_t), HAL_MAX_DELAY);
		set_default_params();
	}
}


void lead_detection(uint8_t channel){
		uint8_t i, totalLength;
		if (channel >= 1 && channel <= 3) {
		    i = (channel - 1) * 4;
		    totalLength = i + 4;

		    for (; i < totalLength; i++) {
		        pinstate = HAL_GPIO_ReadPin(electrodes[i].Port, electrodes[i].Pin);
		        leads_protocol.electrodeStates = (pinstate == GPIO_PIN_SET) ?
		            (leads_protocol.electrodeStates | (1 << i)) :
		            (leads_protocol.electrodeStates & ~(1 << i));
		    }
		}
}



// Timer interrupt callback
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
         timer200msFlag = true;
         timer200msCnt += 1;
    }
}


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
