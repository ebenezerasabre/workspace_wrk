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
							HAL_Delay(100);  											\
                          HAL_GPIO_WritePin(pin##_GPIO_Port, pin##_Pin, GPIO_PIN_RESET); }

#define SET_PINW(PIN)   HAL_GPIO_WritePin(W_CLK_GPIO_Port , PIN, GPIO_PIN_SET)
#define CLR_PINW(PIN)   HAL_GPIO_WritePin(W_CLK_GPIO_Port, PIN, GPIO_PIN_RESET)

#define SET_PINF(PIN)   HAL_GPIO_WritePin(FQ_UD_GPIO_Port, PIN, GPIO_PIN_SET)
#define CLR_PINF(PIN)   HAL_GPIO_WritePin(FQ_UD_GPIO_Port, PIN, GPIO_PIN_RESET)

#define SET_PIND(PIN)   HAL_GPIO_WritePin(DATA_GPIO_Port, PIN, GPIO_PIN_SET)
#define CLR_PIND(PIN)   HAL_GPIO_WritePin(DATA_GPIO_Port, PIN, GPIO_PIN_RESET)

#define SET_PINR(PIN)   HAL_GPIO_WritePin(RESET_GPIO_Port, PIN, GPIO_PIN_SET)
#define CLR_PINR(PIN)   HAL_GPIO_WritePin(RESET_GPIO_Port, PIN, GPIO_PIN_RESET)

#define AD9851_SYSTEM_CLOCK 180000000.0


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc2;

SPI_HandleTypeDef hspi2;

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
static void MX_SPI2_Init(void);
/* USER CODE BEGIN PFP */
void MX_TIM6_extra();

uint32_t timer_tick_count = 0;


void dds_init();
void dds_calibration_with_models();
float get_phase_deg(uint16_t adc_phase);
float get_gain_db(uint16_t adc_gain);
float adc_to_voltage(uint16_t adc_value);
void setup_mux_for_ecg();

volatile uint8_t adc_sampling_enabled = 2;   // dont sample as default
void start_adc_sampling(void);
volatile bool timer200msFlag = false;
volatile int timer200msCnt = 0;
volatile int timerIndex = 0;  // index for sending 100 dds freqs
int trans_rnd_5min_cntr = 1;  // A total of 5min transmissions of, 5minutes
int8_t impedance_channel = 1;   // which channel to record impedance signals

void timer_200ms();

// NEW CODE



/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
* State machine: modes of operation
* Mode is changed using mobile phone
*/

typedef enum {
    STATE_IDLE = 48,        // idle mode
    STATE_LEAD = 49,       	// lead detections mode
	STATE_CALIBRATE = 50,  	// calibration with models mode
    STATE_TRANS = 51,		// Data collection and transmission mode
    STATE_END = 52,			// end program mode
	STATE_CMPLT = 53,		// send this state after a state has completed
} SystemState;
SystemState currentState = STATE_IDLE;


void show_state(uint8_t index){
	char prog_states[] = {'A','B','C','D','E','F' };
	HAL_UART_Transmit(&huart3, (uint8_t *)&prog_states[index], sizeof(char), HAL_MAX_DELAY);
	HAL_Delay(5);
}

/**
 * Generic msg feedback to phone
 * EG set IDLE state, send back complete
 * Set LEAD state, send back lead complete
 *  Set LEAD state, send back lead complete
 *  Set LEAD state, send back lead complete
 */

// lead detection structure
//typedef struct __attribute__((packed)) {
//	uint8_t header1;
//	uint8_t header2;
//	uint8_t packet_length;
//	uint16_t electrodeStates;
//} ProcessLeadOff_t;
//ProcessLeadOff_t leads_protocol;
//ProcessLeadOff_t feedback_protocol;

// use this standard protocol
// data transmission structure
typedef struct __attribute__((packed)) {
    uint8_t  header1;          // 1
    uint8_t  header2;          // 1
    uint8_t  packet_length;    // 1
    uint16_t imp_buff[6];     // 12 bytes
    uint16_t ecg_buff[20];     // 40 bytes
    uint16_t leads;            //2bytes first 12 for leads, next 6 bits for device ID
    uint8_t  extra;             // 1 byte
} Exit_data_t;
Exit_data_t exit_data = {0};
volatile int DATALENTH = 58;


uint16_t ecg_buff[20];

// structure for each electrode
typedef struct {
	GPIO_TypeDef* Port;
	uint16_t Pin;
} Electrode;

// buffer for testing purposes
typedef struct {
    uint16_t imp_buff[11];
} Imp_buff_t;
Imp_buff_t imp_buff_x;



/// this buffer is for calibration
bool state_has_changed = false; // if state changes set change and run set of functions
void change_prog_state();
void exec_prog_state();
void set_default_params();
void check_leads();
void set_leads_pin_states(uint8_t channel);
GPIO_PinState pinstate;
void fill_imp_buffer(void);
void fill_ecg_buffer(void);
double calibrate_impedance(double Z_measured);
void select_channel_1();
void select_channel_2();
void select_channel_3();
void select_cole_models();
void send_feedback_protocol();



int ndx = 0;
uint8_t whole_itr = 0;
char * trans_ptr;
char * leads_ptr;

uint8_t track_channel = 1; //
uint8_t RxData;


char uartBuf[100];

// buffer to store reference impedance values from 3 different circuit models
uint16_t ref_buff[200];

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

#define AD9850_CLOCK                     180000 000

#define AD9851_CLOCK 	180000000UL  // if PLL ON

//Set of 100 frequencies that will be written to DDS IC
// to generator a specific frequency
int freq_array[] = {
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

long unsigned int freq; 		// frequency variable for sweep
uint8_t data_ready_flag = 0; // Impedance/ECG data aquisition flag


uint16_t adc_buff[ADC_BUFF_LEN];

void tfr_byte(uint8_t data);
void sendFrequency(double frequency);

// function to write bits
// transfer a byte a bit at a time LSB first to DATA
void tfr_byte(uint8_t data)
{
  for (int i=0; i<8; i++, data>>=1) {
    HAL_GPIO_WritePin(DATA_GPIO_Port, DATA_Pin, data & 0x01);
    // pulse clock
    SET_PINW(W_CLK_Pin);
//    HAL_Delay(200);  // affecting program speed
    CLR_PINW(W_CLK_Pin);
  }
}

// function to write frequency to DDS IC
// frequency of signwave (datasheet page 12) will be:
//   <sys clock> * <frequency tuning word> / 2^32
void sendFrequency(double frequency) {
  int32_t freq = frequency * 4294967295 / AD9851_CLOCK;
  for (int b=0; b<4; b++, freq>>=8) {
    tfr_byte(freq & 0xFF);
  }
  tfr_byte(0x81);  // = 0x81: PLL ON + LSB-first mode
  // pulse FQ
  SET_PINF(FQ_UD_Pin);
//  HAL_Delay(200);  // it's affecting program speed
  CLR_PINF(FQ_UD_Pin);
}





void hc_lc_a1_b1_model(){
	//u14 HC to A_model, LC to B_model
	HAL_GPIO_WritePin(mux_i_a_GPIO_Port, mux_i_a_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(mux_i_b_GPIO_Port, mux_i_b_Pin, GPIO_PIN_RESET);

	// u16  A_model to A_model1, BB_model to B_model1
	HAL_GPIO_WritePin(mux_m_a_GPIO_Port, mux_m_a_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(mux_m_b_GPIO_Port, mux_m_b_Pin, GPIO_PIN_RESET);

	// u15
//	 short circuit hv-hv1, lv-lv1
	HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_RESET);

}


/**
 * When operating in Data collection and transmission mode
 * These MUX should be activated
 * Three muxes in total, each mux has to be activated using a switch stmnt
 */
void setup_mux_for_sub_data_collection(int8_t channel){
	switch(channel){
	case 1: select_channel_1(); break;
	case 2: select_channel_2();break;
	case 3: select_channel_3();break;
	default: break;
	}
}

/**
 * This Function will collect reference impedance values from 3 cole models
 * And use those values to calibrate DDS output
 * Setup MUX u14 u15, u16 to connect to models
 * Switch between models 1, 2,3 using u16
 * Collect Data from model, collect data, store in ref_buff
 * Switch to next model, repeat
 */
void setup_mux_for_ref_data_collection(){

	select_cole_models();


	// switch to model 1
	HAL_GPIO_WritePin(mux_m_a_GPIO_Port, mux_m_a_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(mux_m_b_GPIO_Port, mux_m_b_Pin, GPIO_PIN_RESET);
	// collect reference impedance data

	// store data in ref_buff


	// switch to model 2
	HAL_GPIO_WritePin(mux_m_a_GPIO_Port, mux_m_a_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(mux_m_b_GPIO_Port, mux_m_b_Pin, GPIO_PIN_SET);
	// collect reference impedance data

	// store data in ref_buff


	// switch to model 3
	HAL_GPIO_WritePin(mux_m_a_GPIO_Port, mux_m_a_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(mux_m_b_GPIO_Port, mux_m_b_Pin, GPIO_PIN_SET);
	// collect data

	// store data in ref_buff
}


uint8_t jedec_id[3];


void FLASH_CS_LOW(void)
{
    HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_RESET);
}

void FLASH_CS_HIGH(void)
{
    HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_SET);
}



void spi_test(){
	// W25Q_ReadJEDECID
    uint8_t cmd = 0x9F;

    FLASH_CS_LOW();
    HAL_SPI_Transmit(&hspi2, &cmd, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi2, jedec_id, 3, HAL_MAX_DELAY);
    FLASH_CS_HIGH();

    // jedec_id[0] should be 0xEF
    // jedec_id[1] should be 0x40
    // jedec_id[2] should be 0x18

}



/**
 *
 * @brief  Initializes GPIOs and puts AD9851 into Serial Mode.
 * These 3 functions is one way of initializing the DDS chip
 * void AD9851_Init(void)
 * void AD9851_Reset_Serial_Mode(void)
 * void AD9851_SetFrequency(double frequency)
 */
void AD9851_Init(void) {
    // NOTE: Ensure you have enabled the GPIO Clock in main.c (e.g., __HAL_RCC_GPIOA_CLK_ENABLE())
    // and configured these pins as GPIO_MODE_OUTPUT_PP in your HAL_GPIO_Init structure.

    // 1. Initial State
    CLR_PINW(W_CLK_Pin);
    CLR_PINF(FQ_UD_Pin);
    CLR_PIND(DATA_Pin);
    CLR_PINR(RESET_Pin);

    HAL_Delay(10); // Wait for power stabilization

    // 2. Perform the Magic Sequence to enable Serial Mode
//    AD9851_Reset_Serial_Mode();
}

/**
 * @brief  The specific sequence required to switch AD9851 from default Parallel to Serial mode.
 * Ref: Datasheet Figure 10 / Serial Load Sequence.
 */
void AD9851_Reset_Serial_Mode() {
    // 1. Pulse RESET
    SET_PINR(RESET_Pin);
    HAL_Delay(1);
    CLR_PINR(RESET_Pin);
    HAL_Delay(1);

    // 2. Pulse W_CLK (Clock)
    // This loads the parallel data (which is hardwired to 0) into the chip.
    // This specific clock pulse tells the chip "Parallel load enabled"
    // BUT since we hardwired D0-D2 to ground, it sets the mode to Serial.
    SET_PINW(W_CLK_Pin);
    HAL_Delay(1);
    CLR_PINW(W_CLK_Pin);
    HAL_Delay(1);

    // 3. Pulse FQ_UD (Frequency Update)
    // This latches the mode setting.
    SET_PINF(FQ_UD_Pin);
    HAL_Delay(1);
    CLR_PINF(FQ_UD_Pin);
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
            SET_PIND(DATA_Pin);
        } else {
            CLR_PIND(DATA_Pin);
        }

        // Pulse Clock
        SET_PINW(W_CLK_Pin);
        // Small delay if GPIO is extremely fast (STM32F4 @ 168MHz might need a few NOPs)
        // For standard GPIO speeds, just toggling is usually fine.
        CLR_PINW(W_CLK_Pin);

        // Shift next bit
        tuning_word >>= 1;
    }

    // --- Send 8-bit Control Byte ---
    for (int i = 0; i < 8; i++) {
        if (control_byte & 0x01) {
            SET_PIND(DATA_Pin);
        } else {
            CLR_PIND(DATA_Pin);
        }

        SET_PINW(W_CLK_Pin);
        CLR_PINW(W_CLK_Pin);

        control_byte >>= 1;
    }

    // 4. Latch the data into the output with FQ_UD
    SET_PINF(FQ_UD_Pin);
    // Keep high for a moment (datasheet says min 7ns, one instruction is plenty)
    CLR_PINF(FQ_UD_Pin);
}

int pinState = 0;


void init_protocol(){
	  // protocol default
	  exit_data.header1 = 0xF1;
	  exit_data.header2 = 0xF1;
	  exit_data.packet_length = 0x3A;
	  for(int i=0; i<6; i++){
		  exit_data.imp_buff[i] =25+i;
	  }
	  for(int i=0; i<20; i++){
	  	  exit_data.ecg_buff[i] =45+i;
	    }
	  exit_data.leads = 0xFFFF;
	  exit_data.extra = 0xF2;

	// setting  initial program state to IDLE
	  currentState = STATE_IDLE;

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
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_Base_Start_IT(&htim6);   				// set timer
//  HAL_UART_Receive_IT(&huart3, &RxData, 1);		// set UART trigger
//  dds_init();

  // using DMA to fill ECG behind the scene
//  HAL_ADC_Start_DMA(&hadc2, (uint32_t *)exit_data.ecg_buff, sizeof(exit_data.ecg_buff));


  GPIO_PinState lo_hv_state;


	init_protocol();

//	hc_lc_a1_b1_model(); // bony testing


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//	  setup_mux_for_ecg();


//	  HAL_UART_Transmit(&huart3, (uint8_t *)&exit_data, sizeof(Exit_data_t), HAL_MAX_DELAY);
//	  HAL_Delay(100);

	  change_prog_state();	// function to monitor program state using UART trigger
	  exec_prog_state();	// act on program state
	  timer_200ms();
//	  fill_ecg_buffer();

//	  HAL_Delay(500);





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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 64;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV4;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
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
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = 2;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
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
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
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
  sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */
	__HAL_RCC_TIM6_CLK_ENABLE();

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
  HAL_GPIO_WritePin(STAT2_GPIO_Port, STAT2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, Vref_GPD_Pin|mux_v_b_Pin|SHDN_6Vboost_Pin|mux_m_a_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, mux_i_a_Pin|SPI2_CS_Pin|FQ_UD_Pin|W_CLK_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(mux_i_b_GPIO_Port, mux_i_b_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, RESET_Pin|DATA_Pin|mux_v_a_Pin|mux_m_b_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : LO_HC_Pin LO_HV_Pin lead_off_m_Pin */
  GPIO_InitStruct.Pin = LO_HC_Pin|LO_HV_Pin|lead_off_m_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : STAT2_Pin */
  GPIO_InitStruct.Pin = STAT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STAT2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LO_LC_Pin LO_LV_Pin */
  GPIO_InitStruct.Pin = LO_LC_Pin|LO_LV_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : Vref_GPD_Pin mux_v_b_Pin SHDN_6Vboost_Pin mux_m_a_Pin */
  GPIO_InitStruct.Pin = Vref_GPD_Pin|mux_v_b_Pin|SHDN_6Vboost_Pin|mux_m_a_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : mux_i_a_Pin mux_i_b_Pin SPI2_CS_Pin */
  GPIO_InitStruct.Pin = mux_i_a_Pin|mux_i_b_Pin|SPI2_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : RESET_Pin DATA_Pin */
  GPIO_InitStruct.Pin = RESET_Pin|DATA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : mux_v_a_Pin mux_m_b_Pin */
  GPIO_InitStruct.Pin = mux_v_a_Pin|mux_m_b_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : lead_off_p_Pin */
  GPIO_InitStruct.Pin = lead_off_p_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(lead_off_p_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : FQ_UD_Pin W_CLK_Pin */
  GPIO_InitStruct.Pin = FQ_UD_Pin|W_CLK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


void fill_ecg_buffer(void)
{
	setup_mux_for_ecg(); // setup mux to connect to HV and LV -> T16 and T19
    uint32_t index = 0;
    HAL_ADC_Start(&hadc2);
    while (index < 20)
    {
        if (HAL_ADC_PollForConversion(&hadc2, 100) == HAL_OK)
        {
            exit_data.ecg_buff[index++] = HAL_ADC_GetValue(&hadc2);
        }
    }
    HAL_ADC_Stop(&hadc2);
}


void fill_imp_buffer(void)
{
	setup_mux_for_sub_data_collection(impedance_channel);
    uint32_t adc_val[2];
    uint32_t index = 0;
    while (index < 6)
    {
        HAL_ADC_Start(&hadc1);

        for (int i = 0; i < 2; i++)
        {
            if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK)
            {
                adc_val[i] = HAL_ADC_GetValue(&hadc1);
            }
        }
        HAL_ADC_Stop(&hadc1);
        exit_data.imp_buff[index++] = adc_val[0];
        exit_data.imp_buff[index++] = adc_val[1];
    }
}



//void fill_imp_buffer(void)
//{
//    ADC_ChannelConfTypeDef sConfig;
//    uint32_t index_gain = 0; // fill imp_buff_x from index1, index 0 is for frequency
//    uint32_t index_phase = 1; // fill imp_buff_x from index1, index 0 is for frequency
//
//
////    while(index_gain < 20){
////
////    	HAL_ADC_Start(&hadc1);
////
////    	HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
////    	exit_data.imp_buff[index_gain] = HAL_ADC_GetValue(&hadc1);
////
////    	HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
////    	exit_data.imp_buff[index_phase] = HAL_ADC_GetValue(&hadc1);
////
////    	HAL_ADC_Stop(&hadc1);
////
////
////    	index_gain += 2;
////    	index_phase += 2;
////
////	   HAL_Delay(10);  // Wait 100ms between readings
////    }
//
//
//    while (index_gain < 5)
//    {
//        // ---- Read PA4 (ADC Channel 4): GAIN ----
//        sConfig.Channel = ADC_CHANNEL_4;
//        sConfig.Rank = 1;
//        sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
//        HAL_ADC_ConfigChannel(&hadc1, &sConfig);
//
//        HAL_ADC_Start(&hadc1);
//        if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK)
//        {
//            exit_data.imp_buff[index_gain] = HAL_ADC_GetValue(&hadc1);
//        }
//        HAL_ADC_Stop(&hadc1);
//        index_gain += 2;
//        HAL_Delay(10);  // Wait 100ms between readings
//
//
////         ---- Read PA5 (ADC Channel 5): PHASE ----
//        sConfig.Channel = ADC_CHANNEL_5;
//        sConfig.Rank = 2;
//	    sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
//        HAL_ADC_ConfigChannel(&hadc1, &sConfig);
//
//        HAL_ADC_Start(&hadc1);
//        if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK)
//        {
//            exit_data.imp_buff[index_phase] = HAL_ADC_GetValue(&hadc1);
//        }
//        HAL_ADC_Stop(&hadc1);
//        index_phase += 2;
//        HAL_Delay(10);  // Wait another 100ms
//    }
//
//    if(index_gain >= 20) index_gain = 0;
//
//    // send data
//	send_feedback_protocol();
//}



void fill_imp_buffer_ref(uint16_t * ref_buff)
{
    ADC_ChannelConfTypeDef sConfig;
    uint32_t index_gain = 0; // fill imp_buff_x from index1, index 0 is for frequency
    uint32_t index_phase = 1; // fill imp_buff_x from index1, index 0 is for frequency



    while (index_gain < 100)
    {
        // ---- Read PA4 (ADC Channel 4): GAIN ----
        sConfig.Channel = ADC_CHANNEL_4;
        sConfig.Rank = 1;
        sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
        HAL_ADC_ConfigChannel(&hadc1, &sConfig);

        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK)
        {
            ref_buff[index_gain] = HAL_ADC_GetValue(&hadc1);



        }
        HAL_ADC_Stop(&hadc1);
        index_gain += 2;
        HAL_Delay(10);  // Wait 100ms between readings


//         ---- Read PA5 (ADC Channel 5): PHASE ----
        sConfig.Channel = ADC_CHANNEL_5;
        sConfig.Rank = 2;
	    sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
        HAL_ADC_ConfigChannel(&hadc1, &sConfig);

        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK)
        {
        	ref_buff[index_phase] = HAL_ADC_GetValue(&hadc1);

        }
        HAL_ADC_Stop(&hadc1);
        index_phase += 2;
        HAL_Delay(10);  // Wait another 100ms
    }


//    send_feedback_protocol(1);


}







//void fill_ecg_buffer(void){
//
//    uint32_t index = 0;
//    HAL_ADC_Start(&hadc2);  // Start continuous ADC
//
//    while (index < 20)
//    {
//        // Wait for the entire sequence to complete
//        if (HAL_ADC_PollForConversion(&hadc2, 100) == HAL_OK)
//        {
//            // Read first channel (Channel 4)
//            exit_data.ecg_buff[index++] = HAL_ADC_GetValue(&hadc2);
//            HAL_Delay(5);
//
//            /*
//             * This was for adc testing
//
//    		adcVal = exit_data.ecg_buff[index - 1];
//    		vout = (adcVal / 1024.0f) * 3.3f;
//
//    		// Compute gain
//    		gain = vout / VIN;
//
//    		// Compute phase (theoretical)
//    		omega = 2 * M_PI * FREQ;
//    		phase_rad = -atanf(omega * R_VAL * C_VAL);
//    		phase_deg = phase_rad * 180.0f / M_PI;
//
//    		// Print result
//    		snprintf(uartBuf, sizeof(uartBuf), "Vout: %.2f V | Gain: %.3f | Phase: %.2f deg\r\n", vout, gain, phase_deg);
//    		HAL_UART_Transmit(&huart3, (uint8_t *)uartBuf, strlen(uartBuf), HAL_MAX_DELAY);
//
//    		*/
//        }
//    }
//    if(index >= 20){
//    	index = 0;
//    	adc_sampling_enabled = 1;  // continuous dataexit_data.ecg_buff
//
//    }
//
//    HAL_ADC_Stop(&hadc2);  // Stop ADC when buffer is full
//}


double calibrate_impedance(double Z_measured) {
    double Z_actual;
    Z_actual = 0.9959 * Z_measured + 0.507;
    return Z_actual;
}

int state_count  = 0;
int prog_state = 0;
// UART RX Complete Callback
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
    	state_count += 1;
    	state_has_changed = true;
        HAL_UART_Receive_IT(&huart3, &RxData, 1);
    }
}


void set_default_params(){
//	state_has_changed = false;
//	adc_sampling_enabled = 2;
	currentState = STATE_IDLE;
}


void change_prog_state() {
	if(state_has_changed){
//		state_has_changed = false;
		prog_state += 1;

//		set_default_params();
		if(RxData == 48){
			currentState = STATE_IDLE; // idle mode
			show_state(0);

		} else if(RxData == 49){
			currentState = STATE_LEAD; //lead connection mode
			show_state(1);

		} else if(RxData == 50){
			currentState = STATE_CALIBRATE; // calibration mode
			show_state(2);

		} else if(RxData == 51){
			currentState = STATE_TRANS; // data transmission mode
			show_state(3);

		} else if(RxData == 52){
			currentState = STATE_END; // end mode
			show_state(4);

		} else if (RxData == 53) {
			currentState = STATE_CMPLT; // end mode
			show_state(5);
		} else {
			// do nothing
			currentState = STATE_IDLE;
		}
	}
}

//	  check_leads();		// function to check the state of 12 electrodes
//	  fill_imp_buffer();	// function to fill impedance buffer
//	  start_adc_sampling();	// function to sample adc

char msg[]="hello world";
void exec_prog_state(){
	switch(currentState){
	case STATE_IDLE:  // 0
		// set everything to defualt mode
		send_feedback_protocol();
		currentState = STATE_CMPLT;
		break;

	case STATE_LEAD: // 1
		// Check lead off detections
		check_leads();
		currentState = STATE_CMPLT;
		break;

	case STATE_CALIBRATE: // 2
		// calibrate DDS with values from models
//		fill_imp_buffer_ref(ref_buff);
		currentState = STATE_CMPLT;
		break;

	case STATE_TRANS: // 3
		send_feedback_protocol();
//		 HAL_Delay(200);
		break;

	case STATE_END:  // 4
		// set everything to defualt mode
		send_feedback_protocol();
		currentState = STATE_CMPLT;
		break;

	default: // do nothing
			break;

	}
}


void send_feedback_protocol(){
	HAL_UART_Transmit(&huart3, (uint8_t *)&exit_data, sizeof(Exit_data_t), HAL_MAX_DELAY);
//	HAL_Delay(100);
}


//void setup_mux_for_sub_data_collection(int8_t channel);
int times = 0;
int timesx = 0;

void timer_200ms(){
	timesx += 1;
	if(currentState == STATE_TRANS){
		if(timer200msFlag){
			 	timer200msFlag = false;
			    times += 1;

				sendFrequency(freq_array[timerIndex]);
				exit_data.extra = freq_array[timerIndex];
			    timerIndex++;
//
			    fill_imp_buffer();
				fill_ecg_buffer();
		}

		if(timerIndex > 99) {
			timerIndex = 0; // reset index
			impedance_channel +=1;  // move to next_channel
		}

		if(impedance_channel > 3){
			impedance_channel = 1;
			trans_rnd_5min_cntr += 1;
		}

		if(trans_rnd_5min_cntr > 5){
			currentState = STATE_END;
			trans_rnd_5min_cntr = 1;
		}
	}
    send_feedback_protocol();
}



/*
 * Leads detection
 */

// 12 electrodes represented below
Electrode electrodes[12] = {
	{LO_HC_GPIO_Port, LO_HC_Pin},
	{LO_LC_GPIO_Port, LO_LC_Pin},
	{LO_LV_GPIO_Port, LO_LV_Pin},
	{LO_HV_GPIO_Port, LO_HV_Pin},

	{LO_HC_GPIO_Port,  LO_HC_Pin},
	{LO_LC_GPIO_Port, LO_LC_Pin},
	{LO_LV_GPIO_Port, LO_LV_Pin},
	{LO_HV_GPIO_Port, LO_HV_Pin},

	{LO_HC_GPIO_Port,  LO_HC_Pin},
	{LO_LC_GPIO_Port, LO_LC_Pin},
	{LO_LV_GPIO_Port, LO_LV_Pin},
	{LO_HV_GPIO_Port, LO_HV_Pin},
};





/**
 * Function to check pins state of 12 pin by changing channels
 * Set up mux 14 and 15 to switch channels from 1 to 3
 * Measure that each pin is connected ( 3 * 4 )
 * LV_1 LV_2 LV_3  - HV_1, HV_2, HV_3,
 * LC_1, LC2, LC3  - HC_1, HC_2, HC_3
 * MUX Channels 1,2,3 of u14 and U15 are required for leads detection
 */
void check_leads(){
	// switch to channel 1

	select_channel_1();
	set_leads_pin_states(1);  // check lead state at channel 1

	select_channel_2();
	set_leads_pin_states(2); // check lead state at channel 2

	select_channel_3();
	set_leads_pin_states(3); // check lead state at channel 3

	send_feedback_protocol();

}



void select_channel_1(){
	HAL_GPIO_WritePin(mux_i_a_GPIO_Port, mux_i_a_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(mux_i_b_GPIO_Port, mux_i_b_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_RESET);
}

void select_channel_2(){
		HAL_GPIO_WritePin(mux_i_a_GPIO_Port, mux_i_a_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(mux_i_b_GPIO_Port, mux_i_b_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_SET);
}

void select_channel_3(){
		HAL_GPIO_WritePin(mux_i_a_GPIO_Port, mux_i_a_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(mux_i_b_GPIO_Port, mux_i_b_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_SET);
}

void select_cole_models(){
		// connect Short circuit  A_model-HC,   B_model-LC (u14),
		//					      A_model-HV,   B_model-LV (u15)
		HAL_GPIO_WritePin(mux_i_a_GPIO_Port, mux_i_a_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(mux_i_b_GPIO_Port, mux_i_b_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_RESET);
}



void set_leads_pin_states(uint8_t channel){
		uint8_t i, totalLength;
		if (channel >= 1 && channel <= 3) {
		    i = (channel - 1) * 4;
		    totalLength = i + 4;

		    for (; i < totalLength; i++) {
		        pinstate = HAL_GPIO_ReadPin(electrodes[i].Port, electrodes[i].Pin);
		        if (pinstate) { exit_data.leads |= (1 << i); }
		        else { exit_data.leads &= ~(1 << i); }
		    }
		}
}


void dds_calibration_with_models(){
	//	MUX Channels 0 of u14 and U15 is required for leads detection
	// MUX u16 chooses which models 1,2,3


}






void setup_mux_for_ecg(){

	// T16, T19, X1
	HAL_GPIO_WritePin(mux_v_a_GPIO_Port, mux_v_a_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(mux_v_b_GPIO_Port, mux_v_b_Pin, GPIO_PIN_RESET);

}

void dds_init(){

	// initialize DDS chip

	// clear dds signal pins
	CLR_PINR(RESET_Pin);
	CLR_PINW(W_CLK_Pin);
	CLR_PINF(FQ_UD_Pin);
	SET_PINR(RESET_Pin);

	// send pulse to dds signal pins
	SET_PIND(DATA_Pin);
	HAL_Delay(200);
	CLR_PIND(DATA_Pin);

	// pulse reset
	SET_PINR(RESET_Pin);
	HAL_Delay(200);
	CLR_PINR(RESET_Pin);

	// pulse clock
	SET_PINW(W_CLK_Pin);
	HAL_Delay(200);
	CLR_PINW(W_CLK_Pin);

	// pulse FQ
	SET_PINF(FQ_UD_Pin);
	HAL_Delay(200);
	CLR_PINF(FQ_UD_Pin);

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
