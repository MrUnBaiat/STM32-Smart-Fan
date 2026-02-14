/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "ili9341.h"
#include "fonts.h"
#include <math.h>

#include "INA219.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define POS_EXCITED_Y1 11
#define POS_EXCITED_Y2 115

#define POS_IDLE_Y 68

#define POS_1_X 16
#define POS_2_X 80
#define POS_3_X 144
#define POS_4_X 176
#define POS_5_X 240
#define Neutral 2200
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */
//uint16_t test = 0;

uint8_t eState = 0;

//uint8_t convCompl;

volatile uint16_t analogaData;
volatile uint16_t ADC_dummy_read;

uint16_t temp=200;
uint16_t prevTemp=200;
uint16_t analogTemp=2200;

uint8_t flag = 0;
uint8_t motorStatus = 0;//0 not working, 1 speed = 10000, 2 speed = 15000, 3 speed = 20000
uint16_t normValue[3] = {65410, 65444, 65460};



uint16_t goal = 200;
uint16_t prevGoal=200;

INA219_t ina219;
uint32_t current = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

void setMotor(uint16_t sp);
int getTeperature(uint16_t ADC_value);
void makeDecision();
void displayUpdate();
void setExitedDisplay();
void setExitedDisplay();

/*
void setMotor(uint16_t sp){
	//__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 20000);

	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, sp);

	if(sp > 0){
		motorStatus = sp / 5000 - 1;
	}
	else{
		motorStatus = 0;
	}

}

int getTeperature(uint16_t ADC_value){
	return (int)(-0.000000042*pow(ADC_value,3) + 0.000312*pow(ADC_value,2) - 0.97977*ADC_value + 1303.87);//return temp in hundreds 24.1C = 241
}

void makeDecision(){
	if(eState){
	uint16_t speed;
		if(temp>=goal){
			uint16_t difference;
			difference = temp - goal;
			if(difference<5){
				speed = 10000;
			}
			else if(difference<15){
				speed = 15000;
			}
			else{
				speed = 20000;
			}

		}
		else{
			speed = 0;
		}
		setMotor(speed);
	}
}

void displayUpdate(){
	//test += 1000;
	char data;
	if(eState){//idle
		if(temp%10!=prevTemp%10){
			data = (temp%10)+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_4_X, POS_IDLE_Y, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
				//a 3
			//write string la x:POS_3_X si y:POS_Y str(goal%10);
		}
		if((temp%100)/10!=(prevTemp%100)%10){
			data = (temp%100)/10+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_2_X, POS_IDLE_Y, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
				//a 2
		}
		if((temp/100)!=(prevTemp/100)){
			data = temp/100+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_1_X, POS_IDLE_Y, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
				//prima

		}
	}
	else{//exited
		//test += 1000;
		if(goal%10!=prevGoal%10){
			data = (goal%10)+'0';
			//data = '9';
			//test = 999;
			ILI9341_Select();
			ILI9341_WriteChar(POS_4_X, POS_EXCITED_Y2, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
			//test = 9999;
				//a 3
				//write string la x:POS_3_X si y:POS_Y str(goal%10);
		}
		if((goal%100)/10!=(prevGoal%100)%10){
			data = (goal%100)/10+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_2_X, POS_EXCITED_Y2, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
				//a 2
		}
		if((goal%100)/10!=(prevGoal%100)%10){
			data = goal/100+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_1_X, POS_EXCITED_Y2, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
				//prima
		}
		//test += 1000;
	}
}

void setExitedDisplay(){
	ILI9341_FillScreen(ILI9341_BLACK);



	uint16_t temporary = temp;
	char str[5]="XX.XC";
	str[3] = temporary % 10 +'0';
	temporary /=10;
	str[1] = temporary % 10 + '0';
	temporary /=10;
	str[0] = temporary + '0';

	ILI9341_WriteString(POS_1_X, POS_EXCITED_Y1, str, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);

	temporary = goal;
	str[4] = 'C';
	str[3] = temporary % 10 +'0';
	temporary /=10;
	str[2] = '.';
	str[1] = temporary % 10 +'0';
	temporary /=10;
	str[0] = temporary+ '0';
	ILI9341_WriteString(POS_1_X, POS_EXCITED_Y2, str, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
}

void setIdleDisplay(){
	ILI9341_FillScreen(ILI9341_BLACK);
	uint16_t temporary = temp;
	char str[5]="XX.XC";
	str[3] = temporary % 10 + '0';
	temporary /=10;
	str[1] = temporary % 10 + '0';
	temporary /=10;
	str[0] = temporary + '0';
	ILI9341_WriteString(POS_1_X, POS_IDLE_Y, str, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
}*/

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_SPI1_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  while(!INA219_Init(&ina219, &hi2c1, INA219_ADDRESS)){

  }
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
  //HAL_Delay(100);
  ILI9341_Unselect();
  ILI9341_Init();
  setExitedDisplay();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  current = 0;
	  if(motorStatus){
		  for(uint8_t i = 0; i < 5; i++){
			  uint16_t temporary = 0;
			  do{
				  temporary= INA219_ReadCurrent(&ina219);
			  }while(!temporary);
			  current += temporary;
		  }
		  current /= 5;
		  if(current > normValue[motorStatus-1]+25 || current < normValue[motorStatus-1]-25){
			  setMotor(0);
			  HAL_Delay(1000);
		  }
	  }

	  if(!eState){//exited
		  HAL_ADC_Start(&hadc1);
		  HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
		  ADC_dummy_read = HAL_ADC_GetValue(&hadc1);

		  HAL_ADC_Start(&hadc1);
		  HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
		  analogaData = HAL_ADC_GetValue(&hadc1);
		  HAL_ADC_Stop(&hadc1);

		  if(analogaData > 4000){
			  prevGoal = goal;
			  goal +=10;
			  displayUpdate();
	  		  }
		  else if(analogaData > Neutral + 600){
			  prevGoal = goal;
			  goal++;
			  displayUpdate();
	  		  }
		  else if(analogaData < 300){
			  prevGoal = goal;
			  goal -= 10;
			  displayUpdate();
		  }
		  else if(analogaData < Neutral - 600){
			  prevGoal = goal;
			  goal--;
			  displayUpdate();
		  }

	  }
	  else{
		  analogaData = 0;
		  for(uint8_t i = 0;i < 5; i++){
			  HAL_ADC_Start(&hadc1);
			  HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
			  analogaData += HAL_ADC_GetValue(&hadc1);
			  HAL_ADC_Start(&hadc1);
			  HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
			  ADC_dummy_read = HAL_ADC_GetValue(&hadc1);
			  HAL_ADC_Stop(&hadc1);
		  }
		  analogaData /= 5;
		  if(analogaData - analogTemp > 500 || analogaData - analogTemp < 500){
			  analogTemp = analogaData;
			  prevTemp = temp;
			  temp = getTeperature(analogTemp);
			  makeDecision();
			  displayUpdate();
		  }
	  	   HAL_Delay(2000);
	  }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV4;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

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
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.LowPowerAutoPowerOff = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DiscontinuousConvMode = ENABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_39CYCLES_5;
  hadc1.Init.SamplingTimeCommon2 = ADC_SAMPLETIME_1CYCLE_5;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00303D5B;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 64-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 20000-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, LCD_CS_Pin|LCD_DC_Pin|LCD_RES_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : LCD_CS_Pin LCD_DC_Pin LCD_RES_Pin */
  GPIO_InitStruct.Pin = LCD_CS_Pin|LCD_DC_Pin|LCD_RES_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : JoyStickButton_Pin */
  GPIO_InitStruct.Pin = JoyStickButton_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(JoyStickButton_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI2_3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI2_3_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


void setMotor(uint16_t sp){
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, sp);

	if(sp > 0){
		motorStatus = sp / 5000 - 1;
	}
	else{
		motorStatus = 0;
	}
}

int getTeperature(uint16_t ADC_value){
	return (int)(-0.000000042*pow(ADC_value,3) + 0.000312*pow(ADC_value,2) - 0.97977*ADC_value + 1303.87);//return temp in hundreds 24.1C = 241
}

void makeDecision(){
	if(eState){
		uint16_t speed;
		if(temp>=goal){
			uint16_t difference;
			difference = temp - goal;
			if(difference<5){
				speed = 10000;
			}
			else if(difference<15){
				speed = 15000;
			}
			else{
				speed = 20000;
			}

		}
		else{
			speed = 0;
		}
		setMotor(speed);
	}
}

void displayUpdate(){
	char data;
	if(eState){//idle
		if(temp%10!=prevTemp%10){
			data = (temp%10)+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_4_X, POS_IDLE_Y, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
		}
		if((temp%100)/10!=(prevTemp%100)%10){
			data = (temp%100)/10+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_2_X, POS_IDLE_Y, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
		}
		if((temp/100)!=(prevTemp/100)){
			data = temp/100+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_1_X, POS_IDLE_Y, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
		}
	}
	else{//exited
		if(goal%10!=prevGoal%10){
			data = (goal%10)+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_4_X, POS_EXCITED_Y2, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
		}
		if((goal%100)/10!=(prevGoal%100)%10){
			data = (goal%100)/10+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_2_X, POS_EXCITED_Y2, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
		}
		if((goal%100)/10!=(prevGoal%100)%10){
			data = goal/100+'0';
			ILI9341_Select();
			ILI9341_WriteChar(POS_1_X, POS_EXCITED_Y2, data, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
			ILI9341_Unselect();
		}
	}
}

void setExitedDisplay(){
	ILI9341_FillScreen(ILI9341_BLACK);

	uint16_t temporary = temp;
	char str[5]="XX.XC";
	str[3] = temporary % 10 +'0';
	temporary /=10;
	str[1] = temporary % 10 + '0';
	temporary /=10;
	str[0] = temporary + '0';
	ILI9341_WriteString(POS_1_X, POS_EXCITED_Y1, str, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);

	temporary = goal;
	str[4] = 'C';
	str[3] = temporary % 10 +'0';
	temporary /=10;
	str[2] = '.';
	str[1] = temporary % 10 +'0';
	temporary /=10;
	str[0] = temporary+ '0';
	ILI9341_WriteString(POS_1_X, POS_EXCITED_Y2, str, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
}

void setIdleDisplay(){
	ILI9341_FillScreen(ILI9341_BLACK);

	uint16_t temporary = temp;
	char str[5]="XX.XC";
	str[3] = temporary % 10 + '0';
	temporary /=10;
	str[1] = temporary % 10 + '0';
	temporary /=10;
	str[0] = temporary + '0';
	ILI9341_WriteString(POS_1_X, POS_IDLE_Y, str, Font_64x104, ILI9341_WHITE, ILI9341_BLACK);
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(GPIO_Pin);
  ILI9341_Unselect();
  if(flag){
	  if(GPIO_Pin == JoyStickButton_Pin){
	  		flag++;
	  		//ILI9341_Unselect();
	  		if(eState){
	  			eState = 0;
	  			setExitedDisplay();;
	  		}
	  		else{
	  			eState = 1;
	  			setIdleDisplay();
	  		}
	  }
  }
  else{
	  flag--;
  }
  /* NOTE: This function should not be modified, when the callback is needed,
           the HAL_GPIO_EXTI_Falling_Callback could be implemented in the user file
   */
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

#ifdef  USE_FULL_ASSERT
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
