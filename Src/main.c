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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
//#include "semaphores.h"
#include "arm_math.h"
#include "queue.h"
#include "bma400.h"
#include "bma400_defs.h"
#include "BMAWrapper.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticSemaphore_t osStaticMutexDef_t;
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c3;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for fftTask */
osThreadId_t fftTaskHandle;
const osThreadAttr_t fftTask_attributes = {
  .name = "fftTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for uartTask */
osThreadId_t uartTaskHandle;
const osThreadAttr_t uartTask_attributes = {
  .name = "uartTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for toggleTask */
osThreadId_t toggleTaskHandle;
const osThreadAttr_t toggleTask_attributes = {
  .name = "toggleTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for ledTask */
osThreadId_t ledTaskHandle;
const osThreadAttr_t ledTask_attributes = {
  .name = "ledTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for bmaTask */
osThreadId_t bmaTaskHandle;
const osThreadAttr_t bmaTask_attributes = {
  .name = "bmaTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for lockoutTask */
osThreadId_t lockoutTaskHandle;
const osThreadAttr_t lockoutTask_attributes = {
  .name = "lockoutTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for ledMatrixTask */
osThreadId_t ledMatrixTaskHandle;
const osThreadAttr_t ledMatrixTask_attributes = {
  .name = "ledMatrixTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for maxFreqQueue */
osMessageQueueId_t maxFreqQueueHandle;
const osMessageQueueAttr_t maxFreqQueue_attributes = {
  .name = "maxFreqQueue"
};
/* Definitions for uartByteQueue */
osMessageQueueId_t uartByteQueueHandle;
const osMessageQueueAttr_t uartByteQueue_attributes = {
  .name = "uartByteQueue"
};
/* Definitions for imuDataQueue */
osMessageQueueId_t imuDataQueueHandle;
const osMessageQueueAttr_t imuDataQueue_attributes = {
  .name = "imuDataQueue"
};
/* Definitions for imuDataQueue2 */
osMessageQueueId_t imuDataQueue2Handle;
const osMessageQueueAttr_t imuDataQueue2_attributes = {
  .name = "imuDataQueue2"
};
/* Definitions for i2c3Mutex */
osMutexId_t i2c3MutexHandle;
osStaticMutexDef_t i2c3MutexControlBlock;
const osMutexAttr_t i2c3Mutex_attributes = {
  .name = "i2c3Mutex",
  .cb_mem = &i2c3MutexControlBlock,
  .cb_size = sizeof(i2c3MutexControlBlock),
};
/* Definitions for batteryLow */
osEventFlagsId_t batteryLowHandle;
const osEventFlagsAttr_t batteryLow_attributes = {
  .name = "batteryLow"
};
/* USER CODE BEGIN PV */
osSemaphoreId_t imuDataReady;
const osSemaphoreAttr_t imuDataReady_attributes = {
  .name = "imuReadSemaphore"
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C3_Init(void);
static void MX_ADC1_Init(void);
static void MX_SPI1_Init(void);
void StartDefaultTask(void *argument);
void StartFFTTask(void *argument);
void StartUartReporter(void *argument);
void StartToggleTask(void *argument);
void StartLEDTask(void *argument);
void StartBmaTask(void *argument);
void StartLockoutTask(void *argument);
void StartLedMatrixTask(void *argument);

/* USER CODE BEGIN PFP */
int8_t i2c_reg_write(void* hi2c, uint8_t i2c_addr, uint8_t reg_addr, uint8_t *reg_data, uint16_t length);
int8_t i2c_reg_read(void* hi2c, uint8_t i2c_addr, uint8_t reg_addr, uint8_t *reg_data, uint16_t length);

void run_bma400_task(I2C_HandleTypeDef* phi2c, bma400_com_fptr_t pread, bma400_com_fptr_t pwrite);
void run_fft_task(osMessageQueueId_t data_queue);
void run_printf_task(UART_HandleTypeDef* phuart_handle);
void run_toggle_task();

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
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_I2C3_Init();
  MX_ADC1_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();
  /* Create the mutex(es) */
  /* creation of i2c3Mutex */
  i2c3MutexHandle = osMutexNew(&i2c3Mutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  imuDataReady = osSemaphoreNew(1, 0, &imuDataReady_attributes);
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of maxFreqQueue */
  maxFreqQueueHandle = osMessageQueueNew (1, sizeof(uint16_t), &maxFreqQueue_attributes);

  /* creation of uartByteQueue */
  uartByteQueueHandle = osMessageQueueNew (1, sizeof(uint8_t), &uartByteQueue_attributes);

  /* creation of imuDataQueue */
  imuDataQueueHandle = osMessageQueueNew (16, sizeof(struct bma400_sensor_data), &imuDataQueue_attributes);

  /* creation of imuDataQueue2 */
  imuDataQueue2Handle = osMessageQueueNew (8, sizeof(struct bma400_sensor_data), &imuDataQueue2_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */

  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of fftTask */
  fftTaskHandle = osThreadNew(StartFFTTask, NULL, &fftTask_attributes);

  /* creation of uartTask */
  uartTaskHandle = osThreadNew(StartUartReporter, NULL, &uartTask_attributes);

  /* creation of toggleTask */
  toggleTaskHandle = osThreadNew(StartToggleTask, NULL, &toggleTask_attributes);

  /* creation of ledTask */
  ledTaskHandle = osThreadNew(StartLEDTask, NULL, &ledTask_attributes);

  /* creation of bmaTask */
  bmaTaskHandle = osThreadNew(StartBmaTask, NULL, &bmaTask_attributes);

  /* creation of lockoutTask */
  lockoutTaskHandle = osThreadNew(StartLockoutTask, NULL, &lockoutTask_attributes);

  /* creation of ledMatrixTask */
  ledMatrixTaskHandle = osThreadNew(StartLedMatrixTask, NULL, &ledMatrixTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* USER CODE END RTOS_THREADS */

  /* creation of batteryLow */
  batteryLowHandle = osEventFlagsNew(&batteryLow_attributes);

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSE
                              |RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_7;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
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

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_8B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  HAL_ADC_Start(&hadc1);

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
  hi2c1.Init.Timing = 0x00503D58;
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
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.Timing = 0x00300617;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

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
  hspi1.Init.Direction = SPI_DIRECTION_1LINE;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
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
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LED_CS_Pin|LED_REG_SEL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1|GPIO_PIN_3, GPIO_PIN_RESET);

  /*Configure GPIO pins : LED_CS_Pin LED_REG_SEL_Pin */
  GPIO_InitStruct.Pin = LED_CS_Pin|LED_REG_SEL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB1 PB3 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  // SET PULLDOWN INSTEAD
  GPIO_InitStruct.Pin = GPIO_PIN_8;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/*Configure GPIO pin : PB5 */
	GPIO_InitStruct.Pin = GPIO_PIN_5;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
int8_t i2c_reg_write(void* hi2c, uint8_t i2c_addr, uint8_t reg_addr, uint8_t *reg_data, uint16_t length) {
	uint8_t payload[length+1];
	payload[0] = reg_addr;
	for (uint8_t it = 1; it < length + 1; it++) {
		payload[it] = *reg_data;
		reg_data++;
	}
	HAL_StatusTypeDef status = HAL_OK;
	if (osMutexAcquire(i2c3MutexHandle, osWaitForever) == osOK) {
		status |= HAL_I2C_Master_Transmit((I2C_HandleTypeDef*)hi2c, i2c_addr<<1, payload, length + 1, 1000);
		osMutexRelease(i2c3MutexHandle);
	} else {
		status = HAL_ERROR;
	}
	return status;
}

int8_t i2c_reg_read(void* hi2c, uint8_t i2c_addr, uint8_t reg_addr, uint8_t *reg_data, uint16_t length) {
	HAL_StatusTypeDef status = HAL_OK;
	if (osMutexAcquire(i2c3MutexHandle, osWaitForever) == osOK) {
		status |= HAL_I2C_Master_Transmit((I2C_HandleTypeDef*)hi2c, (i2c_addr<<1), &reg_addr, 1, 1000);
		status |= HAL_I2C_Master_Receive((I2C_HandleTypeDef*)hi2c, (i2c_addr<<1), reg_data, length, 1000);
		osMutexRelease(i2c3MutexHandle);
	} else {
		status = HAL_ERROR;
	}
	return status;
}


/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
	while (1) {
		osDelay(1000);
	}
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartFFTTask */
/**
* @brief Function implementing the fftTask thread.
* @param argument: Not used
* @retval None
*/

/* USER CODE END Header_StartFFTTask */
void StartFFTTask(void *argument)
{
  /* USER CODE BEGIN StartFFTTask */
  run_fft_task(imuDataQueueHandle);

  /* USER CODE END StartFFTTask */
}

/* USER CODE BEGIN Header_StartUartReporter */
/**
* @brief Function implementing the uartTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUartReporter */
void StartUartReporter(void *argument)
{
  /* USER CODE BEGIN StartUartReporter */
  run_printf_task(&huart2);
  /* USER CODE END StartUartReporter */
}

/* USER CODE BEGIN Header_StartToggleTask */
/**
* @brief Function implementing the toggleTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartToggleTask */
void StartToggleTask(void *argument)
{
  /* USER CODE BEGIN StartToggleTask */
  /* Infinite loop */
  run_toggle_task();
  /* USER CODE END StartToggleTask */
}

/* USER CODE BEGIN Header_StartLEDTask */
/**
* @brief Function implementing the ledTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLEDTask */
void StartLEDTask(void *argument)
{
  /* USER CODE BEGIN StartLEDTask */
  /* Infinite loop */

	run_led_task((I2C_HandleTypeDef*)&hi2c3, &i2c_reg_read, &i2c_reg_write);
  /* USER CODE END StartLEDTask */
}

/* USER CODE BEGIN Header_StartBmaTask */
/**
* @brief Function implementing the bmaTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartBmaTask */
void StartBmaTask(void *argument)
{
  /* USER CODE BEGIN StartBmaTask */
  /* Infinite loop */
	run_bma400_task(&hi2c3, &i2c_reg_read, &i2c_reg_write);
  /* USER CODE END StartBmaTask */
}

/* USER CODE BEGIN Header_StartLockoutTask */
/**
* @brief Function implementing the lockoutTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLockoutTask */
void StartLockoutTask(void *argument)
{
  /* USER CODE BEGIN StartLockoutTask */
  /* Infinite loop */
	const uint32_t reloadDelay = 3000;
  const uint32_t iterationDelay = 500;
	for(;;)
  {
		uint32_t targetDelay = reloadDelay;
		while (HAL_ADC_Start(&hadc1) != HAL_OK) {
			targetDelay -= iterationDelay;
			osDelay(iterationDelay);
		}
		while (HAL_ADC_PollForConversion(&hadc1, 0) != HAL_OK) {
			targetDelay -= iterationDelay;
			osDelay(iterationDelay);
		}

		const uint32_t val = HAL_ADC_GetValue(&hadc1);
		osMessageQueuePut(uartByteQueueHandle, (void*) &val, 0, 0);
		//155 is 4V
		//127 is ~3.3V
		if (val < 135) {
			osEventFlagsClear(batteryLowHandle, 2);
			osEventFlagsSet(batteryLowHandle, 1);
		} else if (val > 140) {
			osEventFlagsClear(batteryLowHandle, 1);
			osEventFlagsSet(batteryLowHandle, 2);
		}
		osDelay(targetDelay < reloadDelay ? targetDelay : reloadDelay);
  }
  /* USER CODE END StartLockoutTask */
}

/* USER CODE BEGIN Header_StartLedMatrixTask */
/**
* @brief Function implementing the ledMatrixTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLedMatrixTask */
void StartLedMatrixTask(void *argument)
{
  /* USER CODE BEGIN StartLedMatrixTask */
  /* Infinite loop */
  for(;;)
  {
  	//LED_REG_SEL_Pin high (control register)
  	//LED_REG_SEL_Pin low (dot register)
  	// CE low for writing
  	// CE high after writing
  	// CLK should be low for latching
  	uint8_t cword1 = 0<<7 | 1<<6 | 1<<5 | 1<<4 | 1<<3 | 1<<2 | 1<<1 | 1<<0;
  	// set control register
  	HAL_GPIO_WritePin(GPIOA, LED_REG_SEL_Pin, 1);
  	osDelay(1);
  	HAL_GPIO_WritePin(GPIOA, LED_CS_Pin, 0);
  	uint8_t status = HAL_SPI_Transmit(&hspi1, &cword1, 1, 100);
  	HAL_GPIO_WritePin(GPIOA, LED_CS_Pin, 1);
    osDelay(50);
    // set dot register
    uint8_t random_bytes[5];
    for (uint8_t j = 0; j < 5; j++) {
    	random_bytes[j] = rand();
    }
		HAL_GPIO_WritePin(GPIOA, LED_REG_SEL_Pin, 0);
		osDelay(1);
		HAL_GPIO_WritePin(GPIOA, LED_CS_Pin, 0);
		status = HAL_SPI_Transmit(&hspi1, &random_bytes, 5, 100);
		HAL_GPIO_WritePin(GPIOA, LED_CS_Pin, 1);
		osDelay(300);
  }
  /* USER CODE END StartLedMatrixTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
