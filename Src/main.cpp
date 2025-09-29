/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2019 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "queue.h"
#include "bma400.h"
#include "BMAWrapper.h"
#include <lp55231.h>
#include <cmath>
#include <algorithm>
#include <list>
#include <Eigen/Core>
#include <unsupported/Eigen/FFT>
#include <kiss_fft.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define I2C_ADDRESS        0x30F
#define I2C_TIMING      0x00D00E28
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c3;

UART_HandleTypeDef huart2;

osThreadId_t defaultTaskHandle;
/* USER CODE BEGIN PV */
osThreadId_t fftTaskHandle;
QueueHandle_t bma400_sensor_data_queue;
struct bma400_dev imu;
static Lp55231Engines led_driver;
Eigen::Vector3f imuvec{0, 0, 0};

/*static const uint16_t otherledprogram[] = {
	39821,
40079,
40845,
40968,
40846,
40968,
40847,
40968,
1279,
1370,
1114,
2047,
40968,
7,
57,
449
};*/
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C3_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
void StartFFTTask(void *argument);
void delay_ms(uint32_t period);
int8_t i2c_reg_write(uint8_t i2c_addr, uint8_t reg_addr, uint8_t *reg_data, uint16_t length);
int8_t i2c_reg_read(uint8_t i2c_addr, uint8_t reg_addr, uint8_t *reg_data, uint16_t length);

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
  /* USER CODE BEGIN 2 */
  bma400_setup(i2c_reg_read, i2c_reg_write, delay_ms, &imu);
  led_driver.reg_read = i2c_reg_read;
  led_driver.reg_write = i2c_reg_write;
  led_driver.hal_delay = delay_ms;
  led_driver.Enable();
  for (int i = 0; i < 3; i++) {
  	  led_driver.AssignChannelToMasterFader(3*i+0, i);
  	  led_driver.AssignChannelToMasterFader(3*i+1, i);
  	  led_driver.AssignChannelToMasterFader(3*i+2, i);
    }

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);


  /* USER CODE END 2 */

  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  bma400_sensor_data_queue = xQueueCreate( 3, sizeof( struct bma400_sensor_data) );


  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  const osThreadAttr_t defaultTask_attributes = {
    .name = "defaultTask",
	.attr_bits = NULL,
	.cb_mem = NULL,
	.cb_size = NULL,
	.stack_mem = NULL,
	.stack_size = 1024, //128,
	.priority = (osPriority_t) osPriorityNormal,
	.tz_module = NULL,
	.reserved = NULL
	//.stack_size = 128
    //.priority = (osPriority_t) osPriorityNormal
  };
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  int fftTask_stacksize = 1024;
  int fftTask_stackmem[fftTask_stacksize];

  int fftTask_cb_size = 128;
  int fftTask_cbmem[fftTask_cb_size];

  const osThreadAttr_t fftTask_attributes = {
        .name = "fftTask",
    	.attr_bits = NULL,
    	.cb_mem = fftTask_cbmem,
    	.cb_size = fftTask_cb_size,
    	.stack_mem = fftTask_stackmem,
		.stack_size = fftTask_stacksize,
    	.priority = (osPriority_t) osPriorityNormal,
    	.tz_module = NULL,
    	.reserved = NULL
      };
    fftTaskHandle = osThreadNew(StartFFTTask, NULL, &fftTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();
  
  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  for (uint8_t it = 0; it < 9; it++) {
	  led_driver.SetLogBrightness(it, true);
  }

  int counter = 1500;

  for (int i = 0; i < 9; i++) {
	  led_driver.SetChannelPWM(i, 255);
  }
  std::list<float> xhistory;

  while (1)
  {
	  // manipulate freqvec
	  led_driver.SetMasterFader(0, imuvec[0]);
	  led_driver.SetMasterFader(1, imuvec[1]);
	  led_driver.SetMasterFader(2, imuvec[2]);

	  HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_3);
	  HAL_Delay(50);
	  if (counter-- < 0 ) {
		  led_driver.SetMasterFader(0, 0);
		  led_driver.SetMasterFader(1, 0);
		  led_driver.SetMasterFader(2, 0);

		  RCC->CFGR |= RCC_CFGR_STOPWUCK;
		  HAL_PWREx_EnterSTOP0Mode(PWR_STOPENTRY_WFI);
		  counter = 1500;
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB busses clocks 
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_I2C1
                              |RCC_PERIPHCLK_I2C3;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.I2c3ClockSelection = RCC_I2C3CLKSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure the main internal regulator output voltage 
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }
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
  hi2c3.Init.Timing = 0x00303D5B;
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

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);

  /*Configure GPIO pin : PB3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

}

/* USER CODE BEGIN 4 */

int8_t i2c_reg_write(uint8_t i2c_addr, uint8_t reg_addr, uint8_t *reg_data, uint16_t length) {
	uint8_t payload[length+1];
	payload[0] = reg_addr;
	for (uint8_t it = 1; it < length + 1; it++) {
		payload[it] = *reg_data;
		reg_data++;
	}
	HAL_I2C_Master_Transmit(&hi2c3, i2c_addr<<1, payload, length + 1, 1000);

	return 0;
}
int8_t i2c_reg_read(uint8_t i2c_addr, uint8_t reg_addr, uint8_t *reg_data, uint16_t length) {
	HAL_I2C_Master_Transmit(&hi2c3, (i2c_addr<<1), &reg_addr, 1, 1000);
	HAL_I2C_Master_Receive(&hi2c3, (i2c_addr<<1), reg_data, length, 1000);

	return 0;
}

void delay_ms(uint32_t period)
{
  HAL_Delay(period);
}


void StartFFTTask(void *argument)
{
  /* USER CODE BEGIN 5 */

	bma400_sensor_data rx_imu_data;
	const uint history_length = 32;

	kiss_fft_cpx cx_in[history_length];
	kiss_fft_cpx cx_inbox[history_length];
	kiss_fft_cpx cx_out[history_length];

	for (int i = 0; i < history_length; i++) {
		cx_inbox[i].r = 0;
		cx_inbox[i].i = 0;
	}

	size_t memneeded = 2 * sizeof(int) + 2 * 32 * sizeof(int) + sizeof(kiss_fft_cpx) + sizeof(kiss_fft_cpx) * (history_length-1);
	uint8_t membuffer[memneeded];
	kiss_fft_cfg cfg = kiss_fft_alloc(history_length,0,membuffer,&memneeded);

	int loopcounter = 0;
  /* Infinite loop */
  for(;;)
  {
	  HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_3);
	  osDelay(100);

	  int inbox_counter = 0;
	  kiss_fft_cpx * cx_inbox_iterator = cx_inbox;
	  if (bma400_sensor_data_queue != 0) {
		  while( xQueueReceive( bma400_sensor_data_queue, (void *) &rx_imu_data, ( TickType_t ) 0 ) )
			  {
			  	  if (inbox_counter == history_length) {
			  		  break;
			  	  }
			  	  cx_inbox_iterator->r = (float) rx_imu_data.x;
			  	  cx_inbox_iterator->i = 0;
			  	  cx_inbox_iterator++;
			  	  inbox_counter++;
			  }
	  }
	  kiss_fft_cpx cx_in_concatenated[history_length];
	  std::copy(cx_in + inbox_counter, cx_in + history_length, cx_in_concatenated);
	  std::copy(cx_inbox, cx_inbox + inbox_counter, cx_in_concatenated + history_length - inbox_counter);
	  std::copy(cx_in_concatenated, cx_in_concatenated + history_length, cx_in);
	  kiss_fft(cfg , cx_in , cx_out);

	  loopcounter++;
	  if (loopcounter==history_length) {
		  float maxabs = 0;
		  int maxint = 0;
		  for (int i = 0; i < history_length / 2; i++) {
			  if (std::pow(cx_out[i].r, 2) + std::pow(cx_out[i].i, 2) > maxabs) {
				  maxabs = std::pow(cx_out[i].r, 2) + std::pow(cx_out[i].i, 2);
				  maxint = i;
			  }
		  }
		  float maxfreq = maxint / (float)history_length * 10.0f;
		  // next implement a wave generator, keeping track of the light wave and make sure it converges to freq and phase of the imu oscillation
		  loopcounter = 0;
	  }

  }
  /* USER CODE END 5 */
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

	bma400_sensor_data tx_imu_data;

  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
	  HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_3);

	  bma400_get_accel_data(BMA400_DATA_ONLY, &tx_imu_data, &imu);

	  if( bma400_sensor_data_queue != NULL ) {
		  int send_status = xQueueSend( bma400_sensor_data_queue, ( const void * ) (&tx_imu_data), ( TickType_t ) 10 );
		  send_status = send_status+1;
	  };
	  osDelay(100);
  }
  /* USER CODE END 5 */ 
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
  if (htim->Instance == TIM1) {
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
void assert_failed(char *file, uint32_t line)
{ 
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
