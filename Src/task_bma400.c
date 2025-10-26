/*
 * task_bma400.c
 *
 *  Created on: Oct 4, 2025
 *      Author: ugraf
 */

#include "cmsis_os.h"

#include "stm32l4xx_hal.h"

#include "cmsis_os.h"
#include "freertos.h"
#include "semphr.h"

#include "queue.h"

#include "bma400.h"
#include "BMAWrapper.h"

extern osSemaphoreId_t imuDataReady;
extern osMessageQueueId_t imuDataQueueHandle;
extern osMessageQueueId_t imuDataQueue2Handle;

void delay_ms(uint32_t period)
{
	osDelay(period);
}

void run_bma400_task(I2C_HandleTypeDef* phi2c, bma400_com_fptr_t pread, bma400_com_fptr_t pwrite) {
	struct bma400_dev imu;
	bma400_setup(phi2c, pread, pwrite, delay_ms, &imu);
	struct bma400_sensor_data tx_imu_data;
	for(;;)
	  {
				if (osSemaphoreAcquire(imuDataReady, 5000) == osOK ) {
					HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_3);
					bma400_get_accel_data(BMA400_DATA_ONLY, &tx_imu_data, &imu);
					osMessageQueuePut(imuDataQueueHandle, &tx_imu_data, 0, 10);
					osMessageQueuePut(imuDataQueue2Handle, &tx_imu_data, 0, 10);
				} else {
					osDelay(1);
			}
	  }

}
