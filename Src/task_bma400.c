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
extern osEventFlagsId_t batteryLowHandle;

void delay_ms(uint32_t period)
{
	osDelay(period);
}

typedef enum {
		INI,
		RUN,
		ERR,
		OFF
} state;

void run_bma400_task(I2C_HandleTypeDef* phi2c, bma400_com_fptr_t pread, bma400_com_fptr_t pwrite) {
	struct bma400_dev imu;
	state state = INI;
	if (bma400_setup(phi2c, pread, pwrite, delay_ms, &imu) == 0) {
		state = RUN;
	} else {
		state = ERR;
	}

	struct bma400_sensor_data tx_imu_data;
	for(;;)
	  {
			uint32_t batteryLowFlags = osEventFlagsGet(batteryLowHandle);
			if ((batteryLowFlags == 1) && (state != OFF)) {
				bma400_set_power_mode(BMA400_SLEEP_MODE, &imu);
				state = OFF;
			} else if ((batteryLowFlags == 2) && (state == OFF)) {
				state = INI;
			}

			switch (state) {
				case INI: {
					if (bma400_setup(phi2c, pread, pwrite, delay_ms, &imu) == 0) {
						state = RUN;
					} else {
						state = ERR;
					}
					osDelay(100);
					break;
				}
				case RUN: {
					if (osSemaphoreAcquire(imuDataReady, 1000) == osOK ) {
						if (bma400_get_accel_data(BMA400_DATA_SENSOR_TIME, &tx_imu_data, &imu) == 0) {
							osMessageQueuePut(imuDataQueueHandle, &tx_imu_data, 0, 10);
							osMessageQueuePut(imuDataQueue2Handle, &tx_imu_data, 0, 10);
						} else {
							state = ERR;
						}
						osDelay(1);
					} else {
						osDelay(1000);
					}
					break;
				}
				case ERR: {
					bma400_soft_reset(&imu);
					state = INI;
					osDelay(100);
					break;
				}
				case OFF: {
					osDelay(1000);
					break;
				}
			}
	  }

}
