/*
 * task_bma400.c
 *
 *  Created on: Oct 4, 2025
 *      Author: ugraf
 */

#include "cmsis_os.h"

#include "stm32l4xx_hal.h"

#include "queue.h"

#include "bma400.h"
#include "BMAWrapper.h"


void delay_ms(uint32_t period)
{
  HAL_Delay(period);
}

void run_bma400_task(I2C_HandleTypeDef* phi2c, bma400_com_fptr_t pread, bma400_com_fptr_t pwrite, osMessageQueueId_t data_queue) {
	struct bma400_dev imu;
	bma400_setup(phi2c, pread, pwrite, delay_ms, &imu);
	struct bma400_sensor_data tx_imu_data;
	for(;;)
	  {
		  bma400_get_accel_data(BMA400_DATA_ONLY, &tx_imu_data, &imu);
		  if( data_queue != NULL ) {
			  int send_status = xQueueSend( data_queue, ( const void * ) (&tx_imu_data), ( TickType_t ) 10 );
			  send_status = send_status+1;
		  };
		  osDelay(10);
	  }

}
