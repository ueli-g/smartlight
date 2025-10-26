/*
 * task_fft.c
 *
 *  Created on: Oct 4, 2025
 *      Author: ugraf
 */
#include "stdlib.h"

#include "cmsis_os.h"
#include "queue.h"
#include "arm_math.h"

#include "bma400_defs.h"

extern osMessageQueueId_t maxFreqQueueHandle;
extern osMessageQueueId_t uartByteQueueHandle;

void run_fft_task(osMessageQueueId_t data_queue) {

#define SAMPLE_BUFFER_LENGTH        32
#define SAMPLE_BUFFER_LENGTH_HALF   (SAMPLE_BUFFER_LENGTH/2)
#define SAMPLING_RATE               100

	int16_t imuDataBuffer[SAMPLE_BUFFER_LENGTH];
	for (int i = 0; i < SAMPLE_BUFFER_LENGTH; i++) {
		imuDataBuffer[i] = 0;
	}
	int16_t maxValue;
	int16_t minValue;
	uint32_t maxIndex;
	uint32_t minIndex;
	uint8_t maxSendIndex;

	struct bma400_sensor_data rx_imu_data;

	arm_rfft_instance_q15 fft;

	int16_t fftDataInput[SAMPLE_BUFFER_LENGTH];
	int16_t fftDataBuffer[2 * SAMPLE_BUFFER_LENGTH];
	arm_status success = arm_rfft_init_q15(&fft, SAMPLE_BUFFER_LENGTH, 0, 0);

	for (;;) {

		osStatus_t receive_status = osMessageQueueGet(data_queue, (void*) &rx_imu_data, NULL, 5000);
		if (receive_status != osOK) {
			osDelay(1);
			continue;
		}

		for (int i = 0; i < (SAMPLE_BUFFER_LENGTH - 1); i++) {
			imuDataBuffer[i] = imuDataBuffer[i + 1];
		}
		imuDataBuffer[SAMPLE_BUFFER_LENGTH - 1] = (abs(rx_imu_data.x) / 3) + (abs(rx_imu_data.y) / 3) + (abs(rx_imu_data.z) / 3);
		for (int i = 0; i < SAMPLE_BUFFER_LENGTH; i++) {
			fftDataInput[i] = imuDataBuffer[i];
		}
		arm_rfft_q15(&fft, fftDataInput, fftDataBuffer);

		/* find dominant frequency */
		arm_max_q15(fftDataBuffer + 1, SAMPLE_BUFFER_LENGTH - 1, &maxValue, &maxIndex);
		arm_min_q15(fftDataBuffer + 1, SAMPLE_BUFFER_LENGTH - 1, &minValue, &minIndex);
		maxIndex = maxIndex + 1;
		minIndex = minIndex + 1;
		maxIndex = maxValue > -minValue ? maxIndex : minIndex;
		maxValue = maxValue > -minValue ? maxValue : -minValue;
		maxSendIndex = (uint8_t) maxIndex;
		osMessageQueuePut(maxFreqQueueHandle, (void*) &maxSendIndex, 0, 0);
		osMessageQueuePut(uartByteQueueHandle, (void*) &maxSendIndex, 0, 0);
	}
}
