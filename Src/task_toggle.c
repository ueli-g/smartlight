#include "stdint.h"
#include "cmsis_os.h"
#include "main.h"
#include "queue.h"
extern osMessageQueueId_t maxFreqQueueHandle;

void run_toggle_task() {
	uint8_t receive_index = 0;
	uint16_t delay_time = 1000;
	for (;;) {
		if (osMessageQueueGet(maxFreqQueueHandle, (void*) &receive_index, NULL, 0) == osOK) {
			receive_index = receive_index > 0 ? receive_index : 1;
			delay_time = 1000 / receive_index;
		}
		osDelay(delay_time);
		HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_3);
	}
}
