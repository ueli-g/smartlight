#include "stdint.h"
#include "cmsis_os.h"
#include "main.h"
#include "queue.h"
extern osMessageQueueId_t maxFreqQueueHandle;

void run_toggle_task() {
	uint8_t receive_index = 0;
	for (;;) {
		osMessageQueueGet(maxFreqQueueHandle, (void*) &receive_index, NULL, 5000);
		if (receive_index < 1) {
			receive_index = 1;
		}
		osDelay(1000 / receive_index);
		//HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_3);
	}
}
