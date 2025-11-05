#include <stdio.h>
#include "cmsis_os.h"
#include "stm32l4xx_hal.h"

extern osMessageQueueId_t uartByteQueueHandle;

void run_printf_task(UART_HandleTypeDef *phuart_handle) {
	uint8_t receive_byte;
	char MSGBUF[100];
	for (;;) {
		osStatus queue_status = osMessageQueueGet(uartByteQueueHandle, &receive_byte, NULL, 5000);
		if (queue_status != osOK) {
			osDelay(1);
			continue;
		}
		int n_chars_written = sprintf(MSGBUF, "Max frequency index is %d\r\n", receive_byte);
		if (n_chars_written > 0) {
			HAL_UART_Transmit(phuart_handle, MSGBUF, (uint16_t)n_chars_written, 100);
		}
	}
}
