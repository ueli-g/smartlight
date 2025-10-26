#include "cmsis_os.h"
#include "stm32l4xx_hal.h"
#include "queue.h"

extern osMessageQueueId_t uartByteQueueHandle;

void run_printf_task(UART_HandleTypeDef *phuart_handle) {
	uint8_t receive_byte;
	char MSGBUF[10];
	char NL[] = "\r\n";
	for (;;) {
		osStatus queue_status = osMessageQueueGet(uartByteQueueHandle, &receive_byte, NULL, 5000);
		if (queue_status != osOK) {
			osDelay(1);
			continue;
		}
		utoa(receive_byte, MSGBUF, 10);
		HAL_UART_Transmit(phuart_handle, MSGBUF, sizeof(MSGBUF), 100);
		HAL_UART_Transmit(phuart_handle, NL, sizeof(NL), 100);
	}
}
