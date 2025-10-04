
#include "cmsis_os.h"
#include "stm32l4xx_hal.h"
#include "queue.h"

void run_printf_task(osMessageQueueId_t byte_receive_handle, UART_HandleTypeDef* phuart_handle) {
	uint8_t receive_byte;
	char MSGBUF[10];
	char NL[] = "\r\n";
	  /* Infinite loop */
	for(;;) {
		xQueueReceive( byte_receive_handle, (void *) &receive_byte, ( TickType_t ) 40000000 );
		utoa(receive_byte, MSGBUF, 10);
		HAL_UART_Transmit(phuart_handle, MSGBUF, sizeof(MSGBUF), 100);
		HAL_UART_Transmit(phuart_handle, NL, sizeof(NL), 100);
	}
}
