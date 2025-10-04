
#include "stdint.h"
#include "cmsis_os.h"
#include "main.h"
#include "queue.h"

void run_toggle_task(osMessageQueueId_t freqInputQueue, osMessageQueueId_t debugOutQueue)
{
  /* USER CODE BEGIN StartToggleTask */
  /* Infinite loop */
  uint16_t maxIndexAccumulator = 0;
  uint8_t receiveIndex = 0;
  for(;;)
  {
    xQueueReceive(freqInputQueue, (void *) &receiveIndex, ( TickType_t ) 0 );
    xQueueSend(debugOutQueue, &receiveIndex, 0);
    if (receiveIndex < 1) {
    	receiveIndex = 1;
    }
    osDelay(1000/receiveIndex);
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_3);
  }
  /* USER CODE END StartToggleTask */
}
