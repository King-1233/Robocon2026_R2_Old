#include "Task_Init.h"
#include "freertos.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Mychassis.h"
void Task_Init(void)
{

  // 开启can1通信
  CanFilter_Init(&hcan1);
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
  // 开启can2通信
  CanFilter_Init(&hcan2);
  HAL_CAN_Start(&hcan2);
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);

  	  __HAL_UART_ENABLE_IT(&huart4, UART_IT_IDLE);
      HAL_UART_Receive_DMA(&huart4, usart4_dma_buff, sizeof(usart4_dma_buff));
	
	__HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart6, STP6_Data, sizeof(STP6_Data));	
	__HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart2, STP2_Data, sizeof(STP2_Data));	
  xTaskCreate(Chassis,
              "Chassis",
              256,
              NULL,
              2,
              &Chassis_handle);
  xTaskCreate(Can_Send,
              "Can_Send",
              256,
              NULL,
              2,
              &Can_Send_handle);
  xTaskCreate(PID_Task,
              "PID_Task",
              256,
              NULL,
              2,
              &PID_Task_handle);
  xTaskCreate(Rising_Task,
              "Rising_Task",
              256,
              NULL,
              2,
              &Rising_Task_handle);
  xTaskCreate(Remote_Task,
              "Remote_Task",
              128,
              NULL,
              2,
              &Remote_handle);
}
