#include "Task_Init.h"
#include "freertos.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Mychassis.h"
void Task_Init(void)
{
    // CAN1初始化
    CanFilter_Init(&hcan1);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    // CAN2初始化
    CanFilter_Init(&hcan2);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
    // USART4初始化遥控器
    __HAL_UART_ENABLE_IT(&huart4, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart4, usart4_dma_buff, sizeof(usart4_dma_buff));
	// USART2 初始化 STP-23L
    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart6, STP6_Data, sizeof(STP6_Data));
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart2, STP2_Data, sizeof(STP2_Data));
    Motor_Init();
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
void Motor_Init(void)
{
    for (int i = 0; i < 4; i++)
    {
        // 初始化底盘电机 CAN1
        wheelArray.wheels[i].hcan  = &hcan1;
        wheelArray.wheels[i].ID    = 0x201 + i;
        wheelArray.wheels[i].ready = 0;

        // 初始化举升电机 CAN2
        Rising.Postion[i].hcan     = &hcan2;
        Rising.Postion[i].ID       = 0x201 + i;
        Rising.Postion[i].ready    = 0;
    }
}
