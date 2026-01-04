#include "Task_Init.h"
#include "freertos.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Mychassis.h"
void Task_Init(void)
{
    // CAN1 初始化
    CanFilter_Init(&hcan1);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    // CAN2 初始化
    CanFilter_Init(&hcan2);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
    // USART4 初始化 遥控器
    __HAL_UART_ENABLE_IT(&huart4, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart4, usart4_dma_buff, sizeof(usart4_dma_buff));
//    // USART5 初始化 JY61
//	__HAL_UART_ENABLE_IT(&huart5, UART_IT_IDLE);
//    HAL_UART_Receive_DMA(&huart5, usart5_dma_buff, sizeof(usart5_dma_buff));
	// USART2 初始化 STP-23L
    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart6, STP6_Data, sizeof(STP6_Data));
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart2, STP2_Data, sizeof(STP2_Data));
//	__HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);
//    HAL_UART_Receive_DMA(&huart3, STP3_Data, sizeof(STP3_Data));
//	__HAL_UART_ENABLE_IT(&huart5, UART_IT_IDLE);
//    HAL_UART_Receive_DMA(&huart5, STP5_Data, sizeof(STP5_Data));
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
    xTaskCreate(Interface_Task,
                "Interface_Task",
                128,
                NULL,
                2,
                &Interface_Task_handle);
}
void Motor_Init(void)
{
    wheelArray.wheels[0].hcan = &hcan1;
    wheelArray.wheels[0].ID = 0x201;
    wheelArray.wheels[0].ready = 0;

    wheelArray.wheels[1].hcan = &hcan1;
    wheelArray.wheels[1].ID = 0x202;
    wheelArray.wheels[1].ready = 0;

    wheelArray.wheels[2].hcan = &hcan1;
    wheelArray.wheels[2].ID = 0x203;
    wheelArray.wheels[2].ready = 0;
    
    wheelArray.wheels[3].hcan = &hcan1;
    wheelArray.wheels[3].ID = 0x204;
    wheelArray.wheels[3].ready = 0;

    Rising.Postion[0].hcan = &hcan2;
    Rising.Postion[0].ID = 0x201;
    Rising.Postion[0].ready = 0;

    Rising.Postion[1].hcan = &hcan2;
    Rising.Postion[1].ID = 0x202;
    Rising.Postion[1].ready = 0;

    Rising.Postion[2].hcan = &hcan2;
    Rising.Postion[2].ID = 0x203;
    Rising.Postion[2].ready = 0;

    Rising.Postion[3].hcan = &hcan2;
    Rising.Postion[3].ID = 0x204;
    Rising.Postion[3].ready = 0;
}
