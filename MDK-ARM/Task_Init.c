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
	HAL_UARTEx_ReceiveToIdle_DMA(&huart4, usart4_dma_buff, sizeof(usart4_dma_buff));
	__HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
    // USART2 初始化 STP-23L
    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart6, STP6_Data, sizeof(STP6_Data));
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart2, STP2_Data, sizeof(STP2_Data));
    Motor_Init();
	front_up_Init();
    xTaskCreate(Chassis,
                "Chassis",
                512,
                NULL,
                2,
                &Chassis_handle);
    xTaskCreate(Can_Send,
                "Can_Send",
                512,
                NULL,
                2,
                &Can_Send_handle);
    xTaskCreate(PID_Task,
                "PID_Task",
                512,
                NULL,
                2,
                &PID_Task_handle);
    xTaskCreate(Rising_Task,
                "Rising_Task",
                512,
                NULL,
                2,
                &Rising_Task_handle);
    xTaskCreate(Remote_Task,
                "Remote_Task",
                512,
                NULL,
                2,
                &Remote_handle);
}
void Motor_Init(void)
{
    for (int i = 0; i < 4; i++)
    {
        // 初始化底盘电机 CAN1
        wheelArray.wheels[i].hcan = &hcan1;
        wheelArray.wheels[i].ID = 0x201 + i;
        wheelArray.wheels[i].ready = 0;

        // 初始化举升电机 CAN2
        Rising.Postion[i].hcan = &hcan2;
        Rising.Postion[i].ID = 0x201 + i;
        Rising.Postion[i].ready = 0;
    }
    
    for (int i = 0; i < 4; i++)
    {
        // 底盘行走电机PID(速度环)
        PID_Init(&wheelArray.wheels[i].wheel_PID, 16.0f, 0.2f, 0.0f, 10000.0f, 16384.0f);
        // 升降机构电机 PID(串级:位置外环+速度内环)
        PID_Init(&Rising.Postion[i].Postion_PID, 0.05f, 0.0f, 0.0f, 8000.0f, 16384.0f);
        PID_Init(&Rising.Postion[i].Speed_PID, 20.0f, 0.15f, 0.0f, 8000.0f, 16384.0f);
    }
}

float sped0=-100.0f,sped1=100;
float pos0=-10079.0f,pos1=10079.0f;
extern int16_t CAN2_txdata[4];
void front_up_Init()
{

	  CAN_SEND();
	   HAL_Delay(10);//如果写在task_init里面
while(Rising.Postion[0].actual_pos>=pos0&&Rising.Postion[1].actual_pos<=pos1) 
{
	 CAN_SEND();
     HAL_Delay(10);
}
  Rising.Postion[0].pos_offset = Rising.Postion[0].actual_pos; //电机1初始角
  Rising.Postion[1].pos_offset = Rising.Postion[1].actual_pos; //电机2初始角
}
void CAN_SEND()
{
     PID_Control(Rising.Postion[0].motor_wheel_3508.Speed, sped0 , &Rising.Postion[0].Speed_PID);
     PID_Control(Rising.Postion[1].motor_wheel_3508.Speed, sped1, &Rising.Postion[1].Speed_PID);
	 CAN2_txdata[0] = Motor_Limit(Rising.Postion[0].Speed_PID.pid_out );
     CAN2_txdata[1] = Motor_Limit(Rising.Postion[1].Speed_PID.pid_out );
	 MotorSend(&hcan2, 0x200, CAN2_txdata);
}

