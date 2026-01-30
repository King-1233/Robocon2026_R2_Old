#include "Callback.h"
#include "STP-23L.h"
#include "Mychassis.h"
#include "motorEx.h"
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{ // 接收3508的数据

    if (hcan->Instance == CAN1)
    {

        uint8_t  buf[8];
		uint32_t ID = CAN_Receive_DataFrame(hcan, buf);
		switch (ID) 
    {
        case 0x201:
            Wheel_Recv(&wheelArray.wheels[0], hcan, ID, buf);
            break;
        case 0x202:
            Wheel_Recv(&wheelArray.wheels[1], hcan, ID, buf);
            break;
        case 0x203:
            Wheel_Recv(&wheelArray.wheels[2], hcan, ID, buf);
            break;
        case 0x204:
            Wheel_Recv(&wheelArray.wheels[3], hcan, ID, buf);
            break;
        
        default:
            // 处理其他 ID，如底盘电机或传感器
            break;
        }
    }
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	 if (hcan->Instance == CAN2)
    {
		  uint8_t  buf[8];
		uint32_t ID = CAN_Receive_DataFrame(hcan, buf);
		switch (ID) 
    {
        case 0x201:
            Rising_Recv(&Rising.Postion[0], hcan, ID, buf);
            break;
        case 0x202:
            Rising_Recv(&Rising.Postion[1], hcan, ID, buf);
            break;
        case 0x203:
            Rising_Recv(&Rising.Postion[2], hcan, ID, buf);
            break;
        case 0x204:
            Rising_Recv(&Rising.Postion[3], hcan, ID, buf);
            break;
        
        default:
            // 处理其他 ID，如底盘电机或传感器
            break;
		}
    }
}
void UART_IT(UART_HandleTypeDef *huart)
{
	  if (__HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE) && __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
    {
	        __HAL_UART_CLEAR_IDLEFLAG(huart);

        if (huart->Instance == USART6)
        { // 波特率230400
            HAL_UART_DMAStop(huart);
            STP_23L_DataProcess(STP6_Data, &Stp_Up_Front);
            HAL_UART_Receive_DMA(&huart6, STP6_Data, sizeof(STP6_Data));
        }
		 if (huart->Instance == USART2)
        { // 波特率230400
            HAL_UART_DMAStop(huart);
            STP_23L_DataProcess(STP2_Data, &Stp_Up_Back);
            HAL_UART_Receive_DMA(&huart2, STP2_Data, sizeof(STP2_Data));
        }
		 if (huart->Instance == USART3)
        { // 波特率230400
              HAL_UART_DMAStop(huart);
            STP_23L_DataProcess(STP3_Data, &Stp_Down_Front);
            HAL_UART_Receive_DMA(&huart3, STP3_Data, sizeof(STP3_Data));
        }
		if (huart->Instance == UART5)
        { // 波特率230400
            HAL_UART_DMAStop(huart);
            STP_23L_DataProcess(STP5_Data, &Stp_Down_Back);
            HAL_UART_Receive_DMA(&huart5, STP5_Data, sizeof(STP5_Data));
        }
	}
}
