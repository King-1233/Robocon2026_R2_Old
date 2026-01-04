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
		for (int i = 0; i < 4; i++) // 假设有4个轮子
        {
            if (Wheel_Recv(&wheelArray.wheels[i], hcan, ID, buf))
            {
                break;
            }
        }
    }
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	 if (hcan->Instance == CAN2)
    {
		  uint8_t  buf[8];
		uint32_t ID = CAN_Receive_DataFrame(hcan, buf);
		for (int i = 0; i < 4; i++) // 假设有4个轮子
        {
        if (Rising_Recv(&Rising.Postion[i], hcan, ID, buf))
            {
                break;
            }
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
            STP_23L_DataProcess(STP6_Data, &Stp_front_up);
            HAL_UART_Receive_DMA(&huart6, STP6_Data, sizeof(STP6_Data));
        }
		 if (huart->Instance == USART2)
        { // 波特率230400
            HAL_UART_DMAStop(huart);
            STP_23L_DataProcess(STP2_Data, &Stp_back_up);
            HAL_UART_Receive_DMA(&huart2, STP2_Data, sizeof(STP2_Data));
        }
		 if (huart->Instance == USART3)
        { // 波特率230400
            HAL_UART_DMAStop(huart);
            STP_23L_DataProcess(STP3_Data, &Stp_back_down);
            HAL_UART_Receive_DMA(&huart3, STP3_Data, sizeof(STP3_Data));
        }
		if (huart->Instance == UART5)
        { // 波特率230400
            HAL_UART_DMAStop(huart);
            STP_23L_DataProcess(STP5_Data, &Stp_front_down);
            HAL_UART_Receive_DMA(&huart5, STP5_Data, sizeof(STP5_Data));
        }
	}
}
//void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
//{
//	 if (huart->Instance == USART6) {
//		 STP_23L_DataProcess(STP_Data,&Stp);
//		 HAL_UART_Receive_DMA(&huart6, STP_Data, sizeof(STP_Data));
//	 }
// }

