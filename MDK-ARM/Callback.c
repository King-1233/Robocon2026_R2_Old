#include "Callback.h"
#include "STP-23L.h"
#include "Mychassis.h"
#include "motorEx.h"
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    Process_CAN_Motor_Data(hcan);
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    Process_CAN_Motor_Data(hcan);
}
void UART_IT(UART_HandleTypeDef *huart)
{
    if (__HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE) && __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
    {
        __HAL_UART_CLEAR_IDLEFLAG(huart);

        if (huart->Instance == USART6)
        { // 波特率230400
            HAL_UART_DMAStop(huart);
            STP_23L_DataProcess(STP6_Data, &robot_climb.sensor_front);
            HAL_UART_Receive_DMA(&huart6, STP6_Data, sizeof(STP6_Data));
        }
        if (huart->Instance == USART2)
        { // 波特率230400
            HAL_UART_DMAStop(huart);
            STP_23L_DataProcess(STP2_Data, &robot_climb.sensor_rear);
            HAL_UART_Receive_DMA(&huart2, STP2_Data, sizeof(STP2_Data));
        }
    }
}
void Process_CAN_Motor_Data(CAN_HandleTypeDef *hcan)
{
    uint8_t buf[8];
    uint32_t ID = CAN_Receive_DataFrame(hcan, buf);
    if (ID >= 0x201 && ID <= 0x204)
    {
        uint8_t index = ID - 0x201;
        if (hcan->Instance == CAN1)
        {
            Wheel_Recv(&wheelArray.wheels[index], hcan, ID, buf);
        }
        else if (hcan->Instance == CAN2)
        {
            Rising_Recv(&Rising.Postion[index], hcan, ID, buf);
        }
    }
}
