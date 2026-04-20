#include "Callback.h"
#include "STP-23L.h"
#include "Mychassis.h"
#include "motorEx.h"
#include "comm.h"
#include "dataFrame.h"
#include "data_poll.h"
#include "comm_stm32_hal_middle.h"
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
void USB_CDC_callback(uint8_t *src,uint16_t size)
{
	 memcpy(myUsbRxData,src,size);
	if(myUsbRxData[0]==0xAB && myUsbRxData[14]==0xBA)
	{
		 memcpy(&pc_control,myUsbRxData,sizeof(PC_Control_t));
	}
}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
	if (huart->Instance == UART4)
	{
		HAL_UART_DMAStop(&huart4);
		Comm_UART_IRQ_Handle(g_comm_handle, &huart4, usart4_dma_buff,size);
		HAL_UARTEx_ReceiveToIdle_DMA(&huart4, usart4_dma_buff,sizeof(usart4_dma_buff));
   		__HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
	}
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4)
    {
        HAL_UART_DMAStop(huart);
        // 重置HAL状态
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        huart->RxState = HAL_UART_STATE_READY;
        huart->gState = HAL_UART_STATE_READY;
        
        // 然后清除错误标志 - 按照STM32F4参考手册要求的顺序
        uint32_t isrflags = READ_REG(huart->Instance->SR);
        
        // 按顺序处理各种错误标志，必须先读SR再读DR来清除错误
        if (isrflags & (USART_SR_ORE | USART_SR_NE | USART_SR_FE)) 
        {
            // 对于ORE、NE、FE错误，需要先读SR再读DR
            volatile uint32_t temp_sr = READ_REG(huart->Instance->SR);
            volatile uint32_t temp_dr = READ_REG(huart->Instance->DR); // 这个读取会清除ORE、NE、FE        

        if (isrflags & USART_SR_PE)
        {
            volatile uint32_t temp_sr = READ_REG(huart->Instance->SR);
        }
        
    }
      Comm_UART_IRQ_Handle(g_comm_handle, &huart4, usart4_dma_buff, 0);
      HAL_UARTEx_ReceiveToIdle_DMA(&huart4, usart4_dma_buff,sizeof(usart4_dma_buff));
      __HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
    }
}	
	
	
	
	