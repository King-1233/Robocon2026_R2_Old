#ifndef __CALLBACK_H_
#define __CALLBACK_H_

#include "can.h"
#include "Task_Init.h"
#include "CANDrive.h"
#include "RMLibHead.h"
#include "Mychassis.h"
#include "FreeRTOS.h"
#include "task.h"
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);//CAN»Øµ÷º¯Êý
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void UART_IT(UART_HandleTypeDef *huart);
#endif
