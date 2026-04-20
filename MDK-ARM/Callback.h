#ifndef __CALLBACK_H_
#define __CALLBACK_H_

#include "can.h"
#include "Task_Init.h"
#include "CANDrive.h"
#include "RMLibHead.h" 
#include "Mychassis.h"
#include "FreeRTOS.h"
#include "task.h"
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);//CANFifo0回调函数
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan);//CANFifo1回调函数
void UART_IT(UART_HandleTypeDef *huart);//串口接收中断
void Process_CAN_Motor_Data(CAN_HandleTypeDef *hcan);// 处理CAN电机数据
void USB_CDC_callback(uint8_t *src,uint16_t size);
#endif
