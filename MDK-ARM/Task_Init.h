#ifndef _TASK_INIT_H__
#define _TASK_INIT_H__

#include "freertos.h"
#include "CANDrive.h"
#include "usart.h"
#include "Mychassis.h"

void Task_Init(void);	//初始化任务
void Motor_Init(void);	//初始化电机
void front_up_Init(void);
void CAN_SEND(void);


#endif
