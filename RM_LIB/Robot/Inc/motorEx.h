#ifndef __MOTOREX_H__
#define __MOTOREX_H__

#include "motor.h"
#include "Mychassis.h"

uint32_t Wheel_Recv(Wheel_t* wheel, CAN_HandleTypeDef *hcan, uint32_t ID, uint8_t* buf);
uint32_t Rising_Recv(Postion_Contrl_t* wheel, CAN_HandleTypeDef *hcan, uint32_t ID, uint8_t* buf);

#endif
