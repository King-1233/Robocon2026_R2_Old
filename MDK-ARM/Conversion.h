#ifndef __CONVERSION_H_
#define __CONVERSION_H_

#include "Mychassis.h"

float distance_to_motor_angle(float distance); // 位移转换为电机角度
float motor_angle_to_distance(float motor_angle); // 电机角度转换为位移
float velocity_to_rpm(float velocity_m_s); // 线速度转换为电机转速
float rpm_to_velocity_m_s(float rpm); // 电机转速转换为线速度



#endif
