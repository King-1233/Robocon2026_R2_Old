#include "Conversion.h"
float distance_to_motor_angle(float distance) // 位移转换为电机角度,传入单位mm,返回电机屁股编码值
{
    float gear_circumference = M_PI * GEAR_DIAMETER;                           // 1. 计算齿轮的周长单位：mm
    float rotations = distance / gear_circumference;                           // 2. 计算齿轮转动的圈数
    float motor_angle = rotations * GEAR_REDUCTION_RATIO * ENCODER_RESOLUTION; // 3. 计算电机编码器单位
    return motor_angle;
}
float motor_angle_to_distance(float motor_angle) // 电机角度转换为位移,传入单位度,返回位移单位m
{
    float rotations = motor_angle / (GEAR_REDUCTION_RATIO * ENCODER_RESOLUTION); // 1. 计算齿轮转动的圈数
    float gear_circumference = M_PI * GEAR_DIAMETER;                             // 2. 计算齿轮的周长单位：mm
    float distance = rotations * gear_circumference * 0.001f;                    // 3. 计算位移单位:m
    return distance;                                                             // 返回位移，单位：m
}
/**
 * @brief 将线速度(m/s)转换为电机转速(RPM)
 * @param velocity_m_s 规划器输出的瞬时线速度
 * @return 电机转子转速 (RPM)
 */
float velocity_to_rpm(float velocity_m_s)
{
  float gear_circumference_m = (M_PI * GEAR_DIAMETER) * 0.001f; // 齿轮周长，单位：米
  float output_rps = velocity_m_s / gear_circumference_m;
  float motor_rps = output_rps * GEAR_REDUCTION_RATIO;          // 电机转速，单位：转/秒
    float velocity_rpm = motor_rps * 60.0f;                        // 转换为转/分钟 (RPM)
  return velocity_rpm;
}
float rpm_to_velocity_m_s(float rpm)// 电机转速转换为线速度,传入单位RPM,返回线速度单位m/s
{
	float output_rps = (rpm / 60.0f) / GEAR_REDUCTION_RATIO;
  float gear_circumference_m = (M_PI * GEAR_DIAMETER) * 0.001f;
	return output_rps * gear_circumference_m;
}
