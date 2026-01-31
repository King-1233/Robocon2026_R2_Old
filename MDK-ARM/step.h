#ifndef STEP_1D_H
#define STEP_1D_H

#include <stdbool.h>
#include <stdint.h>
#define M3508_MAX_SPEED_RADS 50.47f // 482 rpm 转换为 rad/s
#define M3508_MAX_ACCEL_RADS2 500.0f // 根据堵转扭矩估算的经验加速度上限
/**
 * @brief 五次多项式参数结构体
 */
typedef struct {
    double a, b, c, d, e, f; // 多项式系数
    double T;                // 规划总时长 (s)
    double start_pos;        // 起始位置
    double target_pos;       // 目标位置
    uint32_t start_time_ms;  // 记录开始时的系统滴答值 (ms)
    uint8_t is_running;      // 规划运行标志位
} QuinticParam_t;
/**
 * @brief 初始化/重置五次多项式规划器
 * @param seg 指向结构体的指针
 * @param p0, v0, a0 起始位置、速度、加速度
 * @param pT, vT, aT 目标位置、速度、加速度
 * @param duration 动作总时长 (秒)
 * @param current_tick 当前系统时间 (ms)
 */
void Quintic_SetTrajectory(QuinticParam_t* seg, 
                           double p0, double v0, double a0, 
                           double pT, double vT, double aT, 
                           double duration, uint32_t current_tick);
/**
 * @brief 根据当前系统时间计算目标位置
 * @param seg 指向结构体的指针
 * @param current_tick 当前系统时间 (ms)
 * @return 当前应该到达的瞬时位置
 */
double Quintic_GetPos(QuinticParam_t* seg, uint32_t current_tick);
/**
 * @brief 根据当前系统时间计算目标速度
 * @param seg 指向结构体的指针
 * @param current_tick 当前系统时间 (ms)
 * @return 当前应该达到的瞬时速度
 */
double Quintic_GetVel(QuinticParam_t* seg, uint32_t current_tick);
/**
 * @brief 根据电机角度计算距离值
 * @param motor_angle 电机角度值
 * @return 对应的距离值
 */
double Quintic_GetAcc(QuinticParam_t* seg, uint32_t current_tick);
/**
 * @brief 根据当前系统时间计算目标加速度
 * @param seg 指向规划器结构体的指针
 * @param current_tick 当前系统时间 (ms)
 * @return 当前瞬时加速度 (单位: mm/s^2)
 */
float motor_angle_to_distance(float motor_angle);
float velocity_to_rpm(float velocity_mm_s);
float rpm_to_velocity_mm_s(float rpm) ;
#endif
