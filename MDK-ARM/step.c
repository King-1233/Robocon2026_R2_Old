#include <stdbool.h>
#include "step.h"
#include "Position.h"
void Quintic_SetTrajectory(QuinticParam_t *seg,
                           double p0, double v0, double a0,
                           double pT, double vT, double aT,
                           double duration, uint32_t current_tick)
{
    // 确保最小的时长为0.05秒
    if (duration < 0.05) duration = 0.05;
    
    // 限制目标速度在最大电机速度范围内
    if (vT > M3508_MAX_SPEED_RADS) vT = M3508_MAX_SPEED_RADS;
    if (vT < -M3508_MAX_SPEED_RADS) vT = -M3508_MAX_SPEED_RADS;
    
    double T = duration;
    double T2 = T * T;
    double T3 = T2 * T;
    double T4 = T3 * T;
    double T5 = T4 * T;

    seg->T = duration;
    seg->start_pos = p0;
    seg->target_pos = pT;
    seg->start_time_ms = current_tick;
    seg->is_running = 1;

    // 计算五次多项式的系数
    seg->a = p0;
    seg->b = v0;
    seg->c = 0.5 * a0;
    seg->d = (10 * (pT - p0) - (6 * v0 + 4 * vT) * T - (1.5 * a0 - 0.5 * aT) * T2) / T3;
    seg->e = (-15 * (pT - p0) + (8 * v0 + 7 * vT) * T + (1.5 * a0 - aT) * T2) / T4;
    seg->f = (6 * (pT - p0) - (3 * v0 + 3 * vT) * T - (0.5 * a0 - 0.5 * aT) * T2) / T5;
}
double Quintic_GetPos(QuinticParam_t* seg, uint32_t current_tick)
{
    if (!seg->is_running) return seg->target_pos;

    // 计算相对起始时间（秒）
    double t = (double)(current_tick - seg->start_time_ms) / 1000.0;

    // 如果超出了规划的时长，停止运动并返回目标位置
    if (t >= seg->T) {
        seg->is_running = 0;
        return seg->target_pos;  // 返回目标位置
    }

    // 使用五次多项式公式计算当前位置
    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;
    double t5 = t4 * t;

    return seg->a + seg->b * t + seg->c * t2 + seg->d * t3 + seg->e * t4 + seg->f * t5;
}

double Quintic_GetVel(QuinticParam_t* seg, uint32_t current_tick)
{
    if (!seg->is_running) return 0.0;

    // 计算相对起始时间（秒）
    double t = (double)(current_tick - seg->start_time_ms) / 1000.0;

    // 如果超出了规划的时长，停止运动并返回0速度
    if (t >= seg->T) return 0.0;

    // 使用五次多项式公式计算速度
    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;

    return seg->b + 2.0 * seg->c * t + 3.0 * seg->d * t2 + 4.0 * seg->e * t3 + 5.0 * seg->f * t4;
}
/**
 * @brief 根据当前系统时间计算目标加速度
 * @param seg 指向规划器结构体的指针
 * @param current_tick 当前系统时间 (ms)
 * @return 当前瞬时加速度 (单位: mm/s^2)
 */
double Quintic_GetAcc(QuinticParam_t* seg, uint32_t current_tick)
{
    if (!seg->is_running) return 0.0;

    // 计算相对起始时间（秒）
    double t = (double)(current_tick - seg->start_time_ms) / 1000.0;

    // 如果超出了规划的时长，停止运动并返回0加速度
    if (t >= seg->T) return 0.0;

    // 使用五次多项式公式计算加速度
    double t2 = t * t;
    double t3 = t2 * t;

    return 2.0 * seg->c + 6.0 * seg->d * t + 12.0 * seg->e * t2 + 20.0 * seg->f * t3;
}
/**
 * @brief 将电机编码器端（屁股）的角度转换为实际位移
 * @param motor_angle 电机屁股转过的角度（单位：度）
 * @return 实际位移（单位：mm）
 */
float motor_angle_to_distance(float motor_angle)
{
    // 1. 将电机屁股的角度转换为电机头（输出轴/齿轮）的角度
    // 减速比 GEAR_REDUCTION_RATIO 通常是 19 (M3508电机)
    // 编码器分辨率 ENCODER_RESOLUTION 如果你在上个函数里是 360，这里也要一致
    float gear_angle = motor_angle / (GEAR_REDUCTION_RATIO * ENCODER_RESOLUTION);

    // 2. 计算齿轮的周长 (C = π * d)
    float gear_circumference = M_PI * GEAR_DIAMETER;

    // 3. 计算位移：齿轮转动的圈数 * 周长
    // 注意：上个函数中 gear_angle 实际上代表的是“圈数” (distance / 周长)
    // 所以这里直接相乘即可还原
    float distance = gear_angle * gear_circumference;

    return distance; // 返回位移，单位：mm
}
/**
 * @brief 将线速度(mm/s)转换为电机转速(RPM)
 * @param velocity_mm_s 规划器输出的瞬时线速度
 * @return 电机转子转速 (RPM)
 */
float velocity_to_rpm(float velocity_mm_s)
{
    // 1. 直接复用你已有的位置转角度逻辑
    // 这里的 motor_speed_deg_s 单位是：度/秒
    float motor_speed_deg_s = distance_to_motor_angle(velocity_mm_s);

    // 2. 将 度/秒 转换为 RPM
    // (motor_speed_deg_s / 360) 得到每秒转数 (rps)
    // 再乘以 60 得到每分钟转数 (RPM)
    float motor_rpm = (motor_speed_deg_s / 360.0f) * 60.0f;

    return motor_rpm;
}
float rpm_to_velocity_mm_s(float rpm) {
    // 1. RPM 转每秒角度 (deg/s)
    float deg_per_s = (rpm / 60.0f) * 360.0f;
    // 2. 利用位置转换函数的逆逻辑：角度 / (减速比 * 分辨率) * 周长
    // 这里我们可以直接调用你写的反求位移函数（逻辑是一样的）
    return motor_angle_to_distance(deg_per_s);
}