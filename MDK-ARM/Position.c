#include "Position.h"
#include "math.h"
pos_v_planning_t Pos_V_200_first;  // 位置速度规划结构体
pos_v_planning_t Pos_V_200_second; // 位置速度规划结构体

// 初始化轨迹生成器
void init_trajectory(pos_v_planning_t *Pos_V, float First_acceleration, float Second_acceleration, float whole_distance, float k)
{
    Pos_V->time_s = 0.0f;                                         // 初始化时间
    Pos_V->acceleration_phase.acceleration = First_acceleration;  // 第一段加速加速度
    Pos_V->deceleration_phase.acceleration = Second_acceleration; // 第二段减速加速度
    Pos_V->whole_distance = whole_distance;                       // 总位移
    Pos_V->max_velocity = 3.0f;                                   // 最大速度
    Pos_V->total_time = 0.0f;                                     // 总规划时间
    Pos_V->X_motor_angle = 0.0f;                                  // 初始化电机期望角度
    Pos_V->K = 1.0f;
}
void Displacement_VelocityPlanning_Curve(pos_v_planning_t *Pos_V, float whole_distance, float time_s) // 位置速度规划曲线
{
    Pos_V->whole_distance = whole_distance;                                                                                                                                               // 总位移mm
    Pos_V->time_s = time_s;                                                                                                                                                               // 当前时间ms
    float t = time_s / 1000.0f;                                                                                                                                                           // 时间转换为秒
    Pos_V->acceleration_phase.displacement = Pos_V->deceleration_phase.acceleration / (Pos_V->deceleration_phase.acceleration - Pos_V->acceleration_phase.acceleration) * whole_distance; // 加速阶段位移
    Pos_V->deceleration_phase.displacement = whole_distance - Pos_V->acceleration_phase.displacement;                                                                                     // 减速阶段位移

    float boundary_line = Pos_V->acceleration_phase.displacement; // 计算加速阶段的位移边界

    Pos_V->acceleration_phase.time_interval = 1000 * sqrt((2 * Pos_V->deceleration_phase.acceleration * whole_distance / 1000) / (Pos_V->acceleration_phase.acceleration * (Pos_V->deceleration_phase.acceleration - Pos_V->acceleration_phase.acceleration))); // 计算加速阶段的时间
    Pos_V->deceleration_phase.time_interval = 1000 * sqrt((2 * Pos_V->acceleration_phase.acceleration * whole_distance / 1000) / (Pos_V->deceleration_phase.acceleration * (Pos_V->deceleration_phase.acceleration - Pos_V->acceleration_phase.acceleration))); // 计算减速阶段的时间

    Pos_V->total_time = Pos_V->acceleration_phase.time_interval + Pos_V->deceleration_phase.time_interval; // 总规划时间

    float t_boundary = Pos_V->acceleration_phase.time_interval;                    // 计算加速阶段的时间
    float V_boundary = Pos_V->acceleration_phase.acceleration * t_boundary / 1000; // 计算加速阶段结束时的速度
    if (time_s <= Pos_V->acceleration_phase.time_interval)
    {
        Pos_V->X_target = 1000 * (0.5f * Pos_V->acceleration_phase.acceleration * (t) * (t));
        Pos_V->V_target = Pos_V->acceleration_phase.acceleration * (t);
    }
    else if (time_s > Pos_V->acceleration_phase.time_interval && time_s < Pos_V->total_time)
    {
        float dt = t - t_boundary / 1000;
        Pos_V->X_target = boundary_line + 1000 * (V_boundary * dt + 0.5f * Pos_V->deceleration_phase.acceleration * dt * dt);
        Pos_V->V_target = V_boundary + Pos_V->deceleration_phase.acceleration * dt;
    }
    else
    {
        Pos_V->X_target = whole_distance;
        Pos_V->V_target = 0.0f;
    }
    float motor_angle = distance_to_motor_angle(Pos_V->X_target);
    Pos_V->X_motor_angle = motor_angle;
}
// 新增参数：start_pos (起始高度，例如 200.0f)
void Displacement_VelocityPlanning_Curve_Return(pos_v_planning_t *Pos_V, float start_pos, float time_s) // 位置速度规划曲线（返回）
{
    // 我们要移动的总距离是当前位置到0的距离 (即 start_pos)
    // 为了利用之前的物理公式，我们先计算这一段"行程"的绝对值
    float travel_distance = start_pos;

    Pos_V->whole_distance = travel_distance;
    Pos_V->time_s = time_s;
    float t = time_s / 1000.0f; // 时间转换为秒
    // 计算加速/减速阶段的位移比例
    Pos_V->acceleration_phase.displacement = Pos_V->deceleration_phase.acceleration / (Pos_V->deceleration_phase.acceleration - Pos_V->acceleration_phase.acceleration) * travel_distance;
    Pos_V->deceleration_phase.displacement = travel_distance - Pos_V->acceleration_phase.displacement;

    float boundary_line = Pos_V->acceleration_phase.displacement;

    // 计算时间间隔
    Pos_V->acceleration_phase.time_interval = 1000 * sqrt((2 * Pos_V->deceleration_phase.acceleration * travel_distance / 1000) / (Pos_V->acceleration_phase.acceleration * (Pos_V->deceleration_phase.acceleration - Pos_V->acceleration_phase.acceleration)));
    Pos_V->deceleration_phase.time_interval = 1000 * sqrt((2 * Pos_V->acceleration_phase.acceleration * travel_distance / 1000) / (Pos_V->deceleration_phase.acceleration * (Pos_V->deceleration_phase.acceleration - Pos_V->acceleration_phase.acceleration)));

    Pos_V->total_time = Pos_V->acceleration_phase.time_interval + Pos_V->deceleration_phase.time_interval;

    float t_boundary = Pos_V->acceleration_phase.time_interval;
    float V_boundary = Pos_V->acceleration_phase.acceleration * t_boundary / 1000;

    // 临时变量，用于存储"相对于起点走过的距离" (即 0 -> 200 的增量)
    float delta_distance = 0.0f;
    float delta_velocity = 0.0f;

    if (time_s <= Pos_V->acceleration_phase.time_interval)
    {
        delta_distance = 1000 * (0.5f * Pos_V->acceleration_phase.acceleration * t * t);
        delta_velocity = Pos_V->acceleration_phase.acceleration * t;
    }
    else if (time_s > Pos_V->acceleration_phase.time_interval && time_s < Pos_V->total_time)
    {
        float dt = t - t_boundary / 1000;
        delta_distance = boundary_line + 1000 * (V_boundary * dt + 0.5f * Pos_V->deceleration_phase.acceleration * dt * dt);
        delta_velocity = V_boundary + Pos_V->deceleration_phase.acceleration * dt;
    }
    else
    {
        delta_distance = travel_distance;
        delta_velocity = 0.0f;
    }
    // 目标位置 = 起始位置(200) - 走过的距离
    Pos_V->X_target = start_pos - delta_distance;

    // 目标速度 = 负的计算速度 (向下运动)
    Pos_V->V_target = -delta_velocity;

    // 计算对应的电机角度
    float motor_angle = distance_to_motor_angle(Pos_V->X_target);
    Pos_V->X_motor_angle = motor_angle;
}
void update_trajectory(pos_v_planning_t *Pos_V) // 更新位置速度规划曲线
{

    Displacement_VelocityPlanning_Curve(Pos_V, Pos_V->whole_distance, Pos_V->time_s);
    if (Pos_V->time_s <= Pos_V->total_time)
    {
        Pos_V->time_s += 1.0f; // 每次迭代增加2毫秒
        if (Pos_V->time_s <= Pos_V->acceleration_phase.time_interval)
        {
            Pos_V->K = 2.0f;
        }
        else if (Pos_V->time_s > Pos_V->acceleration_phase.time_interval && Pos_V->time_s <= Pos_V->total_time)
        {
            Pos_V->K = 0.0f;
        }
    }
}
void update_trajectory_return(pos_v_planning_t *Pos_V) // 更新位置速度规划曲线（返回）
{
    Displacement_VelocityPlanning_Curve_Return(Pos_V, 200, Pos_V->time_s);
    if (Pos_V->time_s <= Pos_V->total_time)
    {
        Pos_V->time_s += 1.0f; // 每次迭代增加2毫秒
        if (Pos_V->time_s <= Pos_V->acceleration_phase.time_interval)
        {
            Pos_V->K = 2.0f;
        }
        else if (Pos_V->time_s > Pos_V->acceleration_phase.time_interval && Pos_V->time_s <= Pos_V->total_time)
        {
            Pos_V->K = 0.0f;
        }
    }
}
void Rest_Pos_V(pos_v_planning_t *Pos_V) // 重置位置速度规划结构体
{

    Pos_V->time_s = 0.0f; // 重置时间
    Pos_V->V_target = 0.0f;
}

float distance_to_motor_angle(float distance) // 位移转换为电机角度
{
    // 计算齿轮的周长,单位mm
    float gear_circumference = M_PI * GEAR_DIAMETER;

    // 计算齿轮转动的角度（单位度）
    float gear_angle = distance / gear_circumference;

    // 由于电机头和电机屁股之间的减速比关系,电机屁股的转动角度是电机头角度的19倍
    float motor_angle = gear_angle * GEAR_REDUCTION_RATIO * ENCODER_RESOLUTION;

    return motor_angle; // 返回电机屁股转动的角度,单位：度
}
/**
 * @brief 将线速度(mm/s)转换为电机转速(RPM)
 * @param velocity_mm_s 规划器输出的瞬时线速度
 * @return 电机转子转速 (RPM)
 */
float V_to_RPM(float V) // 速度转换为电机转速
{
    // 计算齿轮的周长,单位mm
    float gear_circumference = M_PI * GEAR_DIAMETER;

    // 计算线速度 mm/s
    float RPM = (V * 60.0f) / gear_circumference;

    return RPM * 19.2f; // 返回线速度，单位：mm/s
}
float clampf_float(float v, float lo, float hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}
