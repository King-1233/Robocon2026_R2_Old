#ifndef __POSITION_H_
#define __POSITION_H_

#include "Mychassis.h"

typedef struct
{
   float acceleration;   // 加速度 m/s^2
   float velocity;       // 速度 m/s
   float displacement;   // 位移 mm
   float time_interval;  // 时间间隔 ms
   double X_motor_angle; // 电机期望角度
} motion_state_t;

typedef struct
{
   float whole_distance; // 总位移 mm
   double X_target;      // 位置目标值 mm
   double V_target;      // 速度目标值 m/s
   float time_s;         // 当前时间 ms
   float max_velocity;   // 最大速度 m/s
   float total_time;     // 总规划时间 ms
   float K;              // 前馈系数
   float X_motor_angle;
   motion_state_t acceleration_phase; // 加速阶段
   motion_state_t deceleration_phase; // 减速阶段
} pos_v_planning_t;

extern pos_v_planning_t Pos_V_200_first;  // 位置速度规划结构体
extern pos_v_planning_t Pos_V_200_second; // 位置速度规划结构体

float distance_to_motor_angle(float distance);                                                           // 把高度转换成电机角度
void Displacement_VelocityPlanning_Curve_Return(pos_v_planning_t *Pos_V, float start_pos, float time_s); // 位置速度规划曲线（返回）
void Displacement_VelocityPlanning_Curve(pos_v_planning_t *Pos_V, float whole_distance, float time_s);   // 位置速度规划曲线
void Rest_Pos_V(pos_v_planning_t *Pos_V);                                                                // 重置位置速度规划结构体
float V_to_RPM(float V);                                                                                 // 速度转换成RPM
float clampf_float(float v, float lo, float hi);
void init_trajectory(pos_v_planning_t *Pos_V, float First_acceleration, float Second_acceleration, float whole_distance, float k); // 初始化轨迹生成器
void update_trajectory(pos_v_planning_t *Pos_V);                                                                                   // 更新轨迹
void update_trajectory_return(pos_v_planning_t *Pos_V);                                                                            // 更新轨迹（返回）
#endif
