#ifndef __CHASSIS_CONTROL_H_
#define __CHASSIS_CONTROL_H_

#include "Mychassis.h"
#include "mecanum.h"
#include "pid.h"
void Enter_State_Handler(RobotMode_t *mode);         // 进入状态处理函数
void mode_walk_init(void);                                // 正常状态初始化
void mode_climb_init(void);                               // 攀爬状态初始化
void UpdateMotorTrajectory(QuinticParam_t *planner, int motor_idx, float target_pos, float duration, float now); // 更新电机轨迹规划器
void Chassis_Update_Control(Chassis_Physical_Config_t *cfg, Speed_Cmd_t *cmd, WheelArray_t *wheels);             // 更新底盘电机输出
void Control_MotorSync_Optimized(float outputs[4],
                                 PostionArray_t *motors, 
                                 SyncGain_t gains_front,
                                 SyncGain_t gains_back,
                                 float expect_pos_front,
                                 float expect_pos_back,
                                 SyncState_t state); // 电机同步控制函数

#endif
