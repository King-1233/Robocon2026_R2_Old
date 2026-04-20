#include "Chassis_Control.h"
#include "Mychassis.h"
#include "Conversion.h"
#include "step.h"
void Enter_State_Handler(RobotMode_t *mode)
{
    switch (*mode)
    {
    case MODE_IDLE:
        break;
    case MODE_WALK:
        mode_walk_init();
		
        break;
    case MODE_CLIMB_UP:
        mode_climb_init();
		
        break;
    case MODE_CLIMB_DOWN:

        break;
    case MODE_TEST_ANGLE:
        mode_climb_init();
        break;
    default:
        break;
    }
}
void mode_walk_init() // 正常状态初始化，后两轮为VMC模式
{
	Rising.Postion[0].pos_offset=-10079.0f;
	Rising.Postion[1].pos_offset=10079.0f;
    for (int i = 0; i < 4; i++)
    {
        if (i < 2) // 前轮
        {
            PID_Init(&Rising.Postion[i].Postion_PID, 0.05f, 0.0f, 0.0f, 8000.0f, 16384.0f);
            PID_Init(&Rising.Postion[i].Speed_PID, 20.0f, 0.15f, 0.0f, 8000.0f, 16384.0f);
        }
        else // 后轮
        {
            PID_Init(&Rising.Postion[i].Postion_PID, 0.05f, 0.0f, 0.0f, 8000.0f, 16384.0f);
            PID_Init(&Rising.Postion[i].Speed_PID, 5.0f, 0.0f, 0.0f, 8000.0f, 16384.0f);
        }
        Back.kp_base = 0.0001f;
        Back.kp_diff = 0.0001f;
    }
}
void mode_climb_init() // 攀爬状态初始化,正常双轮同步
{
	Rising.Postion[0].pos_offset=0;
	Rising.Postion[1].pos_offset=0;
    for (int i = 2; i < 4; i++)
    {
        PID_Init(&Rising.Postion[i].Postion_PID, 0.05f, 0.0f, 0.0f, 8000.0f, 16384.0f);
        PID_Init(&Rising.Postion[i].Speed_PID, 20.0f, 0.15f, 0.0f, 8000.0f, 16384.0f);
    }
    Back.kp_base = 0.05f;
    Back.kp_diff = 0.25f;
}
void mode_walk_vmc_task()
{
}
/**
 * @brief 更新底盘电机输出
 * @param cfg 指向底盘物理参数结构体的指针
 * @param cmd 指向速度命令结构体的指针
 * @param wheels 指向轮子数组结构体的指针
 * // 更新底盘电机输出
 */
void Chassis_Update_Control(Chassis_Physical_Config_t *cfg, Speed_Cmd_t *cmd, WheelArray_t *wheels)
{

    cfg->wheel_speeds = Mecanum_Inverse_O_Motor(cfg, cmd->Vx, cmd->Vy, cmd->Omega);
    float target_speeds[4] = {
        cfg->wheel_speeds.w1,
        cfg->wheel_speeds.w2,
        cfg->wheel_speeds.w3,
        cfg->wheel_speeds.w4};
    for (int i = 0; i < 4; i++)
    {
        float measure_speed = wheels->wheels[i].motor_wheel_3508.Speed;
        float target_speed = target_speeds[i];
        PID_Control(measure_speed, target_speed, &wheels->wheels[i].wheel_PID);
    }
}
/**
 * @brief 电机同步控制函数
 * @param outputs 输出速度数组指针
 * @param motors 指向电机位置控制结构体的指针
 * @param gains_front 前轮同步增益
 * @param gains_back 后轮同步增益
 * @param expect_pos_front 期望前轮位置
 * @param expect_pos_back 期望后轮位置
 * @param state 同步状态
 * // 电机同步控制函数
 */
void Control_MotorSync_Optimized(float outputs[4],
                                 PostionArray_t *motors,
                                 SyncGain_t gains_front,
                                 SyncGain_t gains_back,
                                 float expect_pos_front,
                                 float expect_pos_back,
                                 SyncState_t state)
{
    const float dir_factors[4] = {1.0f, -1.0f, 1.0f, -1.0f};
    int num_groups = (state == SYNC_MODE_4_WHEELS) ? 1 : 2;

    for (int g = 0; g < num_groups; g++)
    {
        int start_idx = (state == SYNC_MODE_4_WHEELS) ? 0 : g * 2;
        int end_idx = (state == SYNC_MODE_4_WHEELS) ? 3 : g * 2 + 1;
        float target = (start_idx == 0) ? expect_pos_front : expect_pos_back;
        SyncGain_t current_gain = (start_idx == 0) ? gains_front : gains_back;
        float sum_angle = 0.0f;
        int active_count = 0;
        for (int i = start_idx; i <= end_idx; i++)
        {
            sum_angle += motors->Postion[i].actual_pos * dir_factors[i];
            active_count++;
        }
        if (active_count <= 0)
            continue;
        float avg_angle = sum_angle / (float)active_count;
        float base_speed = (target - avg_angle) * current_gain.kp_base;
        for (int i = start_idx; i <= end_idx; i++)
        {
            float logic_angle = motors->Postion[i].actual_pos * dir_factors[i];
            float diff_speed = (target - logic_angle) * current_gain.kp_diff;

            float final_vel = (base_speed + diff_speed) * dir_factors[i];

            // 限幅处理
            if (final_vel > MAX_TARGET_VEL)
                final_vel = MAX_TARGET_VEL;
            if (final_vel < MIN_TARGET_VEL)
                final_vel = MIN_TARGET_VEL;

            outputs[i] = final_vel;
        } 
    }
}
/**
 * @brief 更新底盘电机输出
 * @param planner 指向五次多项式轨迹规划器结构体的指针
 * @param motor_idx 电机索引 (0-3)
 * @param target_pos 目标位置 (mm)
 * @param duration 运动总时长 (秒)
 * @param now 当前系统时间 (ms)
 * // 更新电机轨迹规划器
 */
void UpdateMotorTrajectory(QuinticParam_t *planner, int motor_idx, float target_pos, float duration, float now)
{
    float current_p = motor_angle_to_distance(Rising.Postion[motor_idx].actual_pos);         // 当前电机位置转换为位移(m)
    float current_v = rpm_to_velocity_m_s(Rising.Postion[motor_idx].motor_wheel_3508.Speed); // 当前电机速度转换为线速度(m/s)
    Quintic_SetTrajectory(planner, current_p, current_v, 0, target_pos, 0, 0, duration, now);
}
