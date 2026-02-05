#include <math.h>
#include "chassis.h"
#include "pid.h"
#include "Mychassis.h"

#if defined(__has_include)
  #if __has_include("mecanum.h")
    #include "mecanum.h"
  #else
    /* Fallback minimal definitions if mecanum.h (or its dependencies) are not found by IntelliSense */
    typedef struct { float w1; float w2; float w3; float w4; } Wheel_Speed_t;
    typedef struct { float vx; float vy; float omega; } Chassis_Speed_t;
    typedef struct {
        float wheel_radius;
        float body_len_x;
        float body_len_y;
        float L;
        Wheel_Speed_t wheel_speeds;
        Chassis_Speed_t chassis_speed;
    } Chassis_Physical_Config_t;
    #define M3508_REDUCTION_RATIO 1.0f
    #define RPM_TO_RAD_PER_SEC ((2.0f * M_PI) / 60.0f)
  #endif
#else
  /* If __has_include is unavailable, try to include the header and fall back to minimal types */
  #include "mecanum.h"
#endif

Chassis_Physical_Config_t chassis_config;
/**
 * @brief 初始化车辆参数
 * @param config 指向底盘物理参数结构体的指针
 * @param r 轮子半径 (m)
 * @param lx 车体中心到轮轴的x轴距离 (m)
 * @param ly 车体中心到轮轴的y轴距离 (m)
 */
void Mecanum_Init(Chassis_Physical_Config_t *config, float r, float lx, float ly) // 初始化车辆参数
{
    config->wheel_radius = r;
    config->body_len_x = lx;
    config->body_len_y = ly;
    config->L = lx + ly;
}
/**
 * @brief 运动学逆解：根据底盘速度计算四轮转速
 * @param config 指向底盘物理参数结构体的指针
 * @param vx 机体系 x 方向速度 (m/s)，右为正
 * @param vy 机体系 y 方向速度 (m/s)，前为正
 * @param omega 绕 z 轴角速度 (rad/s)，逆时针为正
 * @return 四轮转速结构体，单位为 RPM
 */
Wheel_Speed_t Mecanum_Inverse_O_Motor(Chassis_Physical_Config_t *config, float vx, float vy, float omega) // 运动学逆解
{
    float L = config->L;                                          // 轮子到车体中心的距离                               
    float w1_rad = (vx + vy + L * omega) / config->wheel_radius;  // FL
    float w2_rad = (vx - vy + L * omega) / config->wheel_radius;  // FR
    float w3_rad = (-vx - vy + L * omega) / config->wheel_radius; // BR
    float w4_rad = (-vx + vy + L * omega) / config->wheel_radius; // BL
    /* 角速度转换为转速 */
    float rad2rpm = 60.0f / (2.0f * M_PI);
    config->wheel_speeds.w1 = w1_rad * rad2rpm * M3508_REDUCTION_RATIO; // 左前轮转速
    config->wheel_speeds.w2 = w2_rad * rad2rpm * M3508_REDUCTION_RATIO; // 右前轮转速
    config->wheel_speeds.w3 = w3_rad * rad2rpm * M3508_REDUCTION_RATIO; // 右后轮转速
    config->wheel_speeds.w4 = w4_rad * rad2rpm * M3508_REDUCTION_RATIO; // 左后轮转速
    return config->wheel_speeds;
}
/**
 * @brief 运动学正解：根据四轮转速计算底盘速度
 * @param config 指向底盘物理参数结构体的指针
 * @param w1_rpm 左前轮转速 (RPM)
 * @param w2_rpm 右前轮转速 (RPM)
 * @param w3_rpm 右后轮转速 (RPM)
 * @param w4_rpm 左后轮转速 (RPM)
 */
void Odometry_UpdateFromRPMs(Chassis_Physical_Config_t *config, double w1_rpm, double w2_rpm,
                             double w3_rpm, double w4_rpm)
{
    float w1_wheel_rpm = w1_rpm / M3508_REDUCTION_RATIO;
    float w2_wheel_rpm = w2_rpm / M3508_REDUCTION_RATIO;
    float w3_wheel_rpm = w3_rpm / M3508_REDUCTION_RATIO;
    float w4_wheel_rpm = w4_rpm / M3508_REDUCTION_RATIO;
    /* 将 RPM 转为 rad/s */
    float w1 = w1_wheel_rpm * RPM_TO_RAD_PER_SEC;
    float w2 = w2_wheel_rpm * RPM_TO_RAD_PER_SEC;
    float w3 = w3_wheel_rpm * RPM_TO_RAD_PER_SEC;
    float w4 = w4_wheel_rpm * RPM_TO_RAD_PER_SEC;

    float L = config->L;
    float wheel_R = config->wheel_radius;
    if (L == 0.0f || wheel_R == 0.0f)
        return;

    /* 正运动学：由四轮角速度计算底盘速度（机器人坐标系） */
    config->chassis_speed.vx = (wheel_R * (w1 + w2 - w3 - w4)) / 4.0f;          // 机体系 x 方向速度（右为正）
    config->chassis_speed.vy = (wheel_R * (w1 - w2 - w3 + w4)) / 4.0f;          // 机体系 y 方向速度（前为正）
    config->chassis_speed.omega = (wheel_R * (w1 + w2 + w3 + w4)) / (4.0f * L); // 绕 z 轴角速度（逆时针为正）
}
