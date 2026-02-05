#ifndef __MECANUM_H
#define __MECANUM_H
#include "Task_Init.h"
#define M_PI 3.14159265358979323846f
#define M3508_REDUCTION_RATIO 19.1919f           // 3508精确减速比
#define RPM_TO_RAD_PER_SEC (2.0f * M_PI / 60.0f) // 转速单位从RPM(转每分钟)转换为 rad/s(弧度每秒)
// 顺时针命名轮子
typedef struct
{
    float w1; // 左前轮转速 RPM
    float w2; // 右前轮转速 RPM
    float w3; // 右后轮转速 RPM
    float w4; // 左后轮转速 RPM
} Wheel_Speed_t;
typedef struct
{
    double vx;    // world x (m), 右为正
    double vy;    // world y (m), 前为正
    double omega; // 逆时针为正
} Speed_t;
typedef struct
{
    float wheel_radius; // 轮子半径 (R)
    float body_len_x;   // 车体中心到轮轴的x轴距离 (Lx)
    float body_len_y;   // 车体中心到轮轴的y轴距离 (Ly)
    float L;            // 计算常数 L = Lx + Ly (用于运动学解析)

    Wheel_Speed_t wheel_speeds; // 四轮转速
    Speed_t chassis_speed;      // 底盘速度
} Chassis_Physical_Config_t;

/**
 *@brief 初始化车体参数
 *@param config 指向 Chassis_Physical_Config_t 结构体的指针
 *@param R 轮子半径
 *@param Lx 车体长度方向距离
 *@param Ly 车体宽度方向距离
 */
void Mecanum_Init(Chassis_Physical_Config_t *config, float R, float Lx, float Ly);
/**
 *@brief 逆运动学：输入底盘速度 vx, vy, omega，输出四轮转速 RPM
 *@param config 指向 Chassis_Physical_Config_t 结构体的指针
 *@param vx 底盘在x方向的速度 (m/s)
 *@param vy 底盘在y方向的速度 (m/s)
 *@param omega 底盘的角速度 (rad/s)
 *@return Wheel_Speed_t 结构体，包含四个轮子的转速 (RPM)
 */
Wheel_Speed_t Mecanum_Inverse_O_Motor(Chassis_Physical_Config_t *config, float vx, float vy, float omega); // 运动学逆解
/**
 *@brief 根据转速跟新里程计
 *@param config 指向 Chassis_Physical_Config_t 结构体的指针
 *@param w1_rpm 左前轮转速 RPM
 *@param w2_rpm 右前轮转速 RPM
 *@param w3_rpm 右后轮转速 RPM
 *@param w4_rpm 左后轮转速 RPM
 */
void Odometry_UpdateFromRPMs(Chassis_Physical_Config_t *config, double w1_rpm, double w2_rpm,
                             double w3_rpm, double w4_rpm);

extern Chassis_Physical_Config_t chassis_config;
#endif
