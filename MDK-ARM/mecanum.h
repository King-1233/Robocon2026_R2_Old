#ifndef __MECANUM_H
#define __MECANUM_H
#include "JY61.h"
#include "Task_Init.h"
#define M_PI 3.14159265358979323846f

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
    double vx;     // world x (m), 右为正
    double vy;     // world y (m), 前为正
    double omega; // 逆时针为正
} Speed_t;

/**
*@brief 初始化车体参数
*@param R 轮子半径
*@param Lx 车体长度方向距离
*@param Ly 车体宽度方向距离
 */
void Mecanum_Init(float R, float Lx, float Ly);
/** 
*@brief 三角函数求斜边
*@param ab,分别为两个直角边的长度
*@return 斜边长度
 */
double hypotenuse(float a, float b);
/**  
*@brief 逆运动学：输入底盘速度 vx, vy, omega，输出四轮转速 RPM
*@param vx 底盘在x方向的速度 (m/s)
*@param vy 底盘在y方向的速度 (m/s)
*@param omega 底盘的角速度 (rad/s)
*@return Wheel_Speed_t 结构体，包含四个轮子的转速 (RPM)
 */
Wheel_Speed_t Mecanum_Inverse_O_Motor(float vx, float vy, float omega);
/**  
*@brief 根据转速跟新里程计
*@param pose 传进的坐标系
*@param w1_rpm 左前轮转速 RPM
*@param w2_rpm 右前轮转速 RPM
*@param w3_rpm 右后轮转速 RPM
*@param w4_rpm 左后轮转速 RPM
*@param dt 时间间隔 (秒)
 */
void Odometry_UpdateFromRPMs(Speed_t *speed, double w1_rpm, double w2_rpm,
                             double w3_rpm, double w4_rpm);
                             
float normalize_angle(float a);//把角度钳制在正负pi之间
extern Wheel_Speed_t wheel_speed;
extern float x, y;
extern Speed_t speed;
extern float wheel_Lx,wheel_Ly,wheel_R;
#endif
