#include "mecanum.h"
#include <math.h>
#include "chassis.h"
#include "pid.h"
#include "Mychassis.h"
float wheel_R;  // 轮子半径
float wheel_Lx; // 车体x轴长度(m)
float wheel_Ly; // 车体y轴长度(m)
Wheel_Speed_t wheel_speed;
Wheel_Speed_t Mecanum_Inverse_O_Motor(float vx, float vy, float omega)//运动学逆解
{
    Wheel_Speed_t w;
    float L = wheel_Lx+wheel_Ly; // 轮子到车体中心的距离
    /* 计算每轮角速度 */	
	float w1_rad = (vx + vy + L * omega) / wheel_R;   // FR
	float w2_rad = (vx - vy + L * omega) / wheel_R;   // FL
	float w3_rad =(-vx - vy + L * omega) / wheel_R;   // BL
	float w4_rad =(-vx + vy + L * omega) / wheel_R;   // BR
    /* 角速度转换为转速 */
    float rad2rpm = 60.0f / (2.0f * M_PI);
    w.w1 = w1_rad * rad2rpm; // 左前轮转速
    w.w2 = w2_rad * rad2rpm; // 右前轮转速
    w.w3 = w3_rad * rad2rpm; // 右后轮转速
    w.w4 = w4_rad * rad2rpm; // 左后轮转速
    return w;
}
void Mecanum_Init(float R, float Lx, float Ly)//初始化车辆参数
{
    wheel_R = R;
    wheel_Lx = Lx;
    wheel_Ly = Ly;
}
float normalize_angle(float a)//角度限制
{

    while (a > M_PI)
        a -= 2.0f * M_PI;
    while (a <= -M_PI)
        a += 2.0f * M_PI;
    return a;
}
double hypotenuse(float a, float b)//求斜边
{
    return sqrt(a * a + b * b);
}
void Odometry_UpdateFromRPMs(Speed_t *speed, double w1_rpm, double w2_rpm,
                             double w3_rpm, double w4_rpm)
{
    /* 将 RPM 转为 rad/s */
	 Mecanum_Init(0.076f, 0.69573f, 0.584f);
    double w1 = w1_rpm * RPM_TO_RAD_PER_SEC;
    double w2 = w2_rpm * RPM_TO_RAD_PER_SEC;
    double w3 = w3_rpm * RPM_TO_RAD_PER_SEC;
    double w4 = w4_rpm * RPM_TO_RAD_PER_SEC;

    double L = (double)(wheel_Lx + wheel_Ly);
    if (L == 0.0 || wheel_R == 0.0f)
        return;

    /* 正运动学：由四轮角速度计算底盘速度（机器人坐标系） */
     speed->vx = (wheel_R * (w1 + w2 - w3 - w4)) / 4.0;              // 机体系 x 方向速度（右为正）
     speed->vy = (wheel_R * (w1 - w2 - w3 + w4)) / 4.0;              // 机体系 y 方向速度（前为正）
     speed->omega = (wheel_R * (w1 + w2 + w3 + w4)) / (4.0 * L);     // 绕 z 轴角速度（逆时针为正）
}
