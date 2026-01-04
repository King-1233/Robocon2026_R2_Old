#include "mecanum.h"
#include <math.h>
#include "chassis.h"
#include "pid.h"
#include "Mychassis.h"
static float wheel_R;  // 轮子半径
static float wheel_Lx; // 车体x轴长度(m)
static float wheel_Ly; // 车体y轴长度(m)
Wheel_Speed_t wheel_speed;
void Mecanum_Init(float R, float Lx, float Ly)
{
    wheel_R = R;
    wheel_Lx = Lx;
    wheel_Ly = Ly;
}
double hypotenuse(float a, float b)//
{
    return sqrt(a * a + b * b);
}
Wheel_Speed_t Mecanum_Inverse_O_Motor(float vx, float vy, float omega)//运动学逆解
{
    Wheel_Speed_t w;
    float L = wheel_Lx+wheel_Ly; // 轮子到车体中心的距离
    /* 计算每轮角速度 */
//float w1_rad = (vy + vx + L * omega) / wheel_R;
//float w2_rad = (vy  - vx + L * omega) / wheel_R;
//float w3_rad = (-vy - vx+ L * omega) / wheel_R;
//float w4_rad = (-vy +vx+ L * omega) / wheel_R;
	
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
float normalize_angle(float a)//角度限制
{

    while (a > M_PI)
        a -= 2.0f * M_PI;
    while (a <= -M_PI)
        a += 2.0f * M_PI;
    return a;
}
//void Odometry_UpdateFromRPMs(Pose_t *pose, double w1_rpm, double w2_rpm, double w3_rpm, double w4_rpm, double dt) // 根据转速跟新里程计
//{
//    // 1) RPM -> rad/s
//    float32_t w1 = (float32_t)(w1_rpm * RPM_TO_RAD_PER_SEC);
//    float32_t w2 = (float32_t)(w2_rpm * RPM_TO_RAD_PER_SEC);
//    float32_t w3 = (float32_t)(w3_rpm * RPM_TO_RAD_PER_SEC);
//    float32_t w4 = (float32_t)(w4_rpm * RPM_TO_RAD_PER_SEC);

//    // 2) 计算底盘速度
//    float32_t R4 = (float32_t)wheel_R / 4.0f;
//    float32_t vx = R4 * (w2 + w1 - w3 - w4);
//    float32_t vy = R4 * (w1 - w2 - w3 + w4);
//    float32_t L = (float32_t)hypotenuse(wheel_Lx, wheel_Ly);
//    float32_t omega = (float32_t)(wheel_R / (4.0f * L)) * (+w1 + w2 + w3 + w4);

//    // 3) 微分量
//    float32_t dx_b, dy_b;

//    if (fabsf(omega) < 1e-8f)
//    {
//        dx_b = vx * dt;
//        dy_b = vy * dt;
//    }
//    else // 旋转对位移的影响
//    {
//        float32_t wd = omega * dt;
//        float32_t sin_wd = arm_sin_f32(wd);
//        float32_t cos_wd = arm_cos_f32(wd);

//        dx_b = (vx * sin_wd + vy * (1.0f - cos_wd)) / omega;
//        dy_b = (-vx * (1.0f - cos_wd) + vy * sin_wd) / omega;
//    }
//    dx_b = Kalman1D_Update(&kf_dx, dx_b);
//    dy_b = Kalman1D_Update(&kf_dy, dy_b);

//    // 4)旋转矩阵
//    float32_t cos_th = arm_cos_f32(JY61.Angle.Yaw);
//    float32_t sin_th = arm_sin_f32(JY61.Angle.Yaw);

//    float32_t dx = cos_th * dx_b - sin_th * dy_b;
//    float32_t dy = sin_th * dx_b + cos_th * dy_b;

//    float x_measured = pose->x + dx; //
//    float y_measured = pose->y + dy;
//    pose->x = Kalman1D_Update(&kf_x, x_measured);
//    pose->y = Kalman1D_Update(&kf_y, y_measured);
//    x = pose->x * 1000;
//    y = pose->y * 1000;
//    pose->theta = omega * dt;

//    pose->theta = normalize_angle((float)pose->theta);
//}

