#include "vmc.h"
#include "Mychassis.h"
/*
@brief 初始化 VMC 控制器
@param vmc        控制器结构体指针
@param kp         刚度系数
@param kd         阻尼系数
@param max_force  最大前馈力限幅
 */
void VMC_Init(VMC_t *vmc, double kp, double kd, double max_force) // 初始化 VMC 控制器
{
    if (!vmc)
    {
        return;
    }
    vmc->kp = kp;
    vmc->kd = kd;
    // 确保限幅值为正数，方便后续计算
    vmc->max_force = (max_force < 0) ? -max_force : max_force;
}

// 计算函数 (纯 PD + 前馈)
double VMC_Calculate(VMC_t *vmc,
                     double exp_pos, double cur_pos,
                     double exp_vel, double cur_vel,
                     double exp_force)
{
    if (!vmc)
        return 0.0;

    // 1. 计算位置误差 (Error)
    double pos_err = exp_pos - cur_pos;

    // 2. 计算速度误差 (Error Dot)
    double vel_err = exp_vel - cur_vel;

    // 3. 计算输出力 (PD控制律 + 前馈)
    // Formula: F_out = Kp * (Xd - X) + Kd * (Vd - V) + F_ff
    double output_force = (vmc->kp * pos_err) + (vmc->kd * vel_err) + exp_force;

    // 4. 输出限幅 (防止力矩过大保护电机)
    output_force = clamp_val(output_force, -vmc->max_force, vmc->max_force);

    return output_force;
}
// 辅助函数：数值限幅
static double clamp_val(double value, double min, double max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}
