#ifndef __VMC_H__
#define __VMC_H__

#ifdef __cplusplus
extern "C"
{
#endif
    // 定义 VMC控制器对象
    typedef struct
    {
        double kp;        // 刚度系数 (位置增益)
        double kd;        // 阻尼系数 (速度增益)
        double max_force; // 输出力/力矩限幅
    } VMC_t;

    /**
     * @brief 初始化 VMC 控制器
     * @param vmc        控制器结构体指针
     * @param kp         刚度系数
     * @param kd         阻尼系数
     * @param max_force  最大输出力限幅
     */
    void VMC_Init(VMC_t *vmc, double kp, double kd, double max_force);

    /**
     * @brief 计算 VMC 输出力 (纯 PD 控制 + 前馈)
     * 公式: F = Kp * (Pos_des - Pos_cur) + Kd * (Vel_des - Vel_cur) + Force_ff
     * * @param vmc        控制器结构体指针
     * @param exp_pos    期望位置 (Target Position)
     * @param cur_pos    当前/实际位置 (Actual Position)
     * @param exp_vel    期望速度 (Target Velocity)
     * @param cur_vel    当前/实际速度 (Actual Velocity)
     * @param exp_force  期望前馈力 (Feedforward Force)
     * @return double    计算出的目标力/力矩
     */
    double VMC_Calculate(VMC_t *vmc,
                         double exp_pos, double cur_pos,
                         double exp_vel, double cur_vel,
                         double exp_force);

    /* 更新 VMC 输出力矩 */
    void Update_VMCTorque(void);
static double clamp_val(double value, double min, double max);
#ifdef __cplusplus
}
#endif

#endif 
