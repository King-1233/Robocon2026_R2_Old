/**
 * @file    PID.c
 * @author  yao
 * @date    1-May-2020
 * @brief   PID模块
 */

#include "PID.h"
/**
 * @brief 初始化标准位置式PID
 * @param pid       PID2结构体指针
 * @param Kp        比例系数
 * @param Ki        积分系数
 * @param Kd        微分系数
 * @param limit     积分限幅
 * @param out_limit 输出限幅
 */
void PID_Init(PID *pid, float Kp, float Ki, float Kd, float limit, float out_limit)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->limit = limit;
    pid->output_limit = out_limit;

    pid->error_now   = 0.0f;
    pid->error_last  = 0.0f;
    pid->error_inter = 0.0f;
    pid->pid_out     = 0.0f;

}
void PIDSmis_Init(PID_Smis *pid, float Kp, float Ki, float Kd, float limit,float output_limit)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->limit = limit;
    pid->error_now   = 0.0f;
    pid->error_inter  = 0.0f;
    pid->pid_out     = 0.0f;
	pid->output_limit =output_limit;
}
void PID_Control(float current, float expected, PID *parameter) {
    parameter->error_last = parameter->error_now;
    parameter->error_now = expected - current;
    parameter->error_inter += parameter->error_now;

    if (parameter->error_inter > parameter->limit)
        parameter->error_inter = parameter->limit;
    if (parameter->error_inter < -parameter->limit)
        parameter->error_inter = -parameter->limit;
    parameter->pid_out = parameter->Kp * parameter->error_now + parameter->Ki * parameter->error_inter +
                         parameter->Kd * (parameter->error_now - parameter->error_last);
	if (parameter->pid_out >  parameter->output_limit)
        parameter->pid_out =  parameter->output_limit;
    if (parameter->pid_out < -parameter->output_limit)
        parameter->pid_out = -parameter->output_limit;
}

float PID_Increment(float current, float expect, PID_ADD *parameter) {
    parameter->error_now = expect - current;

    parameter->increament =
            parameter->Kp * (parameter->error_now - parameter->error_next) + parameter->Ki * (parameter->error_now) +
            parameter->Kd * (parameter->error_now - 2 * parameter->error_next + parameter->error_last);

    parameter->error_last = parameter->error_next;
    parameter->error_next = parameter->error_now;

    return parameter->increament;
}

void PID_Control_Smis(float current, float expected, PID_Smis *parameter, float speed) {
    parameter->error_now = expected - current;
    parameter->error_inter += parameter->error_now;

    if (parameter->error_inter > parameter->limit)
        parameter->error_inter = parameter->limit;
    if (parameter->error_inter < -parameter->limit)
        parameter->error_inter = -parameter->limit;

    parameter->pid_out = parameter->Kp * parameter->error_now + parameter->Ki * parameter->error_inter +
                         parameter->Kd * speed;
	    if (parameter->pid_out >  parameter->output_limit)
        parameter->pid_out =  parameter->output_limit;
    if (parameter->pid_out < -parameter->output_limit)
        parameter->pid_out = -parameter->output_limit;
}

