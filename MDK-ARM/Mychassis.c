#include "Mychassis.h"
#include "STP-23L.h"
#include <math.h>
#include "VMC.h"
#include "Emm_V5.h"
#include "mecanum.h" 
#include "kalman.h"
uint8_t usart4_dma_buff[30];               // 遥控器接收缓冲区
uint8_t usart5_dma_buff[104];              // JY61接收缓冲区
uint8_t STP6_Data[194], STP2_Data[194];    // stp-23l上台阶数据缓存区
uint8_t STP5_Data[194], STP3_Data[194];    // stp-23l下台阶数据缓存区
UART_DataPack RemoteData;                  // 将串口接收的数据存到这里
Remote_Handle_t Remote_Control;            // 取出遥控器数据
extern SemaphoreHandle_t remote_semaphore; // 遥控器信号量
TaskHandle_t Chassis_handle;
void Chassis(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        /* 遥控器任务 */
        if (xSemaphoreTake(remote_semaphore, pdMS_TO_TICKS(200)) == pdTRUE)
        {
            memcpy(&RemoteData, usart4_dma_buff, sizeof(RemoteData));
            UpdateKey(&Remote_Control);
            Remote_Control.Ex = RemoteData.rocker[0];
            Remote_Control.Ey = RemoteData.rocker[1];
            Remote_Control.Eomega = RemoteData.rocker[2];
            Remote_Control.mode = RemoteData.rocker[3];
            Remote_Control.Key_Control = &RemoteData.Key;
        }
        else
        {
            Remote_Control.Ex = 0;
            Remote_Control.Ey = 0;
            Remote_Control.Eomega = 0;
            Remote_Control.mode = 0;
            // 按键状态清零
            memset(&RemoteData.Key, 0, sizeof(hw_key_t));
            Remote_Control.Key_Control = &RemoteData.Key;
        }
    }
}
static const float MAX_TARGET_VEL = 16384.0f;  // 耦合输出最大值
static const float MIN_TARGET_VEL = -16384.0f; // 耦合输出最小值
float Kcouple = 0.0f;                          // 同步系数(调整同步强度)
PID_t expect_vel_3508;                         // 速度环PID结构体
Speed_t Speed_car = {0};                       // 三维速度结构体s
TaskHandle_t PID_Task_handle;
void PID_Task(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    Motor_Init();                           // 初始化电机参数
    Mecanum_Init(0.076f, 0.69573f, 0.584f); // 初始化底盘参数(轮子半径，x轴距离，y轴距离）
    /* 初始化底盘电机PID */
    PID_Init(&wheelArray.wheels[0].wheel_PID, 16.0f, 0.2f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&wheelArray.wheels[1].wheel_PID, 16.0f, 0.2f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&wheelArray.wheels[2].wheel_PID, 16.0f, 0.2f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&wheelArray.wheels[3].wheel_PID, 16.0f, 0.2f, 0.0f, 100000.0f, 16384.0f);

    /* 初始化升降电机位置环PID */
    PID_Init(&Rising.Postion[0].Postion_PID, 0.03f, 0.0f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&Rising.Postion[1].Postion_PID, 0.03f, 0.0f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&Rising.Postion[2].Postion_PID, 0.03f, 0.0f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&Rising.Postion[3].Postion_PID, 0.03f, 0.0f, 0.0f, 100000.0f, 16384.0f);
    /* 初始化升降电机速度环PID */
    PID_Init(&expect_vel_3508.expect_vel[0], 23.0f, 0.15f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&expect_vel_3508.expect_vel[1], 23.0f, 0.15f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&expect_vel_3508.expect_vel[2], 23.0f, 0.15f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&expect_vel_3508.expect_vel[3], 23.0f, 0.15f, 0.0f, 100000.0f, 16384.0f);
    for (;;)
    {
        /* 底盘电机PID控制 */
        {
            float ws[4] = {wheel_speed.w1, wheel_speed.w2, wheel_speed.w3, wheel_speed.w4};
            for (int i = 0; i < 4; ++i)
            {
                PID_Control(wheelArray.wheels[i].motor_wheel_3508.Speed, ws[i], &wheelArray.wheels[i].wheel_PID);
            }
        }
        /* 升降电机控制同步耦合+位置速度加速度规划 */

        SyncPair_Update(0, 1, expect_angle_3508.front_two_wheel_target, 1, -1);
        SyncPair_Update(2, 3, expect_angle_3508.rear_two_wheel_target, 1, -1);

        Odometry_UpdateFromRPMs(&Speed_car,
                                wheelArray.wheels[0].motor_wheel_3508.Speed,
                                wheelArray.wheels[1].motor_wheel_3508.Speed,
                                wheelArray.wheels[2].motor_wheel_3508.Speed,
                                wheelArray.wheels[3].motor_wheel_3508.Speed);

        vTaskDelayUntil(&xLastWakeTime, 1);
    }
}
int16_t CAN1_txdata[4];
int16_t CAN2_txdata[4];
float Feedforward[4];
float Observed_Torque[4];
float PID_Out[4];
TaskHandle_t Can_Send_handle;
void Can_Send(void *pvParameters)
{
	Feedforward[0] = 5721.42f;
	Feedforward[1] = -5592.22f;
	Feedforward[2] = 3909.80f;
	Feedforward[3] = -5694.56f;
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        for (int i = 0; i < 4; i++)
        {
            Observed_Torque[i] = Rising.Postion[i].motor_wheel_3508.TorqueCurrent;
			PID_Out[i] =expect_vel_3508.expect_vel[i].pid_out;
        }
		
        /* 发送底盘电机控制信号 */
        CAN1_txdata[0] = wheelArray.wheels[0].wheel_PID.pid_out;
        CAN1_txdata[1] = wheelArray.wheels[1].wheel_PID.pid_out;
        CAN1_txdata[2] = wheelArray.wheels[2].wheel_PID.pid_out;
        CAN1_txdata[3] = wheelArray.wheels[3].wheel_PID.pid_out;
        /* 发送升降电机控制信号 */
        CAN2_txdata[0] = Motor_Limit(expect_vel_3508.expect_vel[0].pid_out + Feedforward[0]);
        CAN2_txdata[1] = Motor_Limit(expect_vel_3508.expect_vel[1].pid_out + Feedforward[1]);
        CAN2_txdata[2] = Motor_Limit(expect_vel_3508.expect_vel[2].pid_out + Feedforward[2]);
        CAN2_txdata[3] = Motor_Limit(expect_vel_3508.expect_vel[3].pid_out + Feedforward[3]);

        MotorSend(&hcan1, 0x200, CAN1_txdata);
        MotorSend(&hcan2, 0x200, CAN2_txdata);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}
volatile StepState_t step_state = STEP_INIT;          // 初始化上台阶状态为STEP_INIT
volatile StepDownState_t Down_State = STEP_DOWN_INIT; // 初始化下台阶状态为STEP_DOWN_INIT
WheelArray_t wheelArray;                              // 底盘电机数组
PostionArray_t Rising;                                // 升降电机数组

float Up_front_height = 200;   // 前轮升高值
float Up_rear_height = 200;    // 后轮升高值
float Back_front_height = 210; // 前轮升高值
float Back_rear_height = 210;  // 后轮升高值
// 这个斜坡可不用
Chassis_Motor_expect expect_angle_3508;                   // 期望角度
Chassis_Motor_expect expect_wheel_3508;                   // 斜坡后角度
int32_t expect_wheel_ramp_3508[4] = {200, 200, 200, 200}; // 电机斜坡

STP_23L_Data Stp_Up_Front;   // 上升车前测距模块
STP_23L_Data Stp_Up_Back;    // 上升车后测距模块
STP_23L_Data Stp_Down_Front; // 下降车前测距模块
STP_23L_Data Stp_Down_Back;  // 下降车后测距模块

int angleflag = 0; // 角度测试标志位(用完删除)

int Debug_height_front, Debug_height_rear; // 调试时候使用

int waitingtime1 = 1000, waitingtime2 = 100;
float threshold_up_first = 180, threshold_up_second = 180;
float threshold_first_down = 150, threshold_second_down = 100;

int torque_threshold = 0; // 力矩阈值
TaskHandle_t Rising_Task_handle;
void Rising_Task(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        switch (step_state) // 上台阶状态机
        {
        case STEP_FRONT_UP: // 运动状态1:前轮上升

            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(Up_front_height);
            expect_angle_3508.rear_two_wheel_target = distance_to_motor_angle(Up_rear_height);
            step_state = STEP_MOVE_FORWARD_1; // 进入移动状态
            break;

        case STEP_MOVE_FORWARD_1:                           // 运动状态2:前进
            if (Stp_Up_Front.distance < threshold_up_first) // 使用前距离传感器判断是否到达台阶位置
            {
                step_state = STEP_FRONT_DOWN; // 进入收前轮状态
            }
            break;

        case STEP_FRONT_DOWN: // 运动状态3:收前轮

            Up_front_height = -10.0f;
            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(Up_front_height);
            step_state = STEP_MOVE_FORWARD_2;
            break;

        case STEP_MOVE_FORWARD_2: // 运动状态4:前进

            if (Stp_Up_Back.distance < threshold_up_second) // 使用后距离 传感器判断是否到达台阶位置
            {                                               // step_state = STEP_REAR_DOWN;
                step_state = STEP_REAR_DOWN;
            }
            break;

        case STEP_REAR_DOWN: // 运动状态5:收后轮
            Up_rear_height = -20.0f;
            expect_angle_3508.rear_two_wheel_target = distance_to_motor_angle(Up_rear_height);
            step_state = STEP_COMPLETED;
            break;

        case STEP_COMPLETED:        // 运动状态6:上台阶完成，恢复正常行驶模式
                                    // TODO: 控制车辆前进，现在阶段可跑延时，后面根据定位系统设置前进距离，或者结合传感器
            step_state = STEP_INIT; // 状态复位
            break;

        default:
            break;
        }

        switch (Down_State) // 下台阶状态机
        {
        case STEP_MOVE_BACKWARD: // 运动状态0:后退到台阶下方
            /* 同时检测后两个升降电机的转矩电流是否都小于阈值，满足则进入放后轮状态 */
            if (Rising.Postion[2].motor_wheel_3508.TorqueCurrent < torque_threshold &&
                Rising.Postion[3].motor_wheel_3508.TorqueCurrent < torque_threshold)
            {
                Down_State = STEP_REAR_RELEASE; // 进入放后轮状态
            }
            break;
        case STEP_REAR_RELEASE: // 运动状态1: 放后轮
            expect_angle_3508.rear_two_wheel_target = distance_to_motor_angle(Back_rear_height);
            Down_State = STEP_MOVE_BACKWARD_1;
            break;

        case STEP_MOVE_BACKWARD_1:                            // 运动状态2: 后退
            if (Stp_Up_Front.distance > threshold_first_down) // 后距离传感器判断是否到位
            {
                Down_State = STEP_FRONT_RELEASE; // 进入放前轮状态
            }
            break;

        case STEP_FRONT_RELEASE: // 运动状态3: 放前轮
            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(Back_front_height);
            // Down_State = STEP_MOVE_BACKWARD_2;
            break;

        case STEP_MOVE_BACKWARD_2: // 运动状态4: 继续后退,全部回收
            expect_angle_3508.front_two_wheel_target = 0;
            expect_angle_3508.rear_two_wheel_target = 0;
            Down_State = STEP_DOWN_COMPLETED;
            break;

        case STEP_DOWN_COMPLETED:        // 运动状态6: 下台阶完成，恢复正常行驶
            Down_State = STEP_DOWN_INIT; // 状态复位（需要时手动切回）
            break;

        default:
            break;
        }
        if (angleflag) // 角度测试
        {
            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(Debug_height_front);
            expect_angle_3508.rear_two_wheel_target = distance_to_motor_angle(Debug_height_rear);
            angleflag = 0;
        }
        vTaskDelayUntil(&xLastWakeTime, 1);
    }
}

Speed3D_t Rising_mode;
Speed3D_t Traveling_mode;
TaskHandle_t Remote_handle;
void Remote_Task(void *pvParameters) // 一个遥控器调试用任务
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        Traveling_mode.Vx = map_to_speed(Remote_Control.Ex);
        Traveling_mode.Vy = map_to_speed(Remote_Control.Ey);
        Traveling_mode.Omega = map_to_speed(Remote_Control.Eomega);
        wheel_speed = Mecanum_Inverse_O_Motor(Traveling_mode.Vx, Traveling_mode.Vy, Traveling_mode.Omega);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}
/**
 *  电机输出限幅函数
 * @param total_output 电机输出值
 * @return 限幅后的电机输出值
 */
int16_t Motor_Limit(float total_output) {
    if (total_output > 16384.0f) return 16384;
    if (total_output < -16384.0f) return -16384;
    return (int16_t)total_output;
}
void UpdateKey(Remote_Handle_t *xx)
{ // 遥控器数据更新
    xx->Second = xx->First;
    xx->First = *xx->Key_Control;
}
/**
 * 将遥控器输入值映射到速度值
 * @param rc_value 遥控器输入值，范围为-2047到2047
 * @return 映射后的速度值，范围为-100.0f到100.0f
 */
static float map_to_speed(int16_t rc_value)
{
    const int16_t RC_MIN = -2047;
    const int16_t RC_MAX = 2047;
    const float SPEED_MIN = -10.0f;
    const float SPEED_MAX = 10.0f;

    // 输入限幅
    if (rc_value < RC_MIN)
        rc_value = RC_MIN;
    else if (rc_value > RC_MAX)
        rc_value = RC_MAX;
    return ((float)(rc_value - RC_MIN) * (SPEED_MAX - SPEED_MIN)) / (RC_MAX - RC_MIN) + SPEED_MIN;
}
static void SyncPair_Update(int idx_f, int idx_q, float target, int dirction1, int dirction2) // 升降电机位置同步耦合
{
    /* 位置外环：只调用一次位置 PID，得到基准速度目标 */
    PID_Control(Rising.Postion[idx_f].actual_pos, dirction1 * target, &Rising.Postion[idx_f].Postion_PID);
    float base_f = Rising.Postion[idx_f].Postion_PID.pid_out;
    PID_Control(Rising.Postion[idx_q].actual_pos, dirction2 * target, &Rising.Postion[idx_q].Postion_PID);
    float base_q = Rising.Postion[idx_q].Postion_PID.pid_out;

    /* 位置差与死区判断 */
    float pos_f = (float)Rising.Postion[idx_f].actual_pos;
    float pos_q = (float)Rising.Postion[idx_q].actual_pos;
    float coupling_f = 0.0f;
    float coupling_q = 0.0f;
    coupling_f = dirction1 * Kcouple * (pos_q + pos_f);
    coupling_q = dirction2 * Kcouple * (pos_f + pos_q); /* 对称施加，避免整体偏移 */

    /* 最终速度目标并限幅 */
    float target_vel_f = clampf_float(base_f + coupling_f, MIN_TARGET_VEL, MAX_TARGET_VEL);
    float target_vel_q = clampf_float(base_q + coupling_q, MIN_TARGET_VEL, MAX_TARGET_VEL);

    /* 速度内环：下发到各自速度 PID（一次） */
    PID_Control(Rising.Postion[idx_f].motor_wheel_3508.Speed, target_vel_f, &expect_vel_3508.expect_vel[idx_f]);
    PID_Control(Rising.Postion[idx_q].motor_wheel_3508.Speed, target_vel_q, &expect_vel_3508.expect_vel[idx_q]);
}
