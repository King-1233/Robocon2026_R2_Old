#include "Mychassis.h"
#include "STP-23L.h"
#include <math.h>
#include "VMC.h"
uint8_t usart4_dma_buff[30];            // 遥控器接收缓冲区
uint8_t usart5_dma_buff[104];           // JY61接收缓冲区
uint8_t STP6_Data[194], STP2_Data[194]; // stp-23l数据缓存区
UART_DataPack RemoteData;               // 将串口接收的数据存到这里
Remote_Handle_t Remote_Control;         // 取出遥控器数据

extern SemaphoreHandle_t remote_semaphore; // 遥控器信号量
extern SemaphoreHandle_t Jy61_semaphore;   // JY61信号量
TaskHandle_t Chassis_handle;
void Chassis(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    Mecanum_Init(0.3f, 0.4f, 0.4f); // 初始化车辆尺寸
    for (;;)
    {
        /* 遥控器任务 */
        if (xSemaphoreTake(remote_semaphore, pdMS_TO_TICKS(200)) == pdTRUE)
        {
            memcpy(&RemoteData, usart4_dma_buff, sizeof(RemoteData));
            UpdateKey(&Remote_Control);
            Remote_Control.Ex = RemoteData.rocker[1];
            Remote_Control.Ey = RemoteData.rocker[0];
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
        /* JY61任务 */
        if (xSemaphoreTake(Jy61_semaphore, pdMS_TO_TICKS(200)) == pdTRUE)
        {
            JY61_Receive(&JY61, usart5_dma_buff, sizeof(JY61));
        }
    }
}
WheelArray_t wheelArray;                                  // 底盘电机数组
PostionArray_t Rising;                                    // 升降电机数组
volatile StepState_t step_state = STEP_INIT;              // 初始化状态为STEP_INIT
float firstmeasured_front = 0;                            // 前轮升高值
float firstmeasured_rear = 0;                             // 后轮升高值
float Secendmeasured_front = 0;                           // 前轮升高值
float Secendmeasured_rear = 0;                            // 后轮升高值
int32_t forward_distance_step1 = 500;                     // 第一阶段前进距离
int32_t forward_distance_step2 = 500;                     // 第二阶段前进距离
Chassis_Motor_expect expect_angle_3508;                   // 期望角度
Chassis_Motor_expect expect_wheel_3508;                   // 斜坡后角度
int32_t expect_wheel_ramp_3508[4] = {200, 200, 200, 200}; // 电机斜坡
STP_23L_Data Stp_front;
STP_23L_Data Stp_back; // 测距模块结构体
int standflag = 0;     // 站立标志位(同样的测试时使用)
int Vytext = 10;       // 速度测试
TaskHandle_t Rising_Task_handle;
void Rising_Task(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        switch (step_state)
        {
        case STEP_FRONT_UP: // 运动状态1: 前轮上升
            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(firstmeasured_front);
            expect_angle_3508.rear_two_wheel_target = distance_to_motor_angle(firstmeasured_rear);
            if (check_angle_within_error_range(Rising.Postion[0].motor_wheel_3508.Angle, distance_to_motor_angle(firstmeasured_front)) &&
                check_angle_within_error_range(Rising.Postion[3].motor_wheel_3508.Angle, distance_to_motor_angle(firstmeasured_rear)))
            {
                step_state = STEP_MOVE_FORWARD_1;
            }
            break;

        case STEP_MOVE_FORWARD_1:                                // 运动状态2:前进
            wheel_speed = Mecanum_Inverse_O_Motor(0, Vytext, 0); // 控制机器人前进一定距离
            if (Stp_front.distance < THRESHOLD_DIST_FRONT)       // 使用前距离传感器判断是否到达台阶位置
                step_state = STEP_FRONT_DOWN;                    // 进入收前轮状态
            break;

        case STEP_FRONT_DOWN:                                    // 运动状态3:收前轮
            wheel_speed = Mecanum_Inverse_O_Motor(0, Vytext, 0); // 控制机器人前进一定距离
            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(0);
            if (abs(Rising.Postion[0].motor_wheel_3508.Angle - 0) < ERROR_TOLERANCE_ANGLE)
            {
                step_state = STEP_MOVE_FORWARD_2;
            }
            break;

        case STEP_MOVE_FORWARD_2:                                // 运动状态4:前进
            wheel_speed = Mecanum_Inverse_O_Motor(0, Vytext, 0); // 控制机器人前进一定距离
            if (Stp_back.distance < THRESHOLD_DIST_REAR)         // 使用后距离传感器判断是否到达台阶位置
                step_state = STEP_REAR_DOWN;
            break;

        case STEP_REAR_DOWN:                                     // 运动状态5:收后轮
            wheel_speed = Mecanum_Inverse_O_Motor(0, Vytext, 0); // 控制机器人前进一定距离
            expect_angle_3508.rear_two_wheel_target = distance_to_motor_angle(0);
            if (abs(Rising.Postion[3].motor_wheel_3508.Angle - 0) < ERROR_TOLERANCE_ANGLE)
            {
                step_state = STEP_COMPLETED;
            }
            break;

        case STEP_COMPLETED:                                     // 运动状态6:上台阶完成，恢复正常行驶模式
            wheel_speed = Mecanum_Inverse_O_Motor(0, Vytext, 0); // 控制机器人前进一定距离
            vTaskDelay(TIME_DONE_DELAY_MS);
            wheel_speed = Mecanum_Inverse_O_Motor(0, 0, 0); // 停止运动
            step_state = STEP_INIT;                         // 状态复位
            break;

        default:
            break;
        }
        if (standflag) // 测试时使用，初始化时记录第一次测量值作为目标高度
        {
            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(firstmeasured_front);
            expect_angle_3508.rear_two_wheel_target = distance_to_motor_angle(firstmeasured_rear);
            standflag = 0;
        }
        vTaskDelayUntil(&xLastWakeTime, 2);
    }
}
static const float MAX_TARGET_VEL = 10000.0f;  // 耦合输出最大值
static const float MIN_TARGET_VEL = -10000.0f; // 耦合输出最小值
PID_t expect_vel_3508;                         // 速度环PID
float Kcouple = 0.07f;                         // 同步系数
VMC_t my_walk_vmc[4];                          // VMC控制结构体
double motor_torque[4];                        // 电机输出力矩数组
VMC_data_t my_vmc[4];                          // VMC数据结构体
TaskHandle_t PID_Task_handle;
void PID_Task(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
	
	Motor_Init();
    /* 初始化行走VMC控制器 */
    VMC_Init(&my_walk_vmc[0], 0.0f, 0.0f, 3000.0f); // Kp=10, Kd=0.5
    VMC_Init(&my_walk_vmc[1], 0.0f, 0.0f, 3000.0f); // Kp=10, Kd=0.5
    VMC_Init(&my_walk_vmc[2], 0.0f, 0.0f, 3000.0f); // Kp=10, Kd=0.5
    VMC_Init(&my_walk_vmc[3], 0.0f, 0.0f, 3000.0f); // Kp=10, Kd=0.5
    /* 初始化底盘电机PID */
    PID_Init(&wheelArray.wheels[0].wheel_PID, 16.0f, 0.2f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&wheelArray.wheels[1].wheel_PID, 16.0f, 0.2f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&wheelArray.wheels[2].wheel_PID, 16.0f, 0.2f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&wheelArray.wheels[3].wheel_PID, 16.0f, 0.2f, 0.0f, 100000.0f, 16384.0f);
    /* 初始化升降电机位置环PID */
    PID_Init(&Rising.Postion[0].Postion_PID, 3.0f, 0.0f, 25.0f, 100000.0f, 16384.0f);
    PID_Init(&Rising.Postion[1].Postion_PID, 3.0f, 0.0f, 25.0f, 100000.0f, 16384.0f);
    PID_Init(&Rising.Postion[2].Postion_PID, 3.0f, 0.0f, 25.0f, 100000.0f, 16384.0f);
    PID_Init(&Rising.Postion[3].Postion_PID, 3.0f, 0.0f, 25.0f, 100000.0f, 16384.0f);
    /* 初始化升降电机速度环PID */
    PID_Init(&expect_vel_3508.expect_vel[0], 1.0f, 0.0f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&expect_vel_3508.expect_vel[1], 1.0f, 0.0f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&expect_vel_3508.expect_vel[2], 1.0f, 0.0f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&expect_vel_3508.expect_vel[3], 1.0f, 0.0f, 0.0f, 100000.0f, 16384.0f);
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
        /* 斜坡平滑启动前两轮 */
        expect_wheel_3508.front_two_wheel_target = RAMP_self(expect_angle_3508.front_two_wheel_target, expect_wheel_3508.front_two_wheel_target, expect_wheel_ramp_3508[0]);
        /* PID计算过程通过耦合使两电机位置保持同步(前两轮) */
        SyncPair_Update(0, 1, expect_wheel_3508.front_two_wheel_target, 1, -1);
        /* 斜坡平滑启动后两轮 */
        expect_wheel_3508.rear_two_wheel_target = RAMP_self(expect_angle_3508.rear_two_wheel_target, expect_wheel_3508.rear_two_wheel_target, expect_wheel_ramp_3508[2]);
        /* PID计算过程通过耦合使两电机位置保持同步(后两轮) */
        SyncPair_Update(2, 3, expect_wheel_3508.rear_two_wheel_target, -1, 1);
        /* VMC模式计算升降电机力矩输出 */
        Update_VMCTorque();

        vTaskDelayUntil(&xLastWakeTime, 1);
    }
}
int16_t CAN1_txdata[4];
int16_t CAN2_txdata[4];
int VMCmode = 0; // 是否处于上台阶状态标志位
TaskHandle_t Can_Send_handle;
void Can_Send(void *pvParameters)
{

    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        /* 发送底盘电机控制信号 */
        CAN1_txdata[0] = wheelArray.wheels[0].wheel_PID.pid_out;
        CAN1_txdata[1] = wheelArray.wheels[1].wheel_PID.pid_out;
        CAN1_txdata[2] = wheelArray.wheels[2].wheel_PID.pid_out;
        CAN1_txdata[3] = wheelArray.wheels[3].wheel_PID.pid_out;
        /* 发送升降电机控制信号 */
        if (!VMCmode) // 在上台阶状态
        {
            CAN2_txdata[0] = expect_vel_3508.expect_vel[0].pid_out;
            CAN2_txdata[1] = expect_vel_3508.expect_vel[1].pid_out;
            CAN2_txdata[2] = expect_vel_3508.expect_vel[2].pid_out;
            CAN2_txdata[3] = expect_vel_3508.expect_vel[3].pid_out;
        }
        else // 平时状态的悬挂VMC控制
        {
            CAN2_txdata[0] = motor_torque[0];
            CAN2_txdata[1] = motor_torque[1];
            CAN2_txdata[2] = motor_torque[2];
            CAN2_txdata[3] = motor_torque[3];
        }
        MotorSend(&hcan1, 0x200, CAN1_txdata);
        MotorSend(&hcan2, 0x200, CAN2_txdata);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}
float speed_ex = 0, speed_ey = 0, speed_eomega = 0;
TaskHandle_t Remote_handle;
void Remote_Task(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {

        if (step_state == STEP_INIT)
        {
            speed_ex = map_to_speed(Remote_Control.Ex);
            speed_ey = map_to_speed(Remote_Control.Ey);
            speed_eomega = map_to_speed(Remote_Control.Eomega);
            wheel_speed = Mecanum_Inverse_O_Motor(speed_ex, speed_ey, speed_eomega);
        }
        else
        {
            speed_ex = 0;
            speed_ey = 0;
            speed_eomega = 0;
        }
        if (Remote_Control.Key_Control && Remote_Control.Key_Control->UNUSED4)
        {
            step_state = STEP_FRONT_UP;
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(2));
    }
}
void UpdateKey(Remote_Handle_t *xx)
{ // 遥控器数据更新
    xx->Second = xx->First;
    xx->First = *xx->Key_Control;
}
float clampf_float(float v, float lo, float hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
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
    const float SPEED_MIN = -40.0f;
    const float SPEED_MAX = 40.0f;

    // 输入限幅
    if (rc_value < RC_MIN)
        rc_value = RC_MIN;
    else if (rc_value > RC_MAX)
        rc_value = RC_MAX;
    return ((float)(rc_value - RC_MIN) * (SPEED_MAX - SPEED_MIN)) / (RC_MAX - RC_MIN) + SPEED_MIN;
}
// 封装角度比较的函数
int check_angle_within_error_range(float angle1, float angle2)
{
    return fabs(angle1 - angle2) < 8192.0f;
}
static void SyncPair_Update(int idx_f, int idx_q, int32_t target, int dirction1, int dirction2) // 升降电机位置同步耦合
{
    /* 位置外环：只调用一次位置 PID，得到基准速度目标 */
    PID_Control(Rising.Postion[idx_f].motor_wheel_3508.Angle, dirction1 * target, &Rising.Postion[idx_f].Postion_PID);
    float base_f = Rising.Postion[idx_f].Postion_PID.pid_out;
    PID_Control(Rising.Postion[idx_q].motor_wheel_3508.Angle, dirction2 * target, &Rising.Postion[idx_q].Postion_PID);
    float base_q = Rising.Postion[idx_q].Postion_PID.pid_out;

    /* 位置差与死区判断 */
    float pos_f = (float)Rising.Postion[idx_f].motor_wheel_3508.Angle;
    float pos_q = (float)Rising.Postion[idx_q].motor_wheel_3508.Angle;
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
float distance_to_motor_angle(float distance)
{
    // 计算齿轮的周长,单位mm
    float gear_circumference = M_PI * GEAR_DIAMETER;

    // 计算齿轮转动的角度（单位度）
    float gear_angle = distance / gear_circumference;

    // 由于电机头和电机屁股之间的减速比关系,电机屁股的转动角度是电机头角度的19倍
    float motor_angle = gear_angle * GEAR_REDUCTION_RATIO * ENCODER_RESOLUTION;

    return motor_angle; // 返回电机屁股转动的角度,单位：度
}
static void Update_VMCTorque(void)
{
    for (int i = 0; i < 4; i++)
    {
        motor_torque[i] = VMC_Calculate(&my_walk_vmc[i],
                                        my_vmc[i].target_p, Rising.Postion[i].motor_wheel_3508.Angle,
                                        my_vmc[i].target_v, Rising.Postion[i].motor_wheel_3508.Speed,
                                        0.0);
    }
}
void Motor_Init(void)
{
    // 轮子 0 (ID: 0x201)
    wheelArray.wheels[0].hcan = &hcan1;          // 连接到 CAN1
    wheelArray.wheels[0].ID = 0x201;             // 接收 ID 为 0x201
    wheelArray.wheels[0].ready = 0;              // 初始状态：未校准

    // 轮子 1 (ID: 0x202)
    wheelArray.wheels[1].hcan = &hcan1;          // 连接到 CAN1
    wheelArray.wheels[1].ID = 0x202;             // 接收 ID 为 0x202
    wheelArray.wheels[1].ready = 0;

    // 轮子 2 (ID: 0x203)
    wheelArray.wheels[2].hcan = &hcan1;          // 连接到 CAN1
    wheelArray.wheels[2].ID = 0x203;             // 接收 ID 为 0x203
    wheelArray.wheels[2].ready = 0;

    // 轮子 3 (ID: 0x204)
    wheelArray.wheels[3].hcan = &hcan1;          // 连接到 CAN1
    wheelArray.wheels[3].ID = 0x204;             // 接收 ID 为 0x204
    wheelArray.wheels[3].ready = 0;

	
	Rising.Postion[0].hcan = &hcan2;
	Rising.Postion[0].ID   = 0x201;
	Rising.Postion[0].ready= 0;

    Rising.Postion[1].hcan = &hcan2;
	Rising.Postion[1].ID   = 0x202;
	Rising.Postion[1].ready= 0;
	
	Rising.Postion[2].hcan = &hcan2;
	Rising.Postion[2].ID   = 0x203;
	Rising.Postion[2].ready= 0;
	
	Rising.Postion[3].hcan = &hcan2;
	Rising.Postion[3].ID   = 0x204;
	Rising.Postion[3].ready= 0;
}
