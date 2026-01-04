#include "Mychassis.h"
#include "STP-23L.h"
#include <math.h>
#include "VMC.h"
#include "Emm_V5.h"
uint8_t usart4_dma_buff[30];               // 遥控器接收缓冲区
uint8_t usart5_dma_buff[104];              // JY61接收缓冲区
uint8_t STP6_Data[194], STP2_Data[194];    // stp-23l上台阶数据缓存区
uint8_t STP5_Data[194], STP3_Data[194];    // stp-23l下台阶数据缓存区
UART_DataPack RemoteData;                  // 将串口接收的数据存到这里
Remote_Handle_t Remote_Control;            // 取出遥控器数据
extern SemaphoreHandle_t remote_semaphore; // 遥控器信号量
extern SemaphoreHandle_t Jy61_semaphore;   // JY61信号量
TaskHandle_t Chassis_handle;
void Chassis(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    Mecanum_Init(0.76f, 0.585f, 0.698f); // 初始化底盘参数(轮子半径，x轴距离，y轴距离)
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
        /* JY61任务 */
        if (xSemaphoreTake(Jy61_semaphore, pdMS_TO_TICKS(200)) == pdTRUE)
        {
            JY61_Receive(&JY61, usart5_dma_buff, sizeof(JY61));
        }
    }
}
static const float MAX_TARGET_VEL = 16384.0f;                  // 耦合输出最大值
static const float MIN_TARGET_VEL = -16384.0f;                 // 耦合输出最小值
double motor_torque[4];                                        // 电机输出力矩数组
VMC_data_t my_vmc[4];                                          // VMC数据结构体
float Feedforward[4] = {230.6f, -209.32f, 1276.3f, -1415.56f}; // 前馈力矩
float Kcouple = 0.07f;                                         // 同步系数(调整同步强度)
PID_t expect_vel_3508;                                         // 速度环PID结构体
VMC_t my_walk_vmc[4];                                          // VMC控制结构体
TaskHandle_t PID_Task_handle;
void PID_Task(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    Motor_Init(); // 初始化电机参数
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
volatile StepState_t step_state = STEP_INIT; // 初始化状态为STEP_INIT
volatile StepDownState_t Down_State = STEP_DOWN_INIT;
WheelArray_t wheelArray; // 底盘电机数组
PostionArray_t Rising;   // 升降电机数组

float firstmeasured_front = 200;  // 前轮升高值
float firstmeasured_rear = 200;   // 后轮升高值
float Secendmeasured_front = 210; // 前轮升高值
float Secendmeasured_rear = 210;  // 后轮升高值

// TODO: 可以根据到时候的定位方法，设置前进距离来切换step_state状态改变时机

Chassis_Motor_expect expect_angle_3508;                   // 期望角度
Chassis_Motor_expect expect_wheel_3508;                   // 斜坡后角度
int32_t expect_wheel_ramp_3508[4] = {200, 200, 200, 200}; // 电机斜坡

STP_23L_Data Stp_front_up;   // 上升车前测距模块
STP_23L_Data Stp_back_up;    // 上升车后测距模块
STP_23L_Data Stp_front_down; // 下降车前测距模块
STP_23L_Data Stp_back_down;  // 下降车后测距模块

int angleflag = 0; // 角度测试标志位(用完删除)

int waitingtime1 = 1000, waitingtime2 = 100;
float threshold_first_up = 180, threshold_second_up = 180;
float threshold_first_down = 150, threshold_second_down = 100;
TaskHandle_t Rising_Task_handle;
void Rising_Task(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        switch (step_state) // 上台阶状态机
        {
        case STEP_FRONT_UP: // 运动状态1: 前轮上升
            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(firstmeasured_front);
            expect_angle_3508.rear_two_wheel_target = distance_to_motor_angle(firstmeasured_rear);
            vTaskDelay(300); // 等待上升
		    Rising_mode.Vy=80.0f;
            step_state = STEP_MOVE_FORWARD_1;
            break;

        case STEP_MOVE_FORWARD_1:                        // 运动状态2:前进                      
            if (Stp_front_up.distance < threshold_first_up) // 使用前距离传感器判断是否到达台阶位置
            {
                step_state = STEP_FRONT_DOWN; // 进入收前轮状态
            }
            break;

        case STEP_FRONT_DOWN: // 运动状态3:收前轮
			Rising_mode.Vy=60.0f;
            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(-20);
            step_state = STEP_MOVE_FORWARD_2;
            break;

        case STEP_MOVE_FORWARD_2:                        // 运动状态4:前进
                                                         // TODO: 控制车辆前进，现在阶段可跑延时，后面根据定位系统设置前进距离，或者结合传感器
            if (Stp_back_up.distance < threshold_second_up) // 使用后距离 传感器判断是否到达台阶位置
            {                                            // step_state = STEP_REAR_DOWN;
                step_state = STEP_REAR_DOWN;
				Rising_mode.Vy=35.0f;
            }
            break;

        case STEP_REAR_DOWN: // 运动状态5:收后轮
            expect_angle_3508.rear_two_wheel_target =distance_to_motor_angle(-20);
			Rising_mode.Vy=80.0f;
		    vTaskDelay(waitingtime1);
			Rising_mode.Vy=0.0f;
            step_state = STEP_COMPLETED;
            break;

        case STEP_COMPLETED:        // 运动状态6:上台阶完成，恢复正常行驶模式
                                    // TODO: 控制车辆前进，现在阶段可跑延时，后面根据定位系统设置前进距离，或者结合传感器
           // step_state = STEP_INIT; // 状态复位
            break;

        default:
            break;
        }

        switch (Down_State) // 下台阶状态机
        {
        case STEP_MOVE_BACKWARD: // 运动状态0:后退到台阶下方
            // Rising_mode.Vy = -50.0f;               // TODO: 控制车辆后退，可先用延时，后期用定位或传感器
            if (Stp_back_down.distance > threshold_second_down) // 后距离传感器判断是否到位
            {
                // Rising_mode.Vy = 0.0f;
                Down_State = STEP_REAR_RELEASE; // 进入放后轮状态
            }
            break;
        case STEP_REAR_RELEASE: // 运动状态1: 放后轮
            expect_angle_3508.rear_two_wheel_target = distance_to_motor_angle(Secendmeasured_front);
            Down_State = STEP_MOVE_BACKWARD_1;
            break;

        case STEP_MOVE_BACKWARD_1: // 运动状态2: 后退
            // Rising_mode.Vy = -50.0f;               // TODO: 控制车辆后退，可先用延时，后期用定位或传感器
            if (Stp_back_down.distance > threshold_first_down) // 后距离传感器判断是否到位
            {
                // Rising_mode.Vy = 0.0f;
                Down_State = STEP_FRONT_RELEASE; // 进入放前轮状态
            }
            break;

        case STEP_FRONT_RELEASE: // 运动状态3: 放前轮
            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(Secendmeasured_rear);
            Down_State = STEP_MOVE_BACKWARD_2;
            break;

        case STEP_MOVE_BACKWARD_2: // 运动状态4: 继续后退,全部回收
            // Rising_mode.Vy = -50.0f;               // TODO: 同上
            vTaskDelay(300); // 等待后退完成
            expect_angle_3508.front_two_wheel_target = 0;
            expect_angle_3508.rear_two_wheel_target = 0;
            Down_State = STEP_DOWN_COMPLETED;
            break;

        case STEP_DOWN_COMPLETED:             // 运动状态6: 下台阶完成，恢复正常行驶
            Down_State = STEP_DOWN_INIT; // 状态复位（需要时手动切回）
            break;

        default:
            break;
        }
        if (angleflag) // 角度测试
        {
            expect_angle_3508.front_two_wheel_target = distance_to_motor_angle(firstmeasured_front);
            expect_angle_3508.rear_two_wheel_target = distance_to_motor_angle(firstmeasured_rear);
            angleflag = 0;
        }
        vTaskDelayUntil(&xLastWakeTime, 1);
    }
}
Emm_V5_t motor;
int Emmflag = 0;
TaskHandle_t Interface_Task_handle;
void Interface_Task(void *pvParameters)
{
    Emm_V5_En_Control(1, 1, 0);
    motor.dir = 0;
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        if (Emmflag)
        {
            if (HAL_UART_GetState(&huart3) == HAL_UART_STATE_READY)
            {
                Emm_V5_Pos_Control(1, motor.dir, motor.vel, motor.acc, motor.pos, 0, 0);
            }
            Emmflag = 0;
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(2));
    }
}

Speed3D_t Rising_mode;
Speed3D_t Traveling_mode;
TaskHandle_t Remote_handle;
void Remote_Task(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {

        if (step_state == STEP_INIT)
        {
            Traveling_mode.Vx = map_to_speed(Remote_Control.Ex);
            Traveling_mode.Vy = map_to_speed(Remote_Control.Ey);
            Traveling_mode.Omega = map_to_speed(Remote_Control.Eomega);
            wheel_speed = Mecanum_Inverse_O_Motor(Traveling_mode.Vx, Traveling_mode.Vy, Traveling_mode.Omega);
        }
        else
        {
            Traveling_mode.Vx = 0;
            Traveling_mode.Vy = 0;
            Traveling_mode.Omega = 0;
            wheel_speed = Mecanum_Inverse_O_Motor(Rising_mode.Vx, Rising_mode.Vy, Rising_mode.Omega);
        }

        if (Remote_Control.Key_Control && Remote_Control.Key_Control->UNUSED4)
        {
            step_state = STEP_FRONT_UP;
        }
        if (Remote_Control.Key_Control && Remote_Control.Key_Control->Left_Key_Down)
        {
            step_state++;
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(2));
    }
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
    const float SPEED_MIN = -150.0f;
    const float SPEED_MAX = 150.0f;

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
