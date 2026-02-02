#include "Mychassis.h"
#include "STP-23L.h"
#include <math.h>
#include "mecanum.h"
#include "kalman.h"
#include "step.h"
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
Speed_t Speed_car = {0};                                                 // 三维速度结构体
float *sync_speeds;                                                      // 同步后的速度指针
SyncState_t current_sync_mode =SYNC_MODE_2_GROUPS;                       // 两轮同步
float Observed_Torque[4];                                                // 观测到的力矩
float PID_Out[4];                                                        // PID输出值
float Rising_Bas_KP = 0.0f, Rising_Compensation_Kp = 0.0f;               // 同步控制比例系数
float dynamic_expect_front = 0.0f, dynamic_expect_rear = 0.0f;           // 动态期望位置
float dynamic_expect_front_v = 0.0f, dynamic_expect_rear_v = 0.0f;       // 速度
float dynamic_acceraltion_front = 0.0f, dynamic_accerlation_rear = 0.0f; // 加速度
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
    PID_Init(&Rising.Postion[0].Speed_PID, 23.0f, 0.15f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&Rising.Postion[1].Speed_PID, 23.0f, 0.15f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&Rising.Postion[2].Speed_PID, 23.0f, 0.15f, 0.0f, 100000.0f, 16384.0f);
    PID_Init(&Rising.Postion[3].Speed_PID, 23.0f, 0.15f, 0.0f, 100000.0f, 16384.0f);
    for (;;)
    {
        uint32_t now = xTaskGetTickCount();
        for (int i = 0; i < 4; i++)
        {
            Observed_Torque[i] = Rising.Postion[i].motor_wheel_3508.TorqueCurrent;
            PID_Out[i] = Rising.Postion[i].Speed_PID.pid_out;
        }

        /* 底盘电机PID控制 */
        wheel_speed = Mecanum_Inverse_O_Motor(Traveling_mode.Vx, Traveling_mode.Vy, Traveling_mode.Omega);
        float ws[4] = {wheel_speed.w1, wheel_speed.w2, wheel_speed.w3, wheel_speed.w4};
        PID_Control(wheelArray.wheels[0].motor_wheel_3508.Speed, ws[0], &wheelArray.wheels[0].wheel_PID);
        PID_Control(wheelArray.wheels[1].motor_wheel_3508.Speed, ws[1], &wheelArray.wheels[1].wheel_PID);
        PID_Control(wheelArray.wheels[2].motor_wheel_3508.Speed, ws[2], &wheelArray.wheels[2].wheel_PID);
        PID_Control(wheelArray.wheels[3].motor_wheel_3508.Speed, ws[3], &wheelArray.wheels[3].wheel_PID);

        dynamic_expect_front = (float)Quintic_GetPos(&front_rising_planner, now);   // 单位MM
        dynamic_expect_rear = (float)Quintic_GetPos(&rear_rising_planner, now);     // 单位MM
        dynamic_expect_front_v = (float)Quintic_GetVel(&front_rising_planner, now); // 单位mm/s
        dynamic_expect_rear_v = (float)Quintic_GetVel(&rear_rising_planner, now);   // 单位mm/s
        dynamic_acceraltion_front = Quintic_GetAcc(&front_rising_planner, now);     // 单位mm/s²
        dynamic_accerlation_rear = Quintic_GetAcc(&rear_rising_planner, now);       // 单位mm/s²
        /* 升降电机位置同步控制 */
        sync_speeds = Control_MotorSync(&Rising.Postion[0],
                                        &Rising.Postion[1],
                                        &Rising.Postion[2],
                                        &Rising.Postion[3],
                                        Rising_Bas_KP, Rising_Compensation_Kp,
                                        distance_to_motor_angle(dynamic_expect_front), // 转换成电机角度
                                        distance_to_motor_angle(dynamic_expect_rear),  // 转换成电机角度
                                        current_sync_mode);

//        PID_Control(Rising.Postion[0].motor_wheel_3508.Speed, sync_speeds[0] + velocity_to_rpm(dynamic_expect_front_v), &Rising.Postion[0].Speed_PID);
//        PID_Control(Rising.Postion[1].motor_wheel_3508.Speed, sync_speeds[1] - velocity_to_rpm(dynamic_expect_front_v), &Rising.Postion[1].Speed_PID);
//        PID_Control(Rising.Postion[2].motor_wheel_3508.Speed, sync_speeds[2] + velocity_to_rpm(dynamic_expect_rear_v), &Rising.Postion[2].Speed_PID);
//        PID_Control(Rising.Postion[3].motor_wheel_3508.Speed, sync_speeds[3] - velocity_to_rpm(dynamic_expect_rear_v), &Rising.Postion[3].Speed_PID);

				PID_Control(Rising.Postion[0].motor_wheel_3508.Speed, sync_speeds[0] , &Rising.Postion[0].Speed_PID);
        PID_Control(Rising.Postion[1].motor_wheel_3508.Speed, sync_speeds[1] , &Rising.Postion[1].Speed_PID);
        PID_Control(Rising.Postion[2].motor_wheel_3508.Speed, sync_speeds[2] , &Rising.Postion[2].Speed_PID);
        PID_Control(Rising.Postion[3].motor_wheel_3508.Speed, sync_speeds[3] , &Rising.Postion[3].Speed_PID);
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
float Feedforward[4] = {5721.42f, -5592.22f, 3909.80f, -5694.56f}; // 前馈补偿值
//float Feedforward[4] = {0.0f, 0.0f, 3909.80f, -5694.56f}; // 前馈补偿值

float acceration_feedforward[4] = {0.0f, 0.0f, 0.0f, 0.0f};        // 加速度前馈值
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
        CAN2_txdata[0] = Motor_Limit(Rising.Postion[0].Speed_PID.pid_out + Feedforward[0]+ acceration_feedforward[0]/G* Feedforward[0]);
        CAN2_txdata[1] = Motor_Limit(Rising.Postion[1].Speed_PID.pid_out + Feedforward[1]+ acceration_feedforward[1]/G* Feedforward[1]);
        CAN2_txdata[2] = Motor_Limit(Rising.Postion[2].Speed_PID.pid_out + Feedforward[2]+ acceration_feedforward[2]/G* Feedforward[2]);
        CAN2_txdata[3] = Motor_Limit(Rising.Postion[3].Speed_PID.pid_out + Feedforward[3]+ acceration_feedforward[3]/G* Feedforward[3]);

        MotorSend(&hcan1, 0x200, CAN1_txdata);
        MotorSend(&hcan2, 0x200, CAN2_txdata);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}
volatile StepState_t step_state = STEP_INIT;          // 初始化上台阶状态为STEP_INIT
volatile StepDownState_t Down_State = STEP_DOWN_INIT; // 初始化下台阶状态为STEP_DOWN_INIT

WheelArray_t wheelArray; // 底盘电机数组
PostionArray_t Rising;   // 升降电机数组

STP_23L_Data Stp_Up_Front; // 前两轮测距模块
STP_23L_Data Stp_Up_Back;  // 后两轮测距模块

float Up_front_height = 200;   // 前轮升高值
float Up_rear_height = 200;    // 后轮升高值
float Back_front_height = 210; // 前轮升高值
float Back_rear_height = 210;  // 后轮升高值
// 这个斜坡可不用
Chassis_Motor_expect expect_angle_3508;                   // 期望角度
Chassis_Motor_expect expect_wheel_3508;                   // 斜坡后角度
int32_t expect_wheel_ramp_3508[4] = {200, 200, 200, 200}; // 电机斜坡

QuinticParam_t front_rising_planner; // 前轮升降轨迹规划器
QuinticParam_t rear_rising_planner;  // 后轮升降轨迹规划器
float target_pos_front = 0.0f;       // 前轮目标位置
float target_pos_rear = 0.0f;        // 后轮目标位置

float threshold_up_first = 180, threshold_up_second = 180;     // 上台阶距离阈值
float threshold_first_down = 200, threshold_second_down = 100; // 下台阶距离阈值
int torque_threshold = 0;                                      // 力矩阈值

int angleflag = 0;                         // 角度测试标志位(用完删除)
int Debug_height_front, Debug_height_rear; // 调试时候使用

float t=0.0f;
TaskHandle_t Rising_Task_handle;
void Rising_Task(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        uint32_t now = xTaskGetTickCount(); // 获取当前系统滴答值
        switch (step_state)                 // 上台阶状态机
        {
        case STEP_FRONT_UP:                         // 运动状态1:前轮上升
            current_sync_mode = SYNC_MODE_2_GROUPS ; // 设置为分组同步模式
            target_pos_front = Up_front_height; // 目标位置设置为上升高度(mm)
            target_pos_rear = Up_rear_height;   // 目标位置设置为上升高度(mm)
            // 当前位置，当前速度，加速度，目标位置，目标速度，目标加速度，持续时间，当前时间
            Quintic_SetTrajectory(&front_rising_planner,
                                  motor_angle_to_distance(Rising.Postion[0].actual_pos), rpm_to_velocity_mm_s(Rising.Postion[0].motor_wheel_3508.Speed), 0, // 单位一致均为mm,速度转换成mm/s
                                  target_pos_front, 0, 0,
                                  1.5, now);
            Quintic_SetTrajectory(&rear_rising_planner,
                                  motor_angle_to_distance(Rising.Postion[2].actual_pos), rpm_to_velocity_mm_s(Rising.Postion[2].motor_wheel_3508.Speed), 0, // 单位一致均为mm，速度转换成mm/s
                                  target_pos_rear, 0, 0,
                                  1.5, now);
            step_state = STEP_MOVE_FORWARD_1;
            break;

        case STEP_MOVE_FORWARD_1:                           // 运动状态2:前进
					vTaskDelay (2000);
            if (Stp_Up_Front.distance < threshold_up_first) // 使用前距离传感器判断是否到达台阶位置
            {
                step_state = STEP_FRONT_DOWN; // 进入收前轮状态
            }
            break;

        case STEP_FRONT_DOWN:                       // 运动状态3:收前轮
            target_pos_front = -10.0f;
						t=0.5f;
             Quintic_SetTrajectory(&front_rising_planner,
                                  motor_angle_to_distance(Rising.Postion[0].actual_pos), rpm_to_velocity_mm_s(Rising.Postion[0].motor_wheel_3508.Speed), 0, // 单位一致均为mm,速度转换成mm/s
                                  target_pos_front, 0, 0,
                                  t, now);
            step_state = STEP_MOVE_FORWARD_2;
            break;

        case STEP_MOVE_FORWARD_2: // 运动状态4:前进

            if (Stp_Up_Back.distance < threshold_up_second) // 使用后距离 传感器判断是否到达台阶位置// 200
            {                                               // step_state = STEP_REAR_DOWN;
                step_state = STEP_REAR_DOWN;
            }
            break;

        case STEP_REAR_DOWN: // 运动状态5:收后轮
            target_pos_rear = -20.0f;
           Quintic_SetTrajectory(&rear_rising_planner,
                                  motor_angle_to_distance(Rising.Postion[2].actual_pos), rpm_to_velocity_mm_s(Rising.Postion[2].motor_wheel_3508.Speed), 0, // 单位一致均为mm，速度转换成mm/s
                                  target_pos_rear, 0, 0,
                                  t, now);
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
						t=0.5f;
            target_pos_rear=Back_rear_height;
				  Quintic_SetTrajectory(&rear_rising_planner,
                                  motor_angle_to_distance(Rising.Postion[2].actual_pos), rpm_to_velocity_mm_s(Rising.Postion[2].motor_wheel_3508.Speed), 0, // 单位一致均为mm，速度转换成mm/s
                                  target_pos_rear, 0, 0,
                                  t, now);
				
            Down_State = STEP_MOVE_BACKWARD_1;
            break;

        case STEP_MOVE_BACKWARD_1:  
					// 运动状态2: 后退
				     if (Stp_Up_Front.distance > threshold_first_down) // 使用前距离传感器判断是否到达台阶位置

            {
                Down_State = STEP_FRONT_RELEASE; // 进入放前轮状态
            }
            break;

        case STEP_FRONT_RELEASE: // 运动状态3: 放前轮
            target_pos_front=Back_front_height;
            Quintic_SetTrajectory(&front_rising_planner,
                                  motor_angle_to_distance(Rising.Postion[0].actual_pos), rpm_to_velocity_mm_s(Rising.Postion[0].motor_wheel_3508.Speed), 0, // 单位一致均为mm,速度转换成mm/s
                                  target_pos_front, 0, 0,
                                  t, now);           
					  Down_State = STEP_MOVE_BACKWARD_2;
            break;

        case STEP_MOVE_BACKWARD_2: // 运动状态4: 继续后退,全部回收
						if(Rising.Postion[0].actual_pos>=distance_to_motor_angle(Back_front_height)){
							vTaskDelay(200);
				     Quintic_SetTrajectory(&rear_rising_planner,
                                  motor_angle_to_distance(Rising.Postion[2].actual_pos), rpm_to_velocity_mm_s(Rising.Postion[2].motor_wheel_3508.Speed), 0, // 单位一致均为mm，速度转换成mm/s
                                  0, 0, 0,
                                  t, now);
             Quintic_SetTrajectory(&front_rising_planner,
                                  motor_angle_to_distance(Rising.Postion[0].actual_pos), rpm_to_velocity_mm_s(Rising.Postion[0].motor_wheel_3508.Speed), 0, // 单位一致均为mm,速度转换成mm/s
                                  0, 0, 0,
                                  t, now); 
						}							
//				Down_State = STEP_DOWN_COMPLETED;
            break;

        case STEP_DOWN_COMPLETED:        // 运动状态6: 下台阶完成，恢复正常行驶
            Down_State = STEP_DOWN_INIT; // 状态复位（需要时手动切回）
            break;

        default:
            break;
        }
        if (angleflag) // 角度测试
        {

			 Quintic_SetTrajectory(&front_rising_planner,
                                  motor_angle_to_distance(Rising.Postion[0].actual_pos), rpm_to_velocity_mm_s(Rising.Postion[0].motor_wheel_3508.Speed), 0, // 单位一致均为mm,速度转换成mm/s
                                  target_pos_front, 0, 0,
                                  1.5, now);
			Quintic_SetTrajectory(&rear_rising_planner,
                                  motor_angle_to_distance(Rising.Postion[2].actual_pos), rpm_to_velocity_mm_s(Rising.Postion[2].motor_wheel_3508.Speed), 0, // 单位一致均为mm，速度转换成mm/s
                                  target_pos_rear, 0, 0,
                                  1.5, now);
            angleflag = 0;
        }
        vTaskDelayUntil(&xLastWakeTime, 1);
    }
}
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
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}
float *Control_MotorSync(Postion_Contrl_t *m1, Postion_Contrl_t *m2,
                         Postion_Contrl_t *m3, Postion_Contrl_t *m4,
                         float Kp, float Kp2,
                         float expect_pos_front, float expect_pos_back,
                         SyncState_t state)
{
    static float speed_outputs[4];                     // 四个电机的速度输出数组
    Postion_Contrl_t *motors[4] = {m1, m2, m3, m4};    // 电机指针数组
    float dir_factors[4] = {1.0f, -1.0f, 1.0f, -1.0f}; // 电机1和电机3正向，电机2和电机4反向

    for (int i = 0; i < 4; i++)
        speed_outputs[i] = 0.0f;
    // 模式1:四轮全同步
    if (state == SYNC_MODE_4_WHEELS)
    {
        float sum_angle = 0.0f;     // 逻辑角度和
        int active_count = 0;       // 有效电机数量
        for (int i = 0; i < 4; i++) // 计算逻辑角度和
        {
            if (motors[i] != NULL)
            {
                sum_angle += dir_factors[i] * motors[i]->actual_pos; // 计算逻辑角度和
                active_count++;                                      // 计算有效电机数量
            }
        }
        if (active_count > 0) // 避免除以零
        {
            float avg_angle = sum_angle / (float)active_count;      // 计算平均逻辑角度
            float base_speed = (expect_pos_front - avg_angle) * Kp; // 计算基准速度
            for (int i = 0; i < 4; i++)                             // 分配到每个电机
            {
                if (motors[i] != NULL) // 确保电机存在
                {
                    float logic_angle = motors[i]->actual_pos * dir_factors[i];    // 计算当前逻辑角度
                    float diff_speed = (expect_pos_front - logic_angle) * Kp2;     // 计算差异速度
                    speed_outputs[i] = (base_speed + diff_speed) * dir_factors[i]; // 最终速度输出
                }
            }
        }
    }
    // 模式2:分组同步
    else if (state == SYNC_MODE_2_GROUPS)
    {
        for (int group = 0; group < 2; group++) // 处理前后两组
        {
            int idx1 = group * 2;                                             // 组内第一个电机索引
            int idx2 = group * 2 + 1;                                         // 组内第二个电机索引
            float target = (group == 0) ? expect_pos_front : expect_pos_back; // 选择目标位置

            int sub_count = 0;        // 有效电机数量
            float sub_sum = 0.0f;     // 逻辑角度和
            if (motors[idx1] != NULL) // 计算逻辑角度和
            {
                sub_sum += motors[idx1]->actual_pos * dir_factors[idx1]; // 计算逻辑角度和
                sub_count++;                                             // 计算有效电机数量
            }
            if (motors[idx2] != NULL) // 计算逻辑角度和
            {
                sub_sum += motors[idx2]->actual_pos * dir_factors[idx2]; // 计算逻辑角度和
                sub_count++;                                             // 计算有效电机数量
            }
            if (sub_count > 0)
            {
                float avg_angle = sub_sum / (float)sub_count; // 计算平均逻辑角度
                float base_speed = (target - avg_angle) * Kp; // 计算基准速度
                for (int i = idx1; i <= idx2; i++)            // 分配到每个电机
                {
                    if (motors[i] != NULL) // 确保电机存在
                    {
                        float logic_angle = motors[i]->actual_pos * dir_factors[i];    // 计算当前逻辑角度
                        float diff_speed = (target - logic_angle) * Kp2;               // 计算差异速度
                        speed_outputs[i] = (base_speed + diff_speed) * dir_factors[i]; // 最终速度输出
                    }
                }
            }
        }
    }
    for (int i = 0; i < 4; i++)
    {
        if (speed_outputs[i] > MAX_TARGET_VEL)
            speed_outputs[i] = MAX_TARGET_VEL;
        else if (speed_outputs[i] < MIN_TARGET_VEL)
            speed_outputs[i] = MIN_TARGET_VEL;
    }
    return speed_outputs;
}
//static void SyncPair_Update(int idx_f, int idx_q, float target, int dirction1, int dirction2) // 升降电机位置同步耦合
//{
//    /* 位置外环：只调用一次位置 PID，得到基准速度目标 */
//    PID_Control(Rising.Postion[idx_f].actual_pos, dirction1 * target, &Rising.Postion[idx_f].Postion_PID);
//    float base_f = Rising.Postion[idx_f].Postion_PID.pid_out;
//    PID_Control(Rising.Postion[idx_q].actual_pos, dirction2 * target, &Rising.Postion[idx_q].Postion_PID);
//    float base_q = Rising.Postion[idx_q].Postion_PID.pid_out;

//    /* 位置差与死区判断 */
//    float pos_f = (float)Rising.Postion[idx_f].actual_pos;
//    float pos_q = (float)Rising.Postion[idx_q].actual_pos;
//    float coupling_f = 0.0f;
//    float coupling_q = 0.0f;
//    // coupling_f = dirction1 * Kcouple * (pos_q + pos_f);
//    // coupling_q = dirction2 * Kcouple * (pos_f + pos_q); /* 对称施加，避免整体偏移 */ 对于这里的处理是因为删去了Kcouple

//    /* 最终速度目标并限幅 */
//    float target_vel_f = clampf_float(base_f + coupling_f, MIN_TARGET_VEL, MAX_TARGET_VEL);
//    float target_vel_q = clampf_float(base_q + coupling_q, MIN_TARGET_VEL, MAX_TARGET_VEL);

//    /* 速度内环：下发到各自速度 PID（一次） */
//    PID_Control(Rising.Postion[idx_f].motor_wheel_3508.Speed, target_vel_f, &Rising.Postion[idx_f].Speed_PID);
//    PID_Control(Rising.Postion[idx_q].motor_wheel_3508.Speed, target_vel_q, &Rising.Postion[idx_q].Speed_PID);
//}
/**
 *  电机输出限幅函数
 * @param total_output 电机输出值
 * @return 限幅后的电机输出值
 */
int16_t Motor_Limit(float total_output)
{
    if (total_output > MAX_TARGET_VEL)
        return MAX_TARGET_VEL;
    if (total_output < MIN_TARGET_VEL)
        return MIN_TARGET_VEL;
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
    const int16_t RC_MIN = RC_Min_Value;
    const int16_t RC_MAX = RC_Max_Value;
    const float SPEED_MIN = -10.0f;
    const float SPEED_MAX = 10.0f;

    // 输入限幅
    if (rc_value < RC_MIN)
        rc_value = RC_MIN;
    else if (rc_value > RC_MAX)
        rc_value = RC_MAX;
    return ((float)(rc_value - RC_MIN) * (SPEED_MAX - SPEED_MIN)) / (RC_MAX - RC_MIN) + SPEED_MIN;
}
