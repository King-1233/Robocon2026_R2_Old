#ifndef __MYCHASSIS_H__
#define __MYCHASSIS_H__
#include "CANDrive.h"
#include "can.h"
#include "Task_Init.h"
#include "motor.h"
#include "PID.h"
#include "freertos.h"
#include "FreeRTOS.h"
#include "task.h"
#include "mecanum.h"
#include "queue.h"
#include "semphr.h"
#include "ramp.h"
#include "STP-23L.h"
#include "VMC.h"
#include "stdbool.h"
#include "step.h"
#define PI 3.1415926f
/*角度制转化为弧度制*/
#define ANGLE2RAD(x) ((x) / 180.0f * PI)
/*弧度制转换为角度制*/
#define RAD2ANGLE(x) ((x) / PI * 180.0f)
#define GEAR_DIAMETER 66.0f        // 齿轮直径，单位：mm
#define ENCODER_RESOLUTION 8192    // 电机屁股每圈的编码器值
#define GEAR_REDUCTION_RATIO 19    // 电机减速比
#define LPF_ALPHA 0.1f             // 一阶低通滤波系数 (0.0 ~ 1.0)，越小滤波越强但也越滞后
#define ERROR_TOLERANCE_ANGLE 1000 // 电机角度误差容忍度
#define G 9.8f                     // 重力常数G
#define MAX_TARGET_VEL 16384.0f    // 耦合输出最大值
#define MIN_TARGET_VEL -16384.0f   // 耦合输出最小值
#define RC_Max_Value 2047          // 遥控器最大值
#define RC_Min_Value -2047         // 遥控器最小值
#define WINDOW_SIZE 10  // 窗口大小，可根据传感器采样率调整
typedef struct
{
    float Vx;
    float Vy;
    float Omega;
} Speed_Cmd_t;
/**
 * @brief RM3508轮子结构体
 */
typedef struct
{
    RM3508_TypeDef motor_wheel_3508; // 电机基础数据
    PID wheel_PID;                   // PID 控制器参数
    CAN_HandleTypeDef *hcan;         // 指向对应的CAN句柄 (e.g., &hcan1)
    uint32_t ID;                     // 电机期望的CAN ID (e.g., 0x201)
    int32_t offset;                  // 第一次接收到的原始角度值
    uint8_t ready;                   // 零位校准标志 (0: 未校准, 1: 已校准)
    int32_t actual_pos;              // 减去offset后的实际相对位置 (New!)
} Wheel_t;
typedef struct
{
    RM3508_TypeDef motor_wheel_3508; // 电机相关的定义
    PID Postion_PID;                 // PID 控制器参数
    PID Speed_PID;                   // 速度环PID
    CAN_HandleTypeDef *hcan;         // 指向对应的CAN句柄 (e.g., &hcan1)
    uint32_t ID;                     // 电机期望的CAN ID (e.g., 0x201)
    int32_t offset;                  // 第一次接收到的原始角度值
    uint8_t ready;                   // 零位校准标志 (0: 未校准, 1: 已校准)
    int32_t actual_pos; 
	float pos_offset;
	
} Postion_Contrl_t;
typedef struct
{
    Postion_Contrl_t Postion[4]; // 数组来存放四个轮子的结构体
} PostionArray_t;
// 四个轮子的结构体
typedef struct
{
    Wheel_t wheels[4]; // 数组来存放四个轮子的结构体
} WheelArray_t;
#pragma pack(1)
typedef struct
{
    uint8_t Left_Key_Up : 1;
    uint8_t Left_Key_Down : 1;
    uint8_t Left_Key_Left : 1;
    uint8_t Left_Key_Right : 1;
    uint8_t Left_Switch_Up_or_Left : 1;
    uint8_t Left_Switch_Down_or_Right : 1;
    uint8_t UNUSED1 : 1;
    uint8_t UNUSED2 : 1;

    uint8_t Right_Key_Up : 1;
    uint8_t Right_Key_Down : 1;
    uint8_t Right_Key_Left : 1;
    uint8_t Right_Key_Right : 1;
    uint8_t Right_Switch_Up_or_Right : 1;
    uint8_t Right_Switch_Down_or_Left : 1;
    uint8_t UNUSED3 : 1;
    uint8_t UNUSED4 : 1;
} hw_key_t;

typedef struct
{
    uint8_t head;
    int16_t rocker[4];
    hw_key_t Key;
    uint8_t end;
} UART_DataPack;

typedef struct {
uint8_t head;   
Speed_Cmd_t velocity;
uint8_t mode;
uint8_t end;
} PC_Control_t;

// 状态反馈结构体
typedef enum {
    ROBOT_STATUS_NORMAL = 0,      // 正常状态
    ROBOT_STATUS_CLIMBING = 1,    // 正在上台阶
    ROBOT_STATUS_CLIMB_DONE = 2   // 上台阶完成
} RobotStatus_t;

#pragma pack(1)
typedef struct {
    uint8_t head;           // 帧头 0xAB
    uint8_t robot_status;   // 机器人状态
    uint8_t end;            // 帧尾 0xBA
} RobotStatusFeedback_t;
#pragma pack()

#pragma pack()

typedef struct
{
    int16_t Ex;
    int16_t Ey;
    int16_t Eomega;
    int16_t mode;
    hw_key_t *Key_Control;
    hw_key_t First, Second;
} Remote_Handle_t;
typedef enum
{
    SYNC_MODE_IDLE = 0,     // 空闲状态：不进行同步控制
    SYNC_MODE_4_WHEELS = 1, // 四轮全同步：整体平均值驱动
    SYNC_MODE_2_GROUPS = 2, // 分组同步：前两轮一组(M1,M2)，后两轮一组(M3,M4)
} SyncState_t;
typedef struct
{
    float kp;
    float ki;
    float kd;
    float out_max;
    float i_max;
} PID_Param_t;
typedef struct
{
    float kp_base; // 基准同步增益
    float kp_diff; // 个体修正增益
} SyncGain_t;
// 在全局区域添加状态定义
typedef enum
{
    UP_STATE_IDLE = 0,          // 初始状态
    UP_STATE_LIFT_FRONT,        // 抬前轮
    UP_STATE_MOVE_FWD_1,        // 前进找第一阶
    UP_STATE_LIFT_REAR_AND_FWD, // 抬后轮 (原逻辑中的收前轮阶段结合)
    UP_STATE_MOVE_FWD_2,        // 前进找第二阶
    UP_STATE_LIFT_ALL_DONE,     // 收后轮/完成
    UP_STATE_DONE
} ClimbUpState_t;

// 下台阶子状态
typedef enum {
    DOWN_STATE_IDLE = 0,
    DOWN_STATE_BACK_TO_EDGE,    // 后退到边缘
    DOWN_STATE_DROP_REAR,       // 放后轮
    DOWN_STATE_BACK_MID,        // 继续后退
    DOWN_STATE_DROP_FRONT,      // 放前轮
    DOWN_STATE_BACK_FINAL,      // 完全后退并复位
    DOWN_STATE_DONE
} ClimbDownState_t;
// 统一参数配置结构体
typedef struct {
    float lift_height_front;    // 上台阶前轮高度
    float lift_height_rear;     // 上台阶后轮高度
    float drop_height_front;    // 下台阶前轮复位高度
    float drop_height_rear;     // 下台阶后轮复位高度
    float traj_time_default;    // 默认轨迹时间
    float dist_threshold_front; // 前测距阈值
    float dist_threshold_rear;  // 后测距阈值
    int   torque_limit;         // 力矩阈值
    uint8_t step_height;        // 台阶高度选择: 0=200mm, 1=400mm
} ClimbConfig_t;
// 机器人主模式：互斥控制
typedef enum
{
    MODE_IDLE = 0,   // 空闲/停止
    MODE_WALK,       // 行走模式
    MODE_CLIMB_UP,   // 上台阶模式
    MODE_CLIMB_DOWN, // 下台阶模式
    MODE_TEST_ANGLE  // 测试模式
} RobotMode_t;
// 机器人攀爬系统管理器（核心句柄）
typedef struct {
    RobotMode_t      current_mode;
    RobotMode_t      last_mode;
    ClimbUpState_t   up_state;
    ClimbDownState_t down_state;
    ClimbConfig_t    config;
    uint32_t state_entry_tick;
    QuinticParam_t planner_front;
    QuinticParam_t planner_rear;
    STP_23L_Data sensor_front;
    STP_23L_Data sensor_rear;
} ClimbingRobot_t;
typedef struct {
    float data[WINDOW_SIZE];
    uint16_t head;
    float sum;
    float filtered_val;
    uint8_t is_full;
} SlidingWindow_t;
extern SyncGain_t Front,Back;
extern uint8_t  myUsbRxData[64] ;   // 接收到的数据
extern uint16_t myUsbRxNum;          // 接收到的字节数
extern PC_Control_t pc_control;
extern ClimbingRobot_t robot_climb;// 机器人攀爬系统管理器句柄
extern uint8_t STP5_Data[194], STP3_Data[194];
extern SyncState_t current_sync_mode;
extern Speed_Cmd_t speed_cmd,local_cmd,climb_cmd;
extern float target_pos_front;              // 前轮目标位置
extern float target_pos_rear;               // 后轮目标位置
extern PostionArray_t Rising;
extern WheelArray_t wheelArray;
extern TrajectoryState_t jectory;
extern uint8_t usart4_dma_buff[30];
extern uint8_t STP6_Data[194], STP2_Data[194];
extern TaskHandle_t Chassis_handle;
extern TaskHandle_t Can_Send_handle;
extern TaskHandle_t PID_Task_handle;
extern TaskHandle_t Rising_Task_handle;
extern TaskHandle_t Remote_handle;
extern TaskHandle_t Interface_Task_handle;
int16_t Motor_Limit(float total_output);
void UpdateKey(Remote_Handle_t *xx);             // 遥控器数据更新
float clampf_float(float v, float lo, float hi); // 浮点数限幅
void PID_Task(void *pvParameters);
void Can_Send(void *pvParameters);
void Chassis(void *pvParameters);
void Rising_Task(void *pvParameters);
void Remote_Task(void *pvParameters);
static float map_to_speed(int16_t rc_value); // 遥控器值映射到速度
void FSM_ClimbUp_Handler(uint32_t now);
void FSM_ClimbDown_Handler(uint32_t now);
float MovingAverage_Update(SlidingWindow_t *window, float new_val);
void Send_Robot_Status(RobotStatus_t status);
#endif
