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
#include "Position.h"
#include "VMC.h"
#include "Mychassis.h"
#include "stdbool.h"
#include "step.h"
#define PI 3.1415926f

/*角度制转化为弧度制*/
#define ANGLE2RAD(x) ((x) / 180.0f * PI)
/*弧度制转换为角度制*/
#define RAD2ANGLE(x) ((x) / PI * 180.0f)
#define GEAR_DIAMETER 66.0f     // 齿轮直径，单位：mm
#define ENCODER_RESOLUTION 8192 // 电机屁股每圈的编码器值
#define GEAR_REDUCTION_RATIO 19 // 电机减速比
#define LPF_ALPHA 0.1f          // 一阶低通滤波系数 (0.0 ~ 1.0)，越小滤波越强但也越滞后
// #define THRESHOLD_DIST_FRONT  120   // 前测距阈值 (mm)
// #define THRESHOLD_DIST_REAR   130   // 后测距阈值 (mm)
#define ERROR_TOLERANCE_ANGLE 1000 // 电机角度误差容忍度
#define TIME_DONE_DELAY_MS 200     // 完成后继续冲刺的时间 (ms)
#define M_PI 3.14159265358979323846f
#define G 9.8f // 重力常数G
#define MAX_TARGET_VEL 16384.0f  // 耦合输出最大值
#define MIN_TARGET_VEL -16384.0f // 耦合输出最小值
#define RC_Max_Value 2047
#define RC_Min_Value -2047

/**
 * @brief RM3508轮子结构体
 */
// 单个轮子的结构体
typedef struct
{
    RM3508_TypeDef motor_wheel_3508; // 电机基础数据
    PID wheel_PID;                   // PID 控制器参数

    // --- 新增的CAN/状态字段 ---
    CAN_HandleTypeDef *hcan; // 指向对应的CAN句柄 (e.g., &hcan1)
    uint32_t ID;             // 电机期望的CAN ID (e.g., 0x201)

    // --- 零位校准/位置计算字段 ---
    int32_t offset;     // 第一次接收到的原始角度值
    uint8_t ready;      // 零位校准标志 (0: 未校准, 1: 已校准)
    int32_t actual_pos; // 减去offset后的实际相对位置 (New!)
} Wheel_t;

// 单个轮子的结构体
typedef struct
{
    RM3508_TypeDef motor_wheel_3508; // 电机相关的定义
    PID Postion_PID;                 // PID 控制器参数
    PID Speed_PID;                    // 速度环PID
                                     // --- 新增的CAN/状态字段 ---
    CAN_HandleTypeDef *hcan;         // 指向对应的CAN句柄 (e.g., &hcan1)
    uint32_t ID;                     // 电机期望的CAN ID (e.g., 0x201)

    // --- 零位校准/位置计算字段 ---
    int32_t offset;     // 第一次接收到的原始角度值
    uint8_t ready;      // 零位校准标志 (0: 未校准, 1: 已校准)
    int32_t actual_pos; // 减去offset后的实际相对位置 (New!)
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
typedef struct
{
    float front_two_wheel_target;
    float rear_two_wheel_target;
} Chassis_Motor_expect; // 电机期望目标

typedef struct
{
    PID expect_vel[4];
} PID_t; // 速度环PID结构体

typedef struct
{
    int idx_f;     // 前一个轮子索引
    int idx_q;     // 后一个轮子索引
    float *target; // 指向对应轮对的期望角度变量
    float ramp;    // 对应该轮对的斜坡参数
} WheelPairCfg_t;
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
    STP,
    STOP,
    REMOTE,
    AUTO,
} ChassisMode;

// 在全局区域添加状态定义
typedef enum
{
    STEP_INIT = 0,       // 初始状态
    STEP_FRONT_UP,       // 四轮上升
    STEP_MOVE_FORWARD_1, // 前轮前进到台阶上方
    STEP_FRONT_DOWN,     // 收回前轮
    STEP_MOVE_FORWARD_2, // 后轮前进到台阶上方
    STEP_REAR_DOWN,      // 收回后轮
    STEP_COMPLETED       // 完成上台阶
} StepState_t;

// 下台阶状态定义
typedef enum
{
    STEP_DOWN_INIT = 0,   // 初始状态
    STEP_MOVE_BACKWARD,   // 后退到台阶下方
    STEP_REAR_RELEASE,    // 放后轮
    STEP_MOVE_BACKWARD_1, // 后退
    STEP_FRONT_RELEASE,   // 放前轮
    STEP_MOVE_BACKWARD_2, // 后退
    STEP_ALL_RETRACT,     // 全部回收
    STEP_DOWN_COMPLETED   // 完成下台阶
} StepDownState_t;

// 虚拟悬挂结构体
typedef struct
{
    int16_t TargetTorque;     // 目标力矩：3号设负值，4号设正值
    float AdmittanceGain;     // 导纳增益：建议从 0.05 开始调试
    int32_t MaxExtensionPos;  // 最大向下伸长角度（绝对坐标）
    int32_t MinRetractionPos; // 最小向上收缩角度（绝对坐标）

    // 运行时变量
    int32_t DynamicTargetPos; // 最终输出给位置PID的目标值
    float FilteredCurrent;    // 滤波后的电流
} VirtualSusp_t;
typedef struct
{
    float Vx;
    float Vy;
    float Omega;
} Speed3D_t;
typedef enum {
    SYNC_MODE_IDLE =0,        // 空闲状态：不进行同步控制
    SYNC_MODE_4_WHEELS = 1,   // 四轮全同步：整体平均值驱动
    SYNC_MODE_2_GROUPS = 2,   // 分组同步：前两轮一组(M1,M2)，后两轮一组(M3,M4)
} SyncState_t;
extern uint8_t STP5_Data[194], STP3_Data[194];
extern int Debug_height_front, Debug_height_rear;
extern QuinticParam_t front_rising_planner; // 前轮升降轨迹规划器
extern QuinticParam_t rear_rising_planner;  // 后轮升降轨迹规划器
extern float target_pos_front ;       // 前轮目标位置
extern float target_pos_rear ;        // 后轮目标位置
extern Speed3D_t Traveling_mode;
extern Chassis_Motor_expect expect_angle_3508; // 期望角度
extern Chassis_Motor_expect expect_wheel_3508; // 斜坡后角度
extern PostionArray_t Rising;
extern WheelArray_t wheelArray;
extern uint8_t usart4_dma_buff[30];
extern uint8_t usart5_dma_buff[104];
extern uint8_t STP6_Data[194], STP2_Data[194];
extern STP_23L_Data Stp_Up_Front,Stp_Up_Back;
extern Speed3D_t Rising_mode, traveling_mode;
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
void Interface_Task(void *pvParameters);
static float map_to_speed(int16_t rc_value);                                                   // 遥控器值映射到速度
static void SyncPair_Update(int idx_f, int idx_q, float target, int dirction1, int dirction2); // 升降电机位置同步耦合
float *Control_MotorSync(Postion_Contrl_t *m1, Postion_Contrl_t *m2,
                         Postion_Contrl_t *m3, Postion_Contrl_t *m4,
                         float Kp, float Kp2,
                         float expect_pos_front, float expect_pos_back,
                         SyncState_t state);
#endif
