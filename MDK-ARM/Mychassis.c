#include "Mychassis.h"
#include "STP-23L.h"
#include <math.h>
#include "mecanum.h"
#include "kalman.h"
#include "step.h"
#include "Conversion.h"
#include "Chassis_Control.h"
#include "Callback.h"
#include "usb_trans.h" 
#include "comm.h"
#include "dataFrame.h"
#include "data_poll.h"
#include "comm_stm32_hal_middle.h"
#include "usbd_cdc_if.h"

RobotStatusFeedback_t status_feedback; // 状态反馈结构体
PC_Control_t pc_control;    		// PC控制结构体
uint8_t  myUsbRxData[64] = { 0 };   // 接收到的数据
uint16_t myUsbRxNum = 0;            // 接收到的字节数
uint8_t usart4_dma_buff[30];		// 遥控器接收缓冲区
uint8_t STP6_Data[194], STP2_Data[194];    // stp-23l上台阶数据缓存区
UART_DataPack RemoteData;                  // 将串口接收的数据存到这里
Remote_Handle_t Remote_Control;            // 取出遥控器数据
extern SemaphoreHandle_t remote_semaphore; // 遥控器信号量 
TaskHandle_t Chassis_handle;
void Chassis(void *pvParameters)
{
	USB_CDC_Init(USB_CDC_callback,NULL,NULL);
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
TrajectoryState_t jectory_Front, jectory_Rear; // 升降轨迹位置速度加速度
float sync_speeds[4];                          // 同步后的速度指针数组
SyncGain_t Front = {0.05f, 0.25f};             // 同步控制比例系数
SyncGain_t Back = {0.05f, 0.25f};              // 同步控制比例系数
uint8_t mode_flag = 0;                         // 模式标志位
TaskHandle_t PID_Task_handle;
void PID_Task(void *pvParameters)
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    Mecanum_Init(&chassis_config, 0.076f, 0.69573f, 0.584f); // 初始化底盘参数(轮子半径(m)，x轴距离(m)，y轴距离(m)）
    for (;;)
    {
        uint32_t now = xTaskGetTickCount();
        /* 底盘电机PID控制 */
        if (mode_flag == 0)
        {
            local_cmd = pc_control.velocity;
        }
        else
        {
            local_cmd = climb_cmd;
        }
        // Chassis_Update_Control(&chassis_config, &speed_cmd, &wheelArray);
        Chassis_Update_Control(&chassis_config, &local_cmd, &wheelArray);
        /* 获取轨迹规划 */
        Quintic_GetFullState(&robot_climb.planner_front, now, &jectory_Front); // 获取前轮升降轨迹状态
        Quintic_GetFullState(&robot_climb.planner_rear, now, &jectory_Rear);   // 获取后轮升降轨迹状态
        /* 升降电机位置同步控制 */
        Control_MotorSync_Optimized(sync_speeds, &Rising, Front, Back,
                                    distance_to_motor_angle(jectory_Front.pos * 1000.0f) + Rising.Postion[0].pos_offset, // 转换成电机角度
                                    distance_to_motor_angle(jectory_Rear.pos * 1000.0f),                                 // 转换成电机角度
                                    current_sync_mode);
        PID_Control(Rising.Postion[0].motor_wheel_3508.Speed, sync_speeds[0] + velocity_to_rpm(jectory_Front.vel), &Rising.Postion[0].Speed_PID); // TODO加上规划速度
        PID_Control(Rising.Postion[1].motor_wheel_3508.Speed, sync_speeds[1] + velocity_to_rpm(jectory_Front.vel), &Rising.Postion[1].Speed_PID);
        PID_Control(Rising.Postion[2].motor_wheel_3508.Speed, sync_speeds[2] + velocity_to_rpm(jectory_Rear.vel), &Rising.Postion[2].Speed_PID);
        PID_Control(Rising.Postion[3].motor_wheel_3508.Speed, sync_speeds[3] + velocity_to_rpm(jectory_Rear.vel), &Rising.Postion[3].Speed_PID);

        Odometry_UpdateFromRPMs(&chassis_config,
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
        CAN2_txdata[0] = Motor_Limit(Rising.Postion[0].Speed_PID.pid_out + Feedforward[0] + acceration_feedforward[0] / G * Feedforward[0]);
        CAN2_txdata[1] = Motor_Limit(Rising.Postion[1].Speed_PID.pid_out + Feedforward[1] + acceration_feedforward[1] / G * Feedforward[1]);
        CAN2_txdata[2] = Motor_Limit(Rising.Postion[2].Speed_PID.pid_out + Feedforward[2] + acceration_feedforward[2] / G * Feedforward[2]);
        CAN2_txdata[3] = Motor_Limit(Rising.Postion[3].Speed_PID.pid_out + Feedforward[3] + acceration_feedforward[3] / G * Feedforward[3]);

        if (MotorSend(&hcan1, 0x200, CAN1_txdata) != HAL_OK)
        {
            // 发送失败处理
        }
        if (MotorSend(&hcan2, 0x200, CAN2_txdata) != HAL_OK)
        {
            // 发送失败处理
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}
SyncState_t current_sync_mode = SYNC_MODE_2_GROUPS; // 同步状态
WheelArray_t wheelArray;                            // 底盘电机数组
PostionArray_t Rising;                              // 升降电机数组
float target_pos_front = 0.0f;                      // 前轮目标位置
ClimbingRobot_t robot_climb;                        // 机器人攀爬系统管理器句柄
float target_pos_rear = 0.0f;                       // 后轮目标位置
int angleflag = 0;                                  // 角度测试标志位(用完删除)
SlidingWindow_t TorqueWindow;                       // 力矩滑动窗口滤波器
TaskHandle_t Rising_Task_handle;
void Rising_Task(void *pvParameters)
{
    robot_climb.current_mode = MODE_IDLE;
    robot_climb.up_state = UP_STATE_IDLE;
    robot_climb.down_state = DOWN_STATE_IDLE;
    robot_climb.config.lift_height_front = 210.0f;    // 上台阶前轮高度
    robot_climb.config.lift_height_rear = 210.0f;     // 上台阶后轮高度
    robot_climb.config.drop_height_front = 220.0f;    // 下台阶前轮复位高度
    robot_climb.config.drop_height_rear = 220.0f;     // 下台阶后轮复位高度
    robot_climb.config.dist_threshold_front = 190.0f; // 上台阶前轮距离阈值
    robot_climb.config.dist_threshold_rear = 200.0f;  // 上台阶后轮距离阈值
    robot_climb.config.torque_limit = 1000.0f;        // 力矩限制值(待测值)
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        uint32_t now = xTaskGetTickCount(); // 获取当前系统滴答值
        if (robot_climb.current_mode != robot_climb.last_mode)
        {
            Enter_State_Handler(&robot_climb.current_mode);
            robot_climb.last_mode = robot_climb.current_mode; // 更新同步
        }
        switch (robot_climb.current_mode)
        {
        case MODE_IDLE:
            // TODO: 进入状态函数
            // TODO：更新状态函数,返回期望进入状态
            if (angleflag)
            {
                robot_climb.current_mode = MODE_TEST_ANGLE;
            }
            break;
        case MODE_WALK:
            break;
        case MODE_CLIMB_UP:
            FSM_ClimbUp_Handler(now);
            break;
        case MODE_CLIMB_DOWN:
        {
            FSM_ClimbDown_Handler(now);
        }
        break;
        case MODE_TEST_ANGLE:
            UpdateMotorTrajectory(&robot_climb.planner_front, 0, target_pos_front, 1.5f, now);
            UpdateMotorTrajectory(&robot_climb.planner_rear, 2, target_pos_rear, 1.5f, now);
            angleflag = 0;
            robot_climb.current_mode = MODE_IDLE;
            break;
        }
        vTaskDelayUntil(&xLastWakeTime, 1);
    }
}

PackControl_t recv_pack;
uint8_t recv_buff[20] = {0};
float rocker_filter[4] = {0};

Speed_Cmd_t speed_cmd, local_cmd,climb_cmd = {0};
TaskHandle_t Remote_handle;          // 状态机调度器
void Remote_Task(void *pvParameters) // 一个遥控器调试用任务
{
    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        // 走斜坡
        if (pc_control.mode == 1)
        {
            mode_climb_init();
            pc_control.mode = 0;
        }
        // 上台阶模式
        else if (pc_control.mode == 2)
        {
            mode_walk_init();
            pc_control.mode = 0;
        }
//        if (pc_control.climb_mode == 1)
//        {
//            robot_climb.last_mode = robot_climb.current_mode; // 先保存当前模式
//            robot_climb.current_mode = MODE_CLIMB_UP;
//            robot_climb.config.step_height = pc_control.step_height;
//            // 根据台阶高度设置不同参数
//            if (pc_control.step_height == 0) // 200mm台阶
//            {
//                robot_climb.config.lift_height_front = 210.0f;
//                robot_climb.config.lift_height_rear = 210.0f;
//                robot_climb.config.drop_height_front = 220.0f;
//                robot_climb.config.drop_height_rear = 220.0f;
//                robot_climb.config.dist_threshold_front = 190.0f;
//                robot_climb.config.dist_threshold_rear = 200.0f;
//            }
//            else if (pc_control.step_height == 1) // 400mm台阶
//            {
//                robot_climb.config.lift_height_front = 410.0f;
//                robot_climb.config.lift_height_rear = 410.0f;
//                robot_climb.config.drop_height_front = 420.0f;
//                robot_climb.config.drop_height_rear = 420.0f;
//                robot_climb.config.dist_threshold_front = 390.0f;
//                robot_climb.config.dist_threshold_rear = 400.0f;
//            }
//			mode_flag = 1;
//            robot_climb.up_state = UP_STATE_LIFT_FRONT;
//            Send_Robot_Status(ROBOT_STATUS_CLIMBING);
//            pc_control.climb_mode = 0;
//        }
        // 正常状态反馈
        MovingAverage_Update(&TorqueWindow, (float)Rising.Postion[2].motor_wheel_3508.TorqueCurrent);
        speed_cmd.Vx = map_to_speed(Remote_Control.Ex);
        speed_cmd.Vy = map_to_speed(Remote_Control.Ey);
        speed_cmd.Omega = map_to_speed(Remote_Control.Eomega);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}

/**
 * @brief 发送机器人状态反馈
 * @param status 机器人状态
 * @param climb_state 上台阶子状态
 */
void Send_Robot_Status(RobotStatus_t status) // 发送机器人状态反馈
{
    status_feedback.head = 0xAB;
    status_feedback.robot_status = (uint8_t)status;
    status_feedback.end = 0xBA;
    CDC_Transmit_FS((uint8_t *)&status_feedback, sizeof(RobotStatusFeedback_t));
}

/**
 * @brief 上台阶状态机处理
 * @param now 当前系统时间戳(毫秒)
 * @note 状态转移流程:
 *      1. LIFT_FRONT: 抬起前轮
 *      2. MOVE_FWD_1: 前进至前轮触台阶
 *      3. LIFT_REAR_AND_FWD: 抬起后轮并前进
 *      4. MOVE_FWD_2: 前进至后轮触台阶
 *      5. LIFT_ALL_DONE: 抬起后轮完成
 *      6. DONE: 状态机完成，返回空闲状态
 */
void FSM_ClimbUp_Handler(uint32_t now)
{
    switch (robot_climb.up_state)
    {
    case UP_STATE_LIFT_FRONT:
        target_pos_front = robot_climb.config.lift_height_front; // mm
        target_pos_rear = robot_climb.config.lift_height_rear;   // mm
        UpdateMotorTrajectory(&robot_climb.planner_front, 0, target_pos_front, 1.5f, now);
        UpdateMotorTrajectory(&robot_climb.planner_rear, 2, target_pos_rear, 1.5f, now);
        robot_climb.up_state = UP_STATE_MOVE_FWD_1;
        break;
    case UP_STATE_MOVE_FWD_1:
        if (Rising.Postion[0].actual_pos >= distance_to_motor_angle(target_pos_front) - ENCODER_RESOLUTION)
        {
            climb_cmd.Vy = 0.1f;
            if (robot_climb.sensor_front.distance < robot_climb.config.dist_threshold_front)
            {
                robot_climb.up_state = UP_STATE_LIFT_REAR_AND_FWD;
            }
        }
        break;
    case UP_STATE_LIFT_REAR_AND_FWD:
        target_pos_front = -10.0f;
        UpdateMotorTrajectory(&robot_climb.planner_front, 0, target_pos_front, 0.5f, now);
        robot_climb.up_state = UP_STATE_MOVE_FWD_2;
        break;
    case UP_STATE_MOVE_FWD_2:
        if (robot_climb.sensor_rear.distance < robot_climb.config.dist_threshold_front)
        {
            robot_climb.up_state = UP_STATE_LIFT_ALL_DONE;
        }
        break;
    case UP_STATE_LIFT_ALL_DONE:
        target_pos_rear = -20.0f;
        UpdateMotorTrajectory(&robot_climb.planner_rear, 2, target_pos_rear, 0.5f, now);
        robot_climb.up_state = UP_STATE_DONE;
        break;
    case UP_STATE_DONE:
        Send_Robot_Status(ROBOT_STATUS_CLIMB_DONE);
        robot_climb.up_state = UP_STATE_IDLE;
        robot_climb.current_mode = MODE_IDLE;
        climb_cmd.Vy = 0.0f;
        mode_flag = 0;
        Send_Robot_Status(ROBOT_STATUS_NORMAL);
        break;
    default:
        break;
    }
}
/**
 *  下台阶状态机处理函数
 * @param now 当前系统时间 (ms)
 * @note 状态转移流程:
 *     1. BACK_TO_EDGE: 后退至边缘，检测力矩
 *     2. DROP_REAR: 放下后轮
 *     3. BACK_MID: 继续后退，检测前轮距离
 *     4. DROP_FRONT: 放下前轮
 *     5. BACK_FINAL: 完全后退并复位
 *     6. DONE: 状态机完成，返回空闲状态
 */
void FSM_ClimbDown_Handler(uint32_t now)
{
    switch (robot_climb.down_state)
    {
    case DOWN_STATE_BACK_TO_EDGE:
        // 检测力矩判断条件
        if (TorqueWindow.filtered_val < 0.0f) // 改成测量值
        {
            robot_climb.down_state = DOWN_STATE_DROP_REAR;
        }
        break;
    case DOWN_STATE_DROP_REAR:
        target_pos_rear = robot_climb.config.drop_height_rear;
        UpdateMotorTrajectory(&robot_climb.planner_rear, 2, target_pos_rear, 1.0f, now);
        robot_climb.down_state = DOWN_STATE_BACK_MID;
        break;
    case DOWN_STATE_BACK_MID:
        if (robot_climb.sensor_front.distance > robot_climb.config.dist_threshold_rear)
        {
            robot_climb.down_state = DOWN_STATE_DROP_FRONT;
        }
        break;
    case DOWN_STATE_DROP_FRONT:
        target_pos_front = robot_climb.config.drop_height_front;
        UpdateMotorTrajectory(&robot_climb.planner_front, 0, target_pos_front, 1.0f, now);
        robot_climb.down_state = DOWN_STATE_BACK_FINAL;
        break;
    case DOWN_STATE_BACK_FINAL:
        if (Rising.Postion[2].actual_pos >= distance_to_motor_angle(robot_climb.config.drop_height_front))
        {
            robot_climb.down_state = DOWN_STATE_DONE;
            // UpdateMotorTrajectory(&robot_climb.planner_front, 0,0.0f, 1.5f, now);
            // UpdateMotorTrajectory(&robot_climb.planner_rear,  2,0.0f,  1.5f, now);
            // robot_climb.down_state = DOWN_STATE_DONE;
            break;
        }
        break;
    case DOWN_STATE_DONE:
        robot_climb.down_state = DOWN_STATE_IDLE;
        robot_climb.current_mode = MODE_IDLE;
        target_pos_front = 0.0f;
        target_pos_rear = 0.0f;
        break;
    default:
        break;
    }
}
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
 * @return 映射后的速度值，范围为-10.0f到10.0f
 */
static float map_to_speed(int16_t rc_value)
{
    const int16_t RC_MIN = RC_Min_Value;
    const int16_t RC_MAX = RC_Max_Value;
    const float SPEED_MIN = -1.0f;
    const float SPEED_MAX = 1.0f;

    // 输入限幅
    if (rc_value < RC_MIN)
        rc_value = RC_MIN;
    else if (rc_value > RC_MAX)
        rc_value = RC_MAX;
    return ((float)(rc_value - RC_MIN) * (SPEED_MAX - SPEED_MIN)) / (RC_MAX - RC_MIN) + SPEED_MIN;
}
float MovingAverage_Update(SlidingWindow_t *window, float new_val)
{
    if (window == NULL)
        return 0.0f;

    window->sum -= window->data[window->head];
    window->data[window->head] = new_val;
    window->sum += new_val;
    window->head = (window->head + 1) % WINDOW_SIZE;
    if (window->head == 0)
        window->is_full = 1;
    window->filtered_val = window->sum / WINDOW_SIZE;
    return window->filtered_val;
}
void Rocker_Filter(PackControl_t *data)
{
    float alpha = 0.6f;

    for (int i = 0; i < 4; i++)
    {
        rocker_filter[i] = alpha * data->rocker[i] +
                           (1.0f - alpha) * rocker_filter[i];

        data->rocker[i] = rocker_filter[i];
    }
}
void MyRecvCallback(uint8_t *src, uint16_t size, void *user_data)
{
    memcpy(&recv_buff, src, size);
    memcpy(&recv_pack, recv_buff, sizeof(recv_pack));
    Rocker_Filter(&recv_pack);
}
CommPackRecv_Cb recv_cb = MyRecvCallback;
void Move_Task(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();
    g_comm_handle = Comm_Init(&huart5);
    RemoteCommInit(NULL);
    register_comm_recv_cb(recv_cb, 0x01, &recv_pack);
    for (;;)
    {

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(2));
    }
}
