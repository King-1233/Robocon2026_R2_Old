#include "motorEx.h"

uint32_t Wheel_Recv(Wheel_t* wheel, CAN_HandleTypeDef *hcan, uint32_t ID, uint8_t* buf)
{
    // 1. 检查 CAN 接口和 ID 是否匹配
    if(hcan->Instance == wheel->hcan->Instance && ID == wheel->ID)
    {
        // 2. 解析 CAN 数据到电机基础结构体
        // 注意：这里使用你的 motor_wheel_3508 字段
        RM3508_Receive(&(wheel->motor_wheel_3508), buf); 

        // 3. 零位校准 (第一次接收到数据时记录 offset)
        if(!wheel->ready)
        {
            wheel->ready = 1;
            wheel->offset = wheel->motor_wheel_3508.Angle; // motor_wheel_3508.Angle 是新接收到的原始角度
        }
        
        // 4. 计算实际相对位置
        wheel->actual_pos = wheel->motor_wheel_3508.Angle - wheel->offset;
        
        return 1; // 成功处理
    }
    return 0; // 未匹配
}

uint32_t Rising_Recv(Postion_Contrl_t* wheel, CAN_HandleTypeDef *hcan, uint32_t ID, uint8_t* buf)
{
    // 1. 检查 CAN 接口和 ID 是否匹配
    if(hcan->Instance == wheel->hcan->Instance && ID == wheel->ID)
    {
        // 2. 解析 CAN 数据到电机基础结构体
        // 注意：这里使用你的 motor_wheel_3508 字段
        RM3508_Receive(&(wheel->motor_wheel_3508), buf); 

        // 3. 零位校准 (第一次接收到数据时记录 offset)
        if(!wheel->ready)
        {
            wheel->ready = 1;
            wheel->offset = wheel->motor_wheel_3508.Angle; // motor_wheel_3508.Angle 是新接收到的原始角度
        }
        
        // 4. 计算实际相对位置
        wheel->actual_pos = wheel->motor_wheel_3508.Angle - wheel->offset;
        
        return 1; // 成功处理
    }
    return 0; // 未匹配
}
