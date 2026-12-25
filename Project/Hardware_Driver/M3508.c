// 用于M3508电机集群的解包和驱动

#include "M3508.h"
#include "CAN_Driver.h"
#include "Function.h"

M3508_Motor motors[MOTOR_NUM] = 
{
	{.motor_ID = MOTOR_ID_1, .output_current = 0},
	{.motor_ID = MOTOR_ID_2, .output_current = 0},
	{.motor_ID = MOTOR_ID_3, .output_current = 0},
	{.motor_ID = MOTOR_ID_4, .output_current = 0}
};

// M3508电机解包函数
// 输入CAN接收报文，输出电机结构体中的电机反馈数据
void M3508_Decode(uint8_t *rx_data, M3508_Motor *motor)
{// 预处理，拼接数据
    uint16_t raw_angle   = (uint16_t)(((uint16_t)rx_data[0] << 8) | (uint16_t)rx_data[1]); // 机械角度 0~8191
    int16_t  raw_speed   = (int16_t)(((uint16_t)rx_data[2] << 8) | (uint16_t)rx_data[3]);  // 转速 rpm
    int16_t  raw_current = (int16_t)(((uint16_t)rx_data[4] << 8) | (uint16_t)rx_data[5]);  // 实际转矩电流
    uint8_t  raw_state   = rx_data[7];                                                     // 电机状态

    // 数值缩放（一圈是 8192 个刻度，原来写 8191 会让 360° 附近差 0.04°）
    motor->feedback.angle_degree = (float)raw_angle * (360.0f / 8192.0f);
    motor->feedback.speed_rpm = raw_speed;
    motor->feedback.current_raw = raw_current;
    motor->feedback.current_ampere = CURRENT_RAW_TO_AMP(raw_current);
    motor->feedback.temp = rx_data[6];
    motor->feedback.motor_state = raw_state;
}

// M3508电机驱动函数（电流控制）
// 传入目标电流，自动打包成8字节CAN报文发送
void M3508_Voltage_SendAll(FDCAN_HandleTypeDef *hfdcan, M3508_Motor *motors, uint8_t num, uint16_t CAN_ID)
{
    if ((hfdcan->Instance->CCCR & FDCAN_CCCR_INIT) != 0U)
    {
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    }

    // 准备两个 8 字节存放报文，全部初始化
    uint8_t _200_tx_data[CAN_DATA_COUNT] = {0};

    // 遍历所有电机，进行数据拼包
    for (int i = 0; i < num; i++)
    {// 取出电流,output是PID最终计算值
        int16_t vol = motors[i].output_current;
        // 检查电流并防止溢出，传入电流设为电机目标电流
        if (vol < TARGET_CURRENT_MIN)
        {vol = TARGET_CURRENT_MIN;
        }
        else if (vol > TARGET_CURRENT_MAX)
        {vol = TARGET_CURRENT_MAX;
        }
        // 取出ID
        uint8_t id = motors[i].motor_ID;
        // 计算电机ID对应的偏移量 ID1->0 ID2->2 ID3->4 ID4->6
        uint8_t offset = (id - 1) * 2;
        // 存入对应的数据槽位
        _200_tx_data[offset] = (uint16_t)vol >> 8;       // 高8位
        _200_tx_data[offset + 1] = (uint16_t)vol & 0xFF; // 低8位
        // 非法ID直接进行下一轮
    }

    // CAN发送数据,按需发送,在发送前赋ID
    // 邮箱为空时发送
    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) > 0)
    {
        CAN_Send_Data_STD(hfdcan, CAN_ID, _200_tx_data);
    }
}       
