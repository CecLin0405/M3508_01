#ifndef __M3508_H__
#define __M3508_H__

#include <stdint.h>
#include "fdcan.h"
#include "pid.h"

// 定义DLC
#define CAN_DATA_COUNT 8
// 定义机械角度范围（一圈 8192 个刻度）
#define ANGLE_RANGE 8192
// 定义电流给定值范围
#define TARGET_CURRENT_MAX 16384
#define TARGET_CURRENT_MIN -16384

#define MOTOR_NUM 4
#define MOTOR_ID_1 1
#define MOTOR_ID_2 2
#define MOTOR_ID_3 3
#define MOTOR_ID_4 4

/* 电流量纲换算。
 * 电调满量程 16384 ↔ 20 A，所以 1 count = 20/16384 A ≈ 1.22 mA。
 * 控制器内部（PID 的 target / current / total_out 以及 output_current）
 * 统一使用"原始值 count"这一套量纲，安培只用于显示和上位机。
 * 千万不要再拿 ampere 直接去和 count 做误差运算（那正是之前的量纲错位）。 */
#define CURRENT_AMP_FULL_SCALE  20.0f
#define CURRENT_RAW_FULL_SCALE  16384.0f
#define CURRENT_RAW_TO_AMP(r)   ((r) * (CURRENT_AMP_FULL_SCALE / CURRENT_RAW_FULL_SCALE))
#define CURRENT_AMP_TO_RAW(a)   ((a) * (CURRENT_RAW_FULL_SCALE / CURRENT_AMP_FULL_SCALE))

// 定义电机反馈数据结构体
typedef struct
{
    float angle_degree;        // 机械角度(0~360 deg)
    float speed_rpm;           // 转速(rpm)
    float current_ampere;      // 电流(-20~20 A)，只用于显示/上位机
    int16_t current_raw;       // 电流原始值(-16384~16384)，PID 环一律用这个量纲
    uint8_t temp;              // 温度(°C)
    uint8_t motor_state;       // 电机状态
} M3508_Feedback;

// 定义电机控制结构体
typedef struct 
    {
        uint8_t motor_ID;         // 电机ID		  
        float target_speed_rpm;   // 上位机下发的目标速度
        int16_t output_current;   // 最终传给电机的目标电流（-16384~0~16384）
        M3508_Feedback feedback;  // 电机反馈数据
        PID_TypeDef speed_pid;    // 速度环（外环）
				//PID_TypeDef current_pid;  // 电流环（内环）
			
}M3508_Motor;
		
extern M3508_Motor motors[MOTOR_NUM];

// M3508电机初始化函数
void M3508_Init(FDCAN_HandleTypeDef *hfdcan);

// M3508电机解包函数
void M3508_Decode(uint8_t *rx_data, M3508_Motor *motor);

// M3508电机驱动函数
void M3508_Voltage_SendAll(FDCAN_HandleTypeDef *hfdcan, M3508_Motor *motor, uint8_t num);


#endif