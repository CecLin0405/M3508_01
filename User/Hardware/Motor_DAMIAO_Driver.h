#ifndef __Motor_DAMIAO_Driver__
#define __Motor_DAMIAO_Driver__

#include "main.h"
#include "pid.h"

/*===| 达妙相关驱动 |===*/
#define P_MIN   -3.1415926f  // 上位机PMAX设置
#define P_MAX   3.1415926f  
#define V_MIN   -30  // 上位机VMAX设置
#define V_MAX   30   
#define KP_MIN  0    
#define KP_MAX  500  
#define KD_MIN  0    
#define KD_MAX  5    
#define T_MIN   -16384  // 上位机PMAX设置
#define T_MAX   16384 

// #define PI 3.1415926f

#define MOTOR_MASTER_ID 0x06   // 记得按实际ID修改 上位机CAN_ID
#define MOTOR_FEEDBACK_ID 0x106 // 记得按实际ID修改 上位机Master_ID

#define OFFLINE_TICKS   50    // 50ms 无反馈判掉线
#define ENABLE_TIMEOUT  100   // 100ms 使能状态机超时
#define MOTOR_DISABLE_RESEND_TICKS 10U /**/

#define MOTOR_POSITION_MAX_RAD  (PI) // 电机位置最大值（弧度）

/*设置电机数据结构体*/
typedef struct
{
	float Angle, Angle_Last, Total_Angle, Total_Angle_Offset; // 机械角度(0~360 deg)
	int16_t Round;                         // 圈数
	float Speed_RPM;                       // 转速(rpm)
	float Torque;                          // 扭矩
	uint8_t Temperature;                   // 电机温度
	int16_t Encoder, Encoder_Last;         // 编码器(MIT不使用)
	uint8_t Err_Code;                      // 反馈状态码
	uint32_t Ticker;                        // 通信超时计数器（心跳计数）有动静清零，没有动静自增，超时电机失能（0）然后清零重数
	uint8_t If_Online; // Ticker自增超时清0 // 在线/正常标志位 是否使能，而motor_fault是反馈帧故障标志位，二者功能不同
}Motor_Data_StructTypeDef;

//电机状态机
typedef enum
{
	MOTOR_STATE_DISABLED = 0,    /* 没有使能许可，电机必须失能 */
	MOTOR_STATE_WAIT_ENABLE,     // 准备发使能帧
	MOTOR_STATE_ENABLING,        // 使能帧已发，等待电机反馈确认（Err_Code = 1）
	MOTOR_STATE_NORMAL,          // 电机正常工作状态，周期发MIT控制帧
	MOTOR_STATE_ERROR            // 异常，先请错，再失能，重置，然后重新使能
}Motor_StateTypeDef;

// 电机控制结构体
typedef struct
{
  float target_position; // 目标位置
  float target_velocity; // 目标速度
  float target_torque;   // 目标扭矩
  float target_kp;       // 目标位置环增益
  float target_kd;       // 目标速度环增益
  PID_TypeDef angle_pid; // 位置环（外环）
  PID_TypeDef speed_pid; // 角度环（内环） 	
}Motor_Control_StructTypeDef;

extern Motor_Data_StructTypeDef Motor;
extern volatile uint8_t motor_fault; // 1故障
extern Motor_Control_StructTypeDef Motor_control; // 电机控制结构体

void CAN_Send_Data_STD(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID, uint8_t *Data);
void J4310_Init(FDCAN_HandleTypeDef *hfdcan);

void Motor_DM_CMD_Enable(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID);
void Motor_DM_CMD_Disable(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID);
void Motor_DM_CMD_SetZero(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID);
void Motor_DM_CMD_ClearErr(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID);

void Motor_DM_CMD_MIT(FDCAN_HandleTypeDef* hfdcan,uint16_t CAN_ID, float _pos, float _vel,float _KP, float _KD, float _torq);
void Motor_DM_CMD_Position(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID, float Position, float Speed);
void Motor_DM_CMD_Speed(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID, float Speed);

void Motor_DM_Storage_Data(uint8_t *Data, Motor_Data_StructTypeDef *Motor_Data_Struct);

void Motor_DM1to4_Storage_Data(uint8_t *Data, Motor_Data_StructTypeDef *Motor_Data_Struct);
void Motor_DM1to4_SendCurrent(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID, int16_t ID1_Currnet, int16_t ID2_Currnet, int16_t ID3_Currnet, int16_t ID4_Currnet);
void Motor_DM1to4_ClearErr(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID);

float DM_uint_to_float(int x_int, float x_min, float x_max, int bits);
int DM_float_to_uint(float x, float x_min, float x_max, int bits);

void Motor_Timer_1ms(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID, Motor_Control_StructTypeDef *Motor_Control, uint8_t enable_request);

#endif
