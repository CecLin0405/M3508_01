#ifndef __MAHONY_H__
#define __MAHONY_H__

#include "main.h"
// 滤波
typedef struct
{
	float n;
	float cnt;
	float sum;
	float average;
	float flag;
}Mahony_Filiter_TypeDef;
// 存放历史数据
typedef struct
{
	float last_0;
	float last_1;
	float last_2;
	float last_3;
	float last_4;
	float last_5;  
	float last_6;  
}Mahony_Last_TypeDef;

typedef struct 
{
	int n;
	Mahony_Last_TypeDef Last[7];
	Mahony_Filiter_TypeDef Mahony_Filiter[3];
    float delta_time;
	// 输入阵营
    float gx,gy,gz;
	float ax,ay,az;
	float last_ez;
	// 数学阵营
    float q0,q1,q2,q3;
    float exInt,eyInt,ezInt;
    float KP1,KP2,KI1,KI2,KD; // PID控制器，1管Pitch和Roll，2管Yaw；D目前未使用
	float pitch,roll,yaw; // 最终输出 
}Mahony_TypeDef;

extern Mahony_TypeDef Mahony_Data;
extern uint8_t motor_flag;
extern uint8_t gimbal_flag;

// 初始化
void Mahony_init(Mahony_TypeDef* m,int n,float time,float KP1, float KP2,float KI1,float KI2,float KD);
// 开机零漂校准
void Mahony_update(Mahony_TypeDef* m,float gx, float gy, float gz, float ax, float ay, float az);
// 第一种解算（目前未使用）
void Mahony_cal(Mahony_TypeDef* m);
// 第二种解算（推荐,但要有DSP库）
void Mahony_arm_math_cal(Mahony_TypeDef* m);
// 集成化，main里只用调这个
void Mahony_exe();

#endif
