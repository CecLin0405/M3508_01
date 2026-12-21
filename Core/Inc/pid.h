#ifndef __PID_H
#define __PID_H

// 定义PID结构体
typedef struct 
{float Kp, Ki, Kd;            // PID参数
	float target;               // 目标值
	float current,last_current; // 当前值
	float e, last_e;            // 误差与上次误差
	float p_out, i_out, d_out;  // PID输出
	float total_out;            // 总输出
	float IntegralLimit;        // 积分限幅
	float MaxOutput;            // 输出限幅
	float I_Band;               // 积分分离阈值
}PID_TypeDef;

// PID核心算法
void PID_Calc_Out(PID_TypeDef *pid);
void PID_Calc_In(PID_TypeDef *pid);

#endif
