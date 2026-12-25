#include "pid.h"
#include "DWT.h"

/**
 * @brief PID前馈位置式计算
 *
 * @param PID数据结构体
 */
void PID_Position_Calculate(PID_Struct_TypeDef *PID_Struct, float Target, float Feedback)
{ 
    /*===| 赋值+输入低通滤波 |===*/
    PID_Struct->Target = PID_Struct->Targer_LowPass_K * Target + (1 - PID_Struct->Targer_LowPass_K) * PID_Struct->Target_Last;
    PID_Struct->Feedback = Feedback;
    
	/*===| 计算误差 |===*/
	PID_Struct->Error = PID_Struct->Target - PID_Struct->Feedback;
    
    /*===| 计算各部分输出 |===*/
    PID_Struct->K_Output =  PID_Struct->Kp * PID_Struct->Error;
    PID_Struct->I_Output += PID_Struct->Ki * PID_Struct->Error * DWT_GetDeltaT(&PID_Struct->DWT_Count) * 1000.0f;   //Ki->每1的误差每1msI累积量
    PID_Struct->D_Output =  PID_Struct->Kd * (PID_Struct->Error - PID_Struct->Error_Last);
    PID_Struct->F_Output =  PID_Struct->Kf * PID_Struct->Target;
    
	/*===| 积分输出限幅 |===*/
	if(PID_Struct->I_Output >  PID_Struct->I_Output_Max && PID_Struct->I_Output_Max != 0)	PID_Struct->I_Output =  PID_Struct->I_Output_Max;
	if(PID_Struct->I_Output < -PID_Struct->I_Output_Max && PID_Struct->I_Output_Max != 0)	PID_Struct->I_Output = -PID_Struct->I_Output_Max;
    
	/*===| 计算总输出 |===*/
	PID_Struct->Output = PID_Struct->K_Output + PID_Struct->I_Output + PID_Struct->D_Output + PID_Struct->F_Output;
    
	
    /*===| 输出限幅 |===*/
	if(PID_Struct->Output >  PID_Struct->Output_Max) PID_Struct->Output =  PID_Struct->Output_Max;
	if(PID_Struct->Output < -PID_Struct->Output_Max) PID_Struct->Output = -PID_Struct->Output_Max;
	
    /*===| 记录误差和输出 |===*/
	PID_Struct->Error_Last = PID_Struct->Error;
	PID_Struct->Target_Last = PID_Struct->Target;
}

/**
 * @brief PID增量式计算
 *
 * @param PID数据结构体
 */
void PID_Incress_Calculate(PID_Struct_TypeDef *PID_Struct, float Target, float Feedback)
{ 
	/*===| 计算误差 |===*/
    PID_Struct->Error_Last_Last = PID_Struct->Error_Last;
    PID_Struct->Error_Last = PID_Struct->Error;
	PID_Struct->Error = Target - Feedback;
    
    /*===| 计算各部分输出 |===*/
    PID_Struct->Output += PID_Struct->Kp * (PID_Struct->Error - PID_Struct->Error_Last)
                        + PID_Struct->Ki * PID_Struct->Error
                        + PID_Struct->Kd * (PID_Struct->Error - 2 * PID_Struct->Error_Last + PID_Struct->Error_Last_Last);
    
    /*===| 输出限幅 |===*/
	if(PID_Struct->Output >  PID_Struct->Output_Max)	PID_Struct->Output =  PID_Struct->Output_Max;
	if(PID_Struct->Output < -PID_Struct->Output_Max)	PID_Struct->Output = -PID_Struct->Output_Max;
}

/**
 * @brief PID运行状态清零（保留Kp/Ki/Kd/Kf与限幅参数）
 *
 * @param PID结构体
 */
void PID_Reset(PID_Struct_TypeDef *PID_Struct)
{
    /* 下一次计算从当前DWT计数开始，避免复位后第一拍dt包含上电至今的时间 */
    PID_Struct->DWT_Count = DWT_GetCount();

    PID_Struct->Target = 0.0f;
    PID_Struct->Target_Last = 0.0f;
    PID_Struct->Feedback = 0.0f;

    PID_Struct->Error = 0.0f;
    PID_Struct->Error_Last = 0.0f;
    PID_Struct->Error_Last_Last = 0.0f;

    PID_Struct->K_Output = 0.0f;
    PID_Struct->I_Output = 0.0f;
    PID_Struct->D_Output = 0.0f;
    PID_Struct->F_Output = 0.0f;
    PID_Struct->Output = 0.0f;
}

/**
 * @brief PID参数初始化
 *
 * @param PID结构体
 * @param Kp, Ki, Kd, Kf, I_Output_Max, Output_Max
 */
void PID_Init(PID_Struct_TypeDef *PID_Struct, float Kp, float Ki, float Kd, float Kf, float I_Output_Max, float Output_Max)
{
    PID_Struct->Kp = Kp;
    PID_Struct->Ki = Ki;
    PID_Struct->Kd = Kd;
    PID_Struct->Kf = Kf;
    PID_Struct->I_Output_Max = I_Output_Max;
    PID_Struct->Output_Max = Output_Max;
    PID_Struct->Targer_LowPass_K = 1;

    PID_Reset(PID_Struct);
}

