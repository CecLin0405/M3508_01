#ifndef __ANGLE_WRAP_H__
#define __ANGLE_WRAP_H__

#include "Define.h"
#include "pid.h"          /* Gimbal_t 持有 PID_TypeDef */

typedef struct
{
    PID_TypeDef angle_pid;
    PID_TypeDef speed_pid;

    float aim_yaw;                     /* 世界系云台目标角 rad（过渡：第4步搬去 Robo.Yaw_Target） */
    float base_yaw;                    /* 世界系底盘朝向（连续化） */
    float err_yaw;                     /* 云台相对底盘偏角 */
    float joint_now, joint_front;      /* 关节角 rad */
    float target_joint;                /* 位置环目标 rad */
    float torque;                      /* 输出力矩 */
} Gimbal_t;

extern Gimbal_t Gimbal;

void Gimbal_Init(void);
void Gimbal_Task(void *argument);

float Angle_Wrap(float angle);

#endif
