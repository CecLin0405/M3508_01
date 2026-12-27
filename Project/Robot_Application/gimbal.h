#ifndef __GIMBAL_H__
#define __GIMBAL_H__

#include <stdint.h>
#include "Define.h"
#include "pid.h"          /* Gimbal_t 持有 PID_Struct_TypeDef */

typedef struct
{
    PID_Struct_TypeDef angle_pid;
    PID_Struct_TypeDef speed_pid;

    float base_yaw;                    /* 世界系底盘朝向（连续化） */
    float world_yaw;                   /* 云台世界系 Yaw = base_yaw + 关节相对角（连续化） */
    float err_yaw;                     /* 云台世界系 Yaw 目标误差 = Robo.Yaw_Target - base_yaw */
    float joint_now;                   /* 关节角 rad */
    float joint_front;                 /* 关节机械零位 rad */
    float target_joint;                /* 位置环目标 rad */
    float torque;                      /* 输出力矩 */

    /* 世界系稳像 / 底盘角速度前馈（调试用） */
    float base_rate;                   /* 底盘 yaw 角速度 rad/s */
    float joint_vel;                   /* 关节角速度 rad/s */
    float world_rate;                  /* 云台世界系角速度 rad/s = joint_vel + base_rate */
    float world_rate_target;           /* 位置环输出的世界系目标角速度 rad/s */
    float joint_rate_target;           /* 减去底盘角速度后的关节目标角速度 rad/s */
} Gimbal_t;

extern Gimbal_t Gimbal;

void Gimbal_Init(void);
void Gimbal_Task(void *argument);

/* 给决策层/底盘用的小接口 */
float Gimbal_GetErrYaw(void);          /* err_yaw：世界系目标误差（旧跟随接口/调试） */
float Gimbal_GetRelAngle(void);        /* joint_now - joint_front：速度旋转用 */
float Gimbal_GetWorldYaw(void);        /* 当前云台世界系 Yaw（连续化，供决策层锁存目标） */
uint8_t Gimbal_IsReady(void);          /* 姿态与关节合成量已就绪 */

#endif