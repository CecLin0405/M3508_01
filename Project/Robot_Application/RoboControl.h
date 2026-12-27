#ifndef __ROBOCONTROL_H__
#define __ROBOCONTROL_H__

#include <stdint.h>

typedef enum
{
    ROBO_CHASSIS_DISABLED = 0,
    ROBO_CHASSIS_FOLLOW,
    ROBO_CHASSIS_SPIN
} Robo_ChassisMode_t;

typedef struct
{
    volatile uint8_t            Enable;         /* 0 失能 / 1 使能 */
    volatile Robo_ChassisMode_t Chassis_Mode;

    volatile float Vx;                          /* 云台系前后 m/s */
    volatile float Vy;                          /* 云台系左右 m/s */
    volatile float Wz;                          /* 底盘目标角速度 rad/s */

    volatile float Yaw_Target;                  /* 云台世界系目标角 rad（仅决策层写入） */
    volatile uint8_t Yaw_Target_Valid;          /* 决策层已锁存目标，云台允许出力 */
} Robo_Control_t;

extern Robo_Control_t Robo;

void RoboControl_Init(void);
void RoboControl_Update(float dt);     /* 1ms 调一次 */

/* 使能前零偏校准调试量（仅 PRE_ENABLE_CALIB_ENABLE=1 时更新，可在 Keil Watch 中观察） */
extern volatile uint8_t Robo_PreCalState;  /* 0=空闲 1=等待静止/采样 2=成功 3=超时沿用旧零偏 4=零偏超上限未采用 */
extern volatile uint8_t Robo_PreCalBlock;  /* bit0=IMU未就绪 bit1=四轮未静止 bit2=gyro x/y偏大 */
extern volatile float   Robo_PreCalBias;   /* 最近一次采到的原始 gyro z 均值(rad/s) */

#endif