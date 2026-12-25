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

    volatile float Yaw_Target;                  /* 云台世界系目标角 rad（摇杆积分） */
} Robo_Control_t;

extern Robo_Control_t Robo;

void RoboControl_Init(void);
void RoboControl_Update(float dt);     /* 1ms 调一次 */
void Robo_SetYawTarget(float yaw);     /* 模式切换时由 Gimbal 重新同步目标 */

#endif