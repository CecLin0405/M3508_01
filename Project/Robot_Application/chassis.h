#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>
#include "Define.h"
#include "pid.h"          /* PID_TypeDef 由应用层持有 */

typedef enum
{
    CHASSIS_MODE_DISABLED = 0,  /* 下档：失能 */
    CHASSIS_MODE_ENABLED,       /* 中档：使能 */
    CHASSIS_MODE_SPIN           /* 上档：小陀螺 */
} ChassisMode_t;

typedef struct
{
    PID_TypeDef speed_pid;      /* 每个轮子一个速度环 */
    float       target_rpm;     /* 逆解结果 */
} Chassis_Wheel_t;

typedef struct
{
    Chassis_Wheel_t wheel[4];
    float vx_cmd, vy_cmd, wz_cmd;     /* 调试用：云台系指令 */
    float vx_body, vy_body;           /* 调试用：底盘系速度 */
} Chassis_t;

extern Chassis_t Chassis;

void Chassis_Init(void);
void Chassis_Task(void *argument);

void Chassis_ConvertVelocity(float vx_raw, float vy_raw);
void Chassis_SetVelocity(float vx, float vy, float w);
ChassisMode_t Chassis_GetMode(void);
int8_t Chassis_GetSpinDir(void);   /* 小陀螺方向：+1 正向，-1 反向 */
void Chassis_UpdateMode(int8_t sw_level);

#endif // CHASSIS_H
