#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>
#include "Define.h"
#include "pid.h"          /* PID_Struct_TypeDef 由应用层持有 */

typedef struct
{
    PID_Struct_TypeDef speed_pid;      /* 每个轮子一个速度环 */
    float       target_rpm;            /* 逆解结果 */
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

#endif
