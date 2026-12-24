#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>
#include "Define.h"

typedef enum
{
    CHASSIS_MODE_DISABLED = 0,  /* 下档：失能 */
    CHASSIS_MODE_ENABLED,       /* 中档：使能 */
    CHASSIS_MODE_SPIN           /* 上档：小陀螺 */
} ChassisMode_t;

typedef struct 
{
    struct
    {
        float vx;
        float vy;
        float w; 
    }cmd;
    struct
    {
        float vx_body;
        float vy_body;
    }convert; 
}CHASSIS_SPEED;

extern CHASSIS_SPEED chassis_speed;

void Chassis_Init(void);
void Chassis_Task(void *argument);

void Chassis_ConvertVelocity(float vx_raw, float vy_raw);
void Chassis_SetVelocity(float vx, float vy, float w);
ChassisMode_t Chassis_GetMode(void);
int8_t Chassis_GetSpinDir(void);   /* 小陀螺方向：+1 正向，-1 反向 */
void Chassis_UpdateMode(int8_t sw_level);

#endif // CHASSIS_H
