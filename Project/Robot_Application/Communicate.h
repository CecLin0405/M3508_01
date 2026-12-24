#ifndef __COMMUNICATE_H__
#define __COMMUNICATE_H__

#include <stdint.h>

/* 遥控器指令快照：控制任务只读这里，不再直接解码原始通道 */
typedef struct
{
    float vx_norm;        /* 左摇杆 ch3，前后方向，归一化 -1.0 ~ 1.0 */
    float vy_norm;        /* 左摇杆 ch4，左右方向，归一化 -1.0 ~ 1.0 */
    float yaw_rate_norm;  /* 右摇杆 ch1，偏航角速度，归一化 -1.0 ~ 1.0 */
    int8_t switch_level;  /* ch5 拨杆：I6X_SW_UP / I6X_SW_MID / I6X_SW_DOWN */
} Remote_Command_t;

/* 最新遥控快照：只由 Communicate_Task 写；其它任务统一用 Remote_GetCmd() 原子读取 */
extern Remote_Command_t Remote_Cmd;

/* 原子读取一份完整快照，避免控制任务读到"更新到一半"的多字段组合 */
void Remote_GetCmd(Remote_Command_t *out);

void Communicate_Init(void);
void Communicate_Task(void *argument);

#endif
