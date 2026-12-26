#include "Communicate.h"
#include "fs_i6x.h"
#include "Define.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>

/* 上电默认安全值：失能、所有速度指令为零 */
Remote_Command_t Remote_Cmd =
{
    .vx_norm = 0.0f,
    .vy_norm = 0.0f,
    .yaw_rate_norm = 0.0f,
    .switch_level = I6X_SW_DOWN
};

/* 通信应用初始化，在调度器启动前由 main 调用 */
void Communicate_Init(void)
{
    Remote_Cmd.vx_norm = 0.0f;
    Remote_Cmd.vy_norm = 0.0f;
    Remote_Cmd.yaw_rate_norm = 0.0f;
    Remote_Cmd.switch_level = I6X_SW_DOWN;
}

/* 原子读取一份快照：临界区内整块拷贝，不会读到更新到一半的组合 */
void Remote_GetCmd(Remote_Command_t *out)
{
    if (out == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    *out = Remote_Cmd;
    taskEXIT_CRITICAL();
}

/*
 * 遥控数据处理任务（1ms）。
 * UART_Driver / FS-i6X 驱动已经在中断中完成收帧、校验并更新 RC_CtrlData，
 * 这里只负责把原始通道解码成控制层使用的归一化指令，并统一处理失联保护。
 */
void Communicate_Task(void *argument)
{
    (void)argument;
    Communicate_Init();
    uint32_t wake = osKernelGetTickCount();

    for (;;)
    {
        /* 先在局部变量里算完一整帧，再一次性发布：
         * 高优先级控制任务抢占时，只会看到完整的旧值或完整的新值 */
        Remote_Command_t next;
        next.vx_norm       = Channel_Decode(RC_CtrlData.rc.ch3, 150U, &RC_ChannelRange[3]);
        next.vy_norm       = Channel_Decode(RC_CtrlData.rc.ch4, 80U, &RC_ChannelRange[4]);
        next.yaw_rate_norm = -Channel_Decode(RC_CtrlData.rc.ch1, 50U, &RC_ChannelRange[1]);  // 现在逻辑反 
        next.switch_level  = Switch_Decode(RC_CtrlData.rc.ch5);

        taskENTER_CRITICAL();
        Remote_Cmd = next;
        taskEXIT_CRITICAL();

        wake += COMMUNICATE_TASK_PERIOD_TICKS;
        osDelayUntil(wake);
    }
}
