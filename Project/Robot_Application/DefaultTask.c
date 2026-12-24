#include "DefaultTask.h"
#include "Define.h"
#include "Motor_DAMIAO_Driver.h"
#include "cmsis_os2.h"

volatile uint32_t System_Heartbeat = 0U;
volatile uint8_t Default_DM_Online = 0U;
volatile uint8_t Default_DM_Fault = 0U;

/*
 * 系统监控任务（10ms）：
 * 只做低优先级的心跳和达妙电机状态汇总，不初始化外设、不产生任何控制输出。
 * 所有驱动的初始化都在 main() 中、osKernelStart() 之前完成。
 */
void Default_Task(void *argument)
{
    (void)argument;
    uint32_t wake = osKernelGetTickCount();

    for (;;)
    {
        System_Heartbeat++;
        Default_DM_Online = Motor.If_Online;
        Default_DM_Fault = motor_fault;

        wake += DEFAULT_TASK_PERIOD_TICKS;
        osDelayUntil(wake);
    }
}
