#ifndef __DEFAULT_TASK_H__
#define __DEFAULT_TASK_H__

#include <stdint.h>

extern volatile uint32_t System_Heartbeat;
extern volatile uint8_t Default_DM_Online;
extern volatile uint8_t Default_DM_Fault;

/* 系统低频监控任务，由 CubeMX 生成的 StartDefaultTask 包装函数调用 */
void Default_Task(void *argument);

#endif
