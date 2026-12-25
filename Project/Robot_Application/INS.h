#ifndef __INS__
#define __INS__

#include <stdint.h>
#include "Define.h"

void INS_Init(void);
void INS_Task(void *argument);
void Temp_Control(void);
float INS_GetGyroZ(void);

/* 姿态解算是否已就绪（开机零漂校准完成才返回 1） */
uint8_t INS_IsReady(void);

#endif
