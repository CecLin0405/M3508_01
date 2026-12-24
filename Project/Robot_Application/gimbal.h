#ifndef __ANGLE_WRAP_H__
#define __ANGLE_WRAP_H__

#include "Define.h"

extern float aim_yaw;
extern float err_yaw;
extern float base_yaw;
extern float joint_front;
extern float target_joint;
extern float joint_now;

void Gimbal_Init(void);
void Gimbal_Task(void *argument);

float Angle_Wrap(float angle);

#endif
