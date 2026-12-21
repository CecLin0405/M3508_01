#include <math.h>
#include "gimbal.h"

/*世界坐标系下云台期望角度*/
float aim_yaw = 0.0f;

/*云台期望相对底盘角度*/
float err_yaw = 0.0f;

/*底盘 Z 轴角速度*/
float gyro_z = 0.0f;

/* 云台初始位置 */
float joint_front = JOINT_FRONT;

float target_joint = 0;

float joint_now = 0;

// 把角度折到 [-π, π)
float Angle_Wrap(float angle)
{
    angle = fmodf(angle + PI_F, TWO_PI_F);
    if (angle < 0.0f) {
        angle += TWO_PI_F;
    }
    return angle - PI_F;
}

