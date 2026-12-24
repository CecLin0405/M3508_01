#include <math.h>
#include "gimbal.h"
#include "Motor_DAMIAO_Driver.h"
#include "mahony.h"
#include "chassis.h"
#include "Communicate.h"
#include "INS.h"
#include "cmsis_os2.h"

/*世界坐标系下云台期望角度*/
float aim_yaw = 0.0f;

/*云台期望相对底盘角度*/
float err_yaw = 0.0f;

/*世界坐标系下底盘朝向*/
float base_yaw = 0.0f;

/* 云台初始位置 */
float joint_front = JOINT_FRONT;

float target_joint = 0;

float joint_now = 0;

/* 云台任务内部状态 */
static uint8_t yaw_inited = 0;     /* Mahony yaw 是否已经完成第一次连续化 */
static float yaw_last = 0.0f;      /* 上一拍的 Mahony yaw(rad)，用于跨 ±180° 连续化 */
static uint8_t aim_inited = 0;     /* 云台目标是否已经同步过实际关节角 */
static ChassisMode_t last_chassis_mode = CHASSIS_MODE_DISABLED; /* 用于检测模式切换 */

// 把角度折到 [-π, π)
float Angle_Wrap(float angle)
{
    angle = fmodf(angle + PI_F, TWO_PI_F);
    if (angle < 0.0f) {
        angle += TWO_PI_F;
    }
    return angle - PI_F;
}

/* 云台应用初始化，在调度器启动前由 main 调用 */
void Gimbal_Init(void)
{
    /* 云台 yaw（达妙电机）PID 参数。
     * PID 每 1ms 调用一次且积分未乘 dt，按采样执行。
     * 内环增益按电机 TMAX=10N·m、代码 T_MIN/T_MAX=±16384 估算；
     * 若实际 TMAX 不是 10N·m，内环 Kp 应约按 10/TMAX 等比缩放。 */
    Motor_control.angle_pid.Kp            = 10.0f;
    Motor_control.angle_pid.Ki            = 0.1f;
    Motor_control.angle_pid.Kd            = 0.0f;
    Motor_control.angle_pid.I_Band        = 2.0f;
    Motor_control.angle_pid.IntegralLimit = 10.0f;
    Motor_control.angle_pid.MaxOutput     = 20.0f;

    Motor_control.speed_pid.Kp            = 1100.0f;
    Motor_control.speed_pid.Ki            = 0.5f;
    Motor_control.speed_pid.Kd            = 0.0f;
    Motor_control.speed_pid.I_Band        = 1000.0f;
    Motor_control.speed_pid.IntegralLimit = 11800.0f;
    Motor_control.speed_pid.MaxOutput     = 11800.0f;

    Motor_control.target_position = 0.0f;
    Motor_control.target_velocity = 0.0f;
    Motor_control.target_torque   = 0.0f;
    Motor_control.target_kp       = 0.0f;
    Motor_control.target_kd       = 0.0f;

    aim_yaw = 0.0f;
    err_yaw = 0.0f;
    base_yaw = 0.0f;
    joint_front = JOINT_FRONT;
    target_joint = 0.0f;
    joint_now = 0.0f;

    yaw_inited = 0;
    yaw_last = 0.0f;
    aim_inited = 0;
    last_chassis_mode = CHASSIS_MODE_DISABLED;
}

/* 云台 1ms 控制任务 */
void Gimbal_Task(void *argument)
{
    (void)argument;
    uint32_t wake = osKernelGetTickCount();

    for (;;)
    {
        uint8_t enable_request = (Chassis_GetMode() != CHASSIS_MODE_DISABLED); /* 0 失能；非0 使能 */
        Remote_Command_t rc;
        Remote_GetCmd(&rc);

        /* 姿态解算未就绪（开机零漂校准期间）：输出清零，不允许电机闭环 */
        if (!INS_IsReady())
        {
            Motor_control.target_position = 0.0f;
            Motor_control.target_velocity = 0.0f;
            Motor_control.target_torque   = 0.0f;
        }
        else
        {
            /* Mahony yaw 是度，而且会在 ±180° 折返；换算成弧度并连续化 */
            float yaw_now = IMU_YAW_SIGN * Mahony_Data.yaw * (PI_F / 180.0f);
            if (!yaw_inited)
            {
                base_yaw = yaw_now;
                yaw_last = yaw_now;
                yaw_inited = 1;
            }
            else
            {
                base_yaw += Angle_Wrap(yaw_now - yaw_last);
                yaw_last = yaw_now;
            }

            /* 第一次就绪、或切换模式时，把云台目标同步到当前实际姿态，避免目标跳变 */
            ChassisMode_t mode = Chassis_GetMode();
            joint_now = Motor.Total_Angle * (PI_F / 180.0f);
            if (!aim_inited || mode != last_chassis_mode)
            {
                /* joint_front 保持固定机械零位，不用当前关节角覆盖；
                 * 用当前关节角初始化云台世界目标，避免目标跳变，同时不改变“云台正方向”。 */
                aim_yaw = base_yaw + (joint_now - joint_front);
                err_yaw = 0.0f;            /* 清掉底盘跟随误差 */
                aim_inited = 1;
                last_chassis_mode = mode;
            }

            float rate_yaw = rc.yaw_rate_norm * YAW_RATE_MAX;
            float speed_factor_yaw = 0.001f;
            aim_yaw += rate_yaw * speed_factor_yaw;
            // 解算并设定目标值
            err_yaw = aim_yaw - base_yaw;

            // PID 不使用达妙 MIT 自带的
            /* 关节反馈，统一 rad / rad/s */
            joint_now = Motor.Total_Angle * (PI_F / 180.0f);
            float joint_vel = Motor.Speed_RPM * (PI_F / 180.0f);

            /* yaw 关节允许连续多圈：位置环目标不能用 Angle_Wrap，
             * 否则小陀螺自转时每半圈目标会跳变 2π；反馈 Total_Angle 本身也是多圈的。 */
            target_joint = joint_front + err_yaw;
            Motor_control.angle_pid.target  = target_joint;
            Motor_control.angle_pid.current = joint_now;
            PID_Calc_Out(&Motor_control.angle_pid);

            /* 位置环输出作为速度环目标，限幅到最大关节角速度 */
            float vel_target = Motor_control.angle_pid.total_out;
            if (vel_target >  JOINT_VEL_MAX) vel_target =  JOINT_VEL_MAX;
            if (vel_target < -JOINT_VEL_MAX) vel_target = -JOINT_VEL_MAX;

            /* 速度环：目标 = 位置环输出，反馈 = joint_vel */
            Motor_control.speed_pid.target  = vel_target;
            Motor_control.speed_pid.current = joint_vel;
            PID_Calc_In(&Motor_control.speed_pid);

            /* 速度环输出给力矩，clamp 到 T_MIN/T_MAX */
            float tq = Motor_control.speed_pid.total_out;
            if (tq > T_MAX) tq = T_MAX;
            if (tq < T_MIN) tq = T_MIN;
            Motor_control.target_torque = tq;

            /* 关闭达妙内部位置/速度环，只吃前馈力矩 */
            Motor_control.target_position = 0.0f;
            Motor_control.target_velocity = 0.0f;
            Motor_control.target_kp = 0.0f;
            Motor_control.target_kd = 0.0f;

            /* 失能时清积分和力矩，避免重新使能冲击 */
            if (!enable_request)
            {
                Motor_control.target_torque = 0.0f;
                Motor_control.angle_pid.i_out = 0.0f;
                Motor_control.speed_pid.i_out = 0.0f;
            }

            // 发送
            Motor_Timer_1ms(&Gimbal_Yaw_CAN, Gimbal_Yaw_Send_CAN_ID, &Motor_control, enable_request);
        }

        wake += GIMBAL_TASK_PERIOD_TICKS;
        osDelayUntil(wake);
    }
}
