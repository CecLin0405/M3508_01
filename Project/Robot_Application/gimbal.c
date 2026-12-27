#include <math.h>
#include "gimbal.h"
#include "Motor_DAMIAO_Driver.h"
#include "mahony.h"
#include "RoboControl.h"
#include "INS.h"
#include "Function.h"
#include "cmsis_os2.h"

Gimbal_t Gimbal =
{
    .base_yaw     = 0.0f,
    .world_yaw    = 0.0f,
    .err_yaw      = 0.0f,
    .joint_now    = 0.0f,
    .joint_front  = JOINT_FRONT,
    .target_joint = 0.0f,
    .torque       = 0.0f,
};

/* 云台任务内部状态 */
static uint8_t              yaw_inited = 0;    /* Mahony yaw 是否已连续化 */
static float                yaw_last   = 0.0f; /* 上一拍 Mahony yaw(rad) */
static volatile uint8_t     gimbal_ready = 0;  /* 首帧世界 Yaw 合成完成，可供决策层读取 */

static void Gimbal_ResetPids(void)
{
    PID_Reset(&Gimbal.angle_pid);
    PID_Reset(&Gimbal.speed_pid);
}

float Gimbal_GetErrYaw(void)
{
    return Gimbal.err_yaw;
}

float Gimbal_GetRelAngle(void)
{
    return Gimbal.joint_now - Gimbal.joint_front;
}

float Gimbal_GetWorldYaw(void)
{
    return Gimbal.world_yaw;
}

uint8_t Gimbal_IsReady(void)
{
    return (uint8_t)(gimbal_ready && INS_IsReady());
}

/* 云台应用初始化 */
void Gimbal_Init(void)
{
    PID_Init(&Gimbal.angle_pid, 20.0f, 0.0f, 650.0f, 0.0f, 0.0f, 150.0f);
    PID_Init(&Gimbal.speed_pid, 500.0f, 1.0f, 0.0f, 100.0f, 1000.0f, 16384.0f);
    Gimbal_ResetPids();

    Motor_control.target_position = 0.0f;
    Motor_control.target_velocity = 0.0f;
    Motor_control.target_torque   = 0.0f;
    Motor_control.target_kp       = 0.0f;
    Motor_control.target_kd       = 0.0f;

    Gimbal.base_yaw     = 0.0f;
    Gimbal.world_yaw    = 0.0f;
    Gimbal.err_yaw      = 0.0f;
    Gimbal.joint_now    = 0.0f;
    Gimbal.joint_front  = JOINT_FRONT;
    Gimbal.target_joint = 0.0f;
    Gimbal.torque       = 0.0f;

    Gimbal.base_rate         = 0.0f;
    Gimbal.joint_vel         = 0.0f;
    Gimbal.world_rate        = 0.0f;
    Gimbal.world_rate_target = 0.0f;
    Gimbal.joint_rate_target = 0.0f;

    yaw_inited = 0;
    yaw_last   = 0.0f;
    gimbal_ready = 0;
}

/* 云台 1ms 执行任务：跟踪 Robo.Yaw_Target */
void Gimbal_Task(void *argument)
{
    (void)argument;
    Gimbal_Init();
    uint32_t wake = osKernelGetTickCount();

    for (;;)
    {
        /* 姿态未就绪或决策层尚未锁存目标时禁止使能，驱动状态机仍推进 */
        uint8_t imu_ready      = INS_IsReady();
        uint8_t enable_request = Robo.Enable && imu_ready && Robo.Yaw_Target_Valid;

        if (!imu_ready)
        {
            /* 姿态失效后需要重新完成一帧世界 Yaw 合成，才允许决策层再次读取 */
            gimbal_ready = 0;
            Gimbal.torque = 0.0f;
        }
        else
        {
            /* 1) Mahony yaw（度，±180 折返）-> 弧度并连续化 */
            float yaw_now = IMU_YAW_SIGN * Mahony_Data.yaw * (PI_F / 180.0f);
            if (!yaw_inited)
            {
                Gimbal.base_yaw = yaw_now;
                yaw_last = yaw_now;
                yaw_inited = 1;
            }
            else
            {
                Gimbal.base_yaw += Angle_Wrap(yaw_now - yaw_last);
                yaw_last = yaw_now;
            }

            /* 2) 关节角反馈 */
            Gimbal.joint_now = Motor.Total_Angle * (PI_F / 180.0f);

            /* 3) 合成云台世界 Yaw，供决策层在模式切换时锁存目标 */
            Gimbal.world_yaw = Gimbal.base_yaw + (Gimbal.joint_now - Gimbal.joint_front);
            gimbal_ready = 1;

            /* 4) 关节/底盘角速度（调试量） */
            float joint_vel = Motor.Speed_RPM * (PI_F / 180.0f);
            float base_rate = INS_GetGyroZ();
            Gimbal.joint_vel = joint_vel;
            Gimbal.base_rate = base_rate;
            Gimbal.world_rate = joint_vel + base_rate;

            if (!Robo.Yaw_Target_Valid)
            {
                /* 目标尚未由决策层锁存：只更新状态，不推进PID，
                 * 避免下一拍目标有效时D项因误差历史跳变 */
                Gimbal.err_yaw = 0.0f;
                Gimbal.torque = 0.0f;
                Gimbal.world_rate_target = 0.0f;
                Gimbal.joint_rate_target = 0.0f;
                Gimbal_ResetPids();
            }
            else
            {
                /* 5) 只读取决策层下发的目标（err_yaw 保持连续，多圈不折返） */
                Gimbal.err_yaw = Robo.Yaw_Target - Gimbal.base_yaw;

                /* 6) 位置环 -> 速度环（串级 PID） */
                Gimbal.target_joint = Gimbal.joint_front + Gimbal.err_yaw;
                PID_Position_Calculate(&Gimbal.angle_pid, Gimbal.target_joint, Gimbal.joint_now);

                float world_rate_target = Gimbal.angle_pid.Output;
                Limit_float(&world_rate_target, JOINT_VEL_MAX, -JOINT_VEL_MAX);

                /* 位置环误差是世界角误差，因此输出按世界系目标角速度使用；
                 * 关节目标 = 世界目标 - 底盘角速度，底盘转动前馈抵消 */
                float joint_rate_target = world_rate_target;
                if (GIMBAL_USE_BASE_RATE_FF)
                {
                    joint_rate_target -= base_rate;
                }
                Limit_float(&joint_rate_target, JOINT_VEL_MAX, -JOINT_VEL_MAX);

                Gimbal.world_rate_target = world_rate_target;
                Gimbal.joint_rate_target = joint_rate_target;

                PID_Position_Calculate(&Gimbal.speed_pid, joint_rate_target, joint_vel);

                float tq = Gimbal.speed_pid.Output;
                Limit_float(&tq, T_MAX, T_MIN);
                Gimbal.torque = tq;
            }
        }

        /* 失能：清积分和力矩 */
        if (!enable_request)
        {
            Gimbal.torque = 0.0f;
            Gimbal.angle_pid.I_Output = 0.0f;
            Gimbal.speed_pid.I_Output = 0.0f;
        }

        /* 驱动只收这 5 个指令 */
        Motor_control.target_position = 0.0f;
        Motor_control.target_velocity = 0.0f;
        Motor_control.target_kp       = 0.0f;
        Motor_control.target_kd       = 0.0f;
        Motor_control.target_torque   = Gimbal.torque;

        /* 始终调用，推进达妙驱动状态机 */
        Motor_Timer_1ms(&Gimbal_Yaw_CAN, Gimbal_Yaw_Send_CAN_ID, &Motor_control, enable_request);

        wake += GIMBAL_TASK_PERIOD_TICKS;
        osDelayUntil(wake);
    }
}