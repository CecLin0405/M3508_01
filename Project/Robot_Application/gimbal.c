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
    .err_yaw      = 0.0f,
    .joint_now    = 0.0f,
    .joint_front  = JOINT_FRONT,
    .target_joint = 0.0f,
    .torque       = 0.0f,
};

/* 云台任务内部状态 */
static uint8_t              yaw_inited = 0;    /* Mahony yaw 是否已连续化 */
static float                yaw_last   = 0.0f; /* 上一拍 Mahony yaw(rad) */
static uint8_t              aim_inited = 0;    /* 目标是否已同步过实际关节角 */
static Robo_ChassisMode_t   last_mode  = ROBO_CHASSIS_DISABLED;

static void Gimbal_ResetPids(void)
{
    Gimbal.angle_pid.target       = 0.0f;
    Gimbal.angle_pid.current      = 0.0f;
    Gimbal.angle_pid.last_current = 0.0f;
    Gimbal.angle_pid.e            = 0.0f;
    Gimbal.angle_pid.last_e       = 0.0f;
    Gimbal.angle_pid.p_out        = 0.0f;
    Gimbal.angle_pid.i_out        = 0.0f;
    Gimbal.angle_pid.d_out        = 0.0f;
    Gimbal.angle_pid.total_out    = 0.0f;

    Gimbal.speed_pid.target       = 0.0f;
    Gimbal.speed_pid.current      = 0.0f;
    Gimbal.speed_pid.last_current = 0.0f;
    Gimbal.speed_pid.e            = 0.0f;
    Gimbal.speed_pid.last_e       = 0.0f;
    Gimbal.speed_pid.p_out        = 0.0f;
    Gimbal.speed_pid.i_out        = 0.0f;
    Gimbal.speed_pid.d_out        = 0.0f;
    Gimbal.speed_pid.total_out    = 0.0f;
}

float Gimbal_GetErrYaw(void)
{
    return Gimbal.err_yaw;
}

float Gimbal_GetRelAngle(void)
{
    return Gimbal.joint_now - Gimbal.joint_front;
}

/* 云台应用初始化 */
void Gimbal_Init(void)
{
    Gimbal.angle_pid.Kp            = 10.0f;
    Gimbal.angle_pid.Ki            = 0.1f;
    Gimbal.angle_pid.Kd            = 0.0f;
    Gimbal.angle_pid.I_Band        = 2.0f;
    Gimbal.angle_pid.IntegralLimit = 10.0f;
    Gimbal.angle_pid.MaxOutput     = 20.0f;

    Gimbal.speed_pid.Kp            = 1100.0f;
    Gimbal.speed_pid.Ki            = 0.5f;
    Gimbal.speed_pid.Kd            = 0.0f;
    Gimbal.speed_pid.I_Band        = 1000.0f;
    Gimbal.speed_pid.IntegralLimit = 11800.0f;
    Gimbal.speed_pid.MaxOutput     = 11800.0f;

    Gimbal_ResetPids();

    Motor_control.target_position = 0.0f;
    Motor_control.target_velocity = 0.0f;
    Motor_control.target_torque   = 0.0f;
    Motor_control.target_kp       = 0.0f;
    Motor_control.target_kd       = 0.0f;

    Gimbal.base_yaw     = 0.0f;
    Gimbal.err_yaw      = 0.0f;
    Gimbal.joint_now    = 0.0f;
    Gimbal.joint_front  = JOINT_FRONT;
    Gimbal.target_joint = 0.0f;
    Gimbal.torque       = 0.0f;

    yaw_inited = 0;
    yaw_last   = 0.0f;
    aim_inited = 0;
    last_mode  = ROBO_CHASSIS_DISABLED;
}

/* 云台 1ms 执行任务：跟踪 Robo.Yaw_Target */
void Gimbal_Task(void *argument)
{
    (void)argument;
    Gimbal_Init();
    uint32_t wake = osKernelGetTickCount();

    for (;;)
    {
        /* 姿态未就绪时禁止使能，但驱动状态机仍要每周期推进 */
        uint8_t imu_ready      = INS_IsReady();
        uint8_t enable_request = Robo.Enable && imu_ready;

        if (!imu_ready)
        {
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

            /* 3) 首次就绪 / 模式切换：把世界系目标对齐到当前实际姿态，避免跳变 */
            if (!aim_inited || Robo.Chassis_Mode != last_mode)
            {
                Robo_SetYawTarget(Gimbal.base_yaw + (Gimbal.joint_now - Gimbal.joint_front));
                Gimbal.err_yaw = 0.0f;
                aim_inited = 1;
                last_mode  = Robo.Chassis_Mode;
            }

            /* 4) 跟随决策层给的目标（err_yaw 保持连续，多圈不折返） */
            Gimbal.err_yaw = Robo.Yaw_Target - Gimbal.base_yaw;

            /* 5) 位置环 -> 速度环（串级 PID） */
            float joint_vel = Motor.Speed_RPM * (PI_F / 180.0f);

            Gimbal.target_joint = Gimbal.joint_front + Gimbal.err_yaw;
            Gimbal.angle_pid.target  = Gimbal.target_joint;
            Gimbal.angle_pid.current = Gimbal.joint_now;
            PID_Calc_Out(&Gimbal.angle_pid);

            float vel_target = Gimbal.angle_pid.total_out;
            Limit_float(&vel_target, JOINT_VEL_MAX, -JOINT_VEL_MAX);

            Gimbal.speed_pid.target  = vel_target;
            Gimbal.speed_pid.current = joint_vel;
            PID_Calc_In(&Gimbal.speed_pid);

            float tq = Gimbal.speed_pid.total_out;
            Limit_float(&tq, T_MAX, T_MIN);
            Gimbal.torque = tq;
        }

        /* 失能：清积分和力矩 */
        if (!enable_request)
        {
            Gimbal.torque = 0.0f;
            Gimbal.angle_pid.i_out = 0.0f;
            Gimbal.speed_pid.i_out = 0.0f;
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