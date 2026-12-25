#include <math.h>
#include "chassis.h"
#include "M3508.h"
#include "RoboControl.h"
#include "gimbal.h"
#include "Function.h"
#include "cmsis_os2.h"

Chassis_t Chassis = {0};

/* 用于检测模式切换：切模式时清自己的速度环 */
static Robo_ChassisMode_t last_mode = ROBO_CHASSIS_DISABLED;

/* 云台系 -> 底盘系（纯数学） */
static void Chassis_GimbalToBody(float vx, float vy, float phi, float *bx, float *by)
{
    float c = cosf(phi);
    float s = sinf(phi);
    *bx = c * vx - s * vy;
    *by = s * vx + c * vy;
}

/* 逆运动学（纯数学）：m/s + rad/s -> 4 个轮子的目标 rpm */
static void Chassis_InverseKinematics(float vx, float vy, float w, float rpm[MOTOR_NUM])
{
    const float c = 0.70710678f;   /* √2/2 */

    rpm[0] = (-c*vx + c*vy + w * CHASSIS_RADIUS_M) * KIN_SCALE;
    rpm[1] = ( c*vx + c*vy + w * CHASSIS_RADIUS_M) * KIN_SCALE;
    rpm[2] = (-c*vx - c*vy + w * CHASSIS_RADIUS_M) * KIN_SCALE;
    rpm[3] = ( c*vx - c*vy + w * CHASSIS_RADIUS_M) * KIN_SCALE;
}

/* 清速度环运行态（切模式/失能时调用） */
static void Chassis_ResetSpeedLoops(void)
{
    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        Chassis.wheel[i].target_rpm = 0.0f;

        Chassis.wheel[i].speed_pid.target       = 0.0f;
        Chassis.wheel[i].speed_pid.current      = 0.0f;
        Chassis.wheel[i].speed_pid.last_current = 0.0f;
        Chassis.wheel[i].speed_pid.i_out        = 0.0f;
        Chassis.wheel[i].speed_pid.total_out    = 0.0f;
    }
}

/* 底盘应用初始化，在调度器启动前由 main 调用 */
void Chassis_Init(void)
{
    static const float wheel_kp[MOTOR_NUM] = {10.0f, 10.0f, 10.0f, 10.0f};

    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        Chassis.wheel[i].speed_pid.Kp            = wheel_kp[i];
        Chassis.wheel[i].speed_pid.Ki            = 0.01f;
        Chassis.wheel[i].speed_pid.Kd            = 0.0f;
        Chassis.wheel[i].speed_pid.I_Band        = 1000.0f;
        Chassis.wheel[i].speed_pid.IntegralLimit = 6000.0f;
        Chassis.wheel[i].speed_pid.MaxOutput     = 6000.0f;
        Chassis.wheel[i].target_rpm              = 0.0f;
    }

    Chassis.vx_cmd = Chassis.vy_cmd = Chassis.wz_cmd = 0.0f;
    Chassis.vx_body = Chassis.vy_body = 0.0f;

    last_mode = ROBO_CHASSIS_DISABLED;
    Chassis_ResetSpeedLoops();
}

/* 底盘 1ms 执行任务 */
void Chassis_Task(void *argument)
{
    (void)argument;
    Chassis_Init();
    uint32_t wake = osKernelGetTickCount();

    for (;;)
    {
        /* 1) 模式变了 -> 清自己的速度环，避免恢复使能时顶一下 */
        if (Robo.Chassis_Mode != last_mode)
        {
            last_mode = Robo.Chassis_Mode;
            Chassis_ResetSpeedLoops();
        }

        if (!Robo.Enable)
        {
            /* 失能：目标清零，输出电流必须清 0（驱动发的就是它） */
            Chassis.vx_cmd = 0.0f;
            Chassis.vy_cmd = 0.0f;
            Chassis.wz_cmd = 0.0f;

            for (uint8_t i = 0; i < MOTOR_NUM; i++)
            {
                Chassis.wheel[i].target_rpm = 0.0f;
                motors[i].output_current = 0;
            }
        }
        else
        {
            /* 2) 从决策层取目标 */
            Chassis.vx_cmd = Robo.Vx;
            Chassis.vy_cmd = Robo.Vy;
            Chassis.wz_cmd = Robo.Wz;

            /* 3) 云台系 -> 底盘系（偏角由 Gimbal 提供） */
            Chassis_GimbalToBody(Chassis.vx_cmd, Chassis.vy_cmd,
                                 Gimbal_GetRelAngle(),
                                 &Chassis.vx_body, &Chassis.vy_body);

            /* 逆解前限幅（与原版 Chassis_SetVelocity 保持一致） */
            Limit_float(&Chassis.vx_body, CHASSIS_VX_MAX, -CHASSIS_VX_MAX);
            Limit_float(&Chassis.vy_body, CHASSIS_VY_MAX, -CHASSIS_VY_MAX);
            Limit_float(&Chassis.wz_cmd,  CHASSIS_WZ_MAX, -CHASSIS_WZ_MAX);

            /* 4) 逆解 -> 4 轮目标 rpm */
            float rpm[MOTOR_NUM];
            Chassis_InverseKinematics(Chassis.vx_body, Chassis.vy_body,
                                      Chassis.wz_cmd, rpm);

            /* 5) 每个轮子跑自己的速度环 */
            for (uint8_t i = 0; i < MOTOR_NUM; i++)
            {
                Chassis.wheel[i].target_rpm       = rpm[i];
                Chassis.wheel[i].speed_pid.target  = rpm[i];
                Chassis.wheel[i].speed_pid.current = motors[i].feedback.speed_rpm;
                PID_Calc_Out(&Chassis.wheel[i].speed_pid);
                motors[i].output_current = (int16_t)Chassis.wheel[i].speed_pid.total_out;
            }
        }

        /* 6) 发 CAN：失能也发 0 电流帧 */
        M3508_Voltage_SendAll(&Chassis_Motor_CAN, motors, MOTOR_NUM, Chassis_Motor_Send_CAN_ID);

        wake += CHASSIS_TASK_PERIOD_TICKS;
        osDelayUntil(wake);
    }
}
