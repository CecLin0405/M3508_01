#include "RoboControl.h"
#include "Communicate.h"
#include "gimbal.h"
#include "INS.h"
#include "Define.h"
#include "fs_i6x.h"
#include "Function.h"
#include "DWT.h"
#include <math.h>
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

Robo_Control_t Robo = {0};

/* —— 原来在 chassis.c 里的模式机状态 —— */
static int8_t   sw_last  = I6X_SW_DOWN;
static uint16_t sw_same  = 0;
static int8_t   spin_dir = 1;

void RoboControl_Init(void)
{
    Robo.Enable = 0;
    Robo.Chassis_Mode = ROBO_CHASSIS_DISABLED;
    Robo.Vx = Robo.Vy = Robo.Wz = 0.0f;
    Robo.Yaw_Target = 0.0f;
    sw_last = I6X_SW_DOWN;
    sw_same = 0;
    spin_dir = 1;
}

void Robo_SetYawTarget(float yaw)
{
    taskENTER_CRITICAL();
    Robo.Yaw_Target = yaw;
    taskEXIT_CRITICAL();
}

/* 拨杆 -> 模式（原来的 Chassis_UpdateMode 原样搬过来，只把 CHASSIS_MODE_* 换成 ROBO_*） */
 /*底盘模式切换*/
/*逻辑：先判断是否是失能状态，失能状态具有最高优先级，不等待same计数*/
/*若是，则记录，清空计数，清空速度环，返回，截断后面所有逻辑；若否，则继续判断*/
/*再判断检测值是否与当前模式一致*/
/*若否，则记录，same赋值为1，返回，等待下一周期计数；若是，向下执行但有next != s_mode所以无事发生状态不变*/
/*如果满足s_sw_same < SW_STABLE_TICKS判断，就自增并返回，不继续运行，等待 Chassis_Task 下一个周期再次调用，直到s_sw_same >= SW_STABLE_TICKS,才会执行下面的改写逻辑；*/
/*要是在这个过程中一旦sw_level != s_sw_last（抖动或者跨档），就又被赋为1，重新开始计数*/
/*通过消抖后，临时区改变模式，只有当前模式不等于临时区时才更新sw_mode*/
/*小陀螺方向：每次离开 SPIN（回使能或直接失能）时翻转 spin_dir，下一次进入即反向*/
/*参数：sw_level - 模式检测值，在任务里采样*/
static void Robo_UpdateMode(int8_t sw_level)
{
    /* ... 失能即时生效；使能/小陀螺需连续稳定 SW_STABLE_TICKS；
     *     离开 SPIN 时 spin_dir 取反 ... */
    if (sw_level == I6X_SW_DOWN) /*失能状态具有最高优先级*/
    {
        sw_last = I6X_SW_DOWN;
        sw_same = 0;
        if (Robo.Chassis_Mode != ROBO_CHASSIS_DISABLED)
        {
            if (Robo.Chassis_Mode == ROBO_CHASSIS_SPIN)
            {
                spin_dir = (int8_t)(-spin_dir);   /* 从小陀螺直接拉回失能，也算一次离开 */
            }
            Robo.Chassis_Mode = ROBO_CHASSIS_DISABLED;
        }
        return;
    }

    if (sw_level != sw_last)
    {
        sw_last = sw_level;
        sw_same = 1;
        return;
    }
    if (sw_same < SW_STABLE_TICKS)
    {
        sw_same++;
        return;
    }

    Robo_ChassisMode_t next = (sw_level == I6X_SW_MID) ? ROBO_CHASSIS_FOLLOW : (sw_level == I6X_SW_UP) ? ROBO_CHASSIS_SPIN : ROBO_CHASSIS_DISABLED;
    if (next != Robo.Chassis_Mode)
    {
        /* 每次离开小陀螺（无论是回使能还是回失能），就把方向取反。
        * 方向只在"确认的模式切换"里翻转，不会因为拨杆抖动连续翻转。
        * 于是：第一次进小陀螺 = 正向；退回使能后再进 = 反向；再退回再进 = 正向…… */
        if (Robo.Chassis_Mode == ROBO_CHASSIS_SPIN)
        {
            spin_dir = (int8_t)(-spin_dir);
        }
        Robo.Chassis_Mode = next;
    }

}

void RoboControl_Update(float dt)
{
    Remote_Command_t rc;
    Remote_GetCmd(&rc);

    Robo_UpdateMode(rc.switch_level);
    Robo.Enable = (Robo.Chassis_Mode != ROBO_CHASSIS_DISABLED);

    if (!Robo.Enable)
    {
        Robo.Vx = Robo.Vy = Robo.Wz = 0.0f;
        return;
    }

    /* 摇杆 -> 云台系速度：限幅在这里做，执行层不再管 */
    Robo.Vx = rc.vx_norm * CHASSIS_VX_MAX;
    Robo.Vy = rc.vy_norm * CHASSIS_VY_MAX;

    /* 摇杆 -> 云台目标角（原来在 gimbal.c 里的 aim_yaw 积分搬到这里）
     * Gimbal_Task 里还会用 Robo_SetYawTarget() 写它，所以两边都进临界区 */
    taskENTER_CRITICAL();
    Robo.Yaw_Target += rc.yaw_rate_norm * YAW_RATE_MAX * dt;
    taskEXIT_CRITICAL();

    /* 模式决定底盘怎么转 */
    if (Robo.Chassis_Mode == ROBO_CHASSIS_FOLLOW)
    {
        Robo.Wz = KP_FOLLOW * Angle_Wrap(Gimbal_GetErrYaw()) - KD_FOLLOW * INS_GetGyroZ();
    }
    else /* SPIN */
    {
        Robo.Wz = (float)spin_dir * CHASSIS_SPIN_WZ;
    }
}

void RoboControlTask(void *argument)
{
    (void)argument;
    RoboControl_Init();
    uint32_t wake = osKernelGetTickCount();
    uint32_t dwt_last = DWT_GetCount();

    for (;;)
    {
        float dt = DWT_GetDeltaT(&dwt_last);
        RoboControl_Update(dt);

        wake += ROBO_TASK_PERIOD_TICKS;
        osDelayUntil(wake);
    }
}