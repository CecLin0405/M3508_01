#include "RoboControl.h"
#include "Communicate.h"
#include "gimbal.h"
#include "INS.h"
#include "Define.h"
#include "fs_i6x.h"
#include "Function.h"
#include <math.h>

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

void Robo_SetYawTarget(float yaw) { Robo.Yaw_Target = yaw; }

/* 拨杆 -> 模式（原来的 Chassis_UpdateMode 原样搬过来，只把 CHASSIS_MODE_* 换成 ROBO_*） */
static void Robo_UpdateMode(int8_t sw_level)
{
    /* ... 失能即时生效；使能/小陀螺需连续稳定 SW_STABLE_TICKS；
     *     离开 SPIN 时 spin_dir 取反 —— 逻辑和你现在的完全一致 ... */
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

    /* 摇杆 -> 云台目标角（原来在 gimbal.c 里的 aim_yaw 积分搬到这里） */
    Robo.Yaw_Target += rc.yaw_rate_norm * YAW_RATE_MAX * dt;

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