#include "chassis.h"
#include "M3508.h"
#include "fs_i6x.h"
#include "math.h"
#include "gimbal.h"
#include "INS.h"
#include "Communicate.h"
#include "cmsis_os2.h"

// 运动学逆解算
// 设定x轴正方向向前，y轴正方向向左，w逆时针为正

Chassis_t Chassis = {0};

/*将摇杆在云台坐标系下的速度转换到底盘坐标系*/
void Chassis_ConvertVelocity(float vx_raw, float vy_raw)
{
/* 用云台相对底盘的实际 yaw：云台正方向为 x、云台左侧为 y。
 * v_body = R(phi) * v_gimbal，phi = joint_now - joint_front。 */
float phi = Gimbal.joint_now - Gimbal.joint_front;
float c = cosf(phi);
float s = sinf(phi);
Chassis.vx_body = c * vx_raw - s * vy_raw;
Chassis.vy_body = s * vx_raw + c * vy_raw;
}

/*设置速度*/
void Chassis_SetVelocity(float vx_body, float vy_body, float w)
{// 限幅
if (vx_body > CHASSIS_VX_MAX)
 {vx_body = CHASSIS_VX_MAX;}
else if (vx_body < -CHASSIS_VX_MAX)
{vx_body = -CHASSIS_VX_MAX;}
if (vy_body > CHASSIS_VY_MAX)
 {vy_body = CHASSIS_VY_MAX;}
else if (vy_body < -CHASSIS_VY_MAX)
{vy_body = -CHASSIS_VY_MAX;}
if (w > CHASSIS_WZ_MAX)
 {w = CHASSIS_WZ_MAX;}
else if (w < -CHASSIS_WZ_MAX)
{w = -CHASSIS_WZ_MAX;}

const float c = 0.70710678f;   /* √2/2 */

    /* 先算出轮子角速度（rad/s），再统一换算成转子 rpm */
    Chassis.wheel[0].target_rpm = (-c*vx_body + c*vy_body + w * CHASSIS_RADIUS_M) * KIN_SCALE;
    Chassis.wheel[1].target_rpm = ( c*vx_body + c*vy_body + w * CHASSIS_RADIUS_M) * KIN_SCALE;
    Chassis.wheel[2].target_rpm = (-c*vx_body - c*vy_body + w * CHASSIS_RADIUS_M) * KIN_SCALE;
    Chassis.wheel[3].target_rpm = ( c*vx_body - c*vy_body + w * CHASSIS_RADIUS_M) * KIN_SCALE;
}

/*接口，得到当前底盘模式*/
ChassisMode_t Chassis_GetMode(void)
{
return sw_mode;
}

/*接口，得到当前小陀螺方向：+1 正向，-1 反向*/
int8_t Chassis_GetSpinDir(void)
{
return spin_dir;
}

/* 切状态/失能时清速度环，避免恢复使能时积分和微分状态突然顶一下 */
static void Chassis_ResetSpeedLoops(void)
{
    for (uint8_t i = 0; i < MOTOR_NUM; i++)
    {
        Chassis.wheel[i].target_rpm = 0.0f;
        Chassis.wheel[i].speed_pid.target = 0.0f;
        Chassis.wheel[i].speed_pid.current = 0.0f;
        Chassis.wheel[i].speed_pid.last_current = 0.0f;
        Chassis.wheel[i].speed_pid.i_out = 0.0f;        /*最重要的就是清积分*/
        Chassis.wheel[i].speed_pid.total_out = 0.0f;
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

    sw_mode  = CHASSIS_MODE_DISABLED;
    sw_last  = I6X_SW_DOWN;
    sw_same  = 0;
    spin_dir = 1;
    Chassis_ResetSpeedLoops();
}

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
void Chassis_UpdateMode(int8_t sw_level)
{
if (sw_level == I6X_SW_DOWN) /*失能状态具有最高优先级*/
{
sw_last = I6X_SW_DOWN;
sw_same = 0;
if (sw_mode != CHASSIS_MODE_DISABLED)
{
if (sw_mode == CHASSIS_MODE_SPIN)
{
spin_dir = (int8_t)(-spin_dir);   /* 从小陀螺直接拉回失能，也算一次离开 */
}
sw_mode = CHASSIS_MODE_DISABLED;
Chassis_ResetSpeedLoops();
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

ChassisMode_t next = (sw_level == I6X_SW_MID) ? CHASSIS_MODE_ENABLED : (sw_level == I6X_SW_UP) ? CHASSIS_MODE_SPIN : CHASSIS_MODE_DISABLED;
if (next != sw_mode)
{
/* 每次离开小陀螺（无论是回使能还是回失能），就把方向取反。
 * 方向只在"确认的模式切换"里翻转，不会因为拨杆抖动连续翻转。
 * 于是：第一次进小陀螺 = 正向；退回使能后再进 = 反向；再退回再进 = 正向…… */
if (sw_mode == CHASSIS_MODE_SPIN)
{
spin_dir = (int8_t)(-spin_dir);
}
sw_mode = next;
Chassis_ResetSpeedLoops();
}
}

/* 底盘 1ms 控制任务 */
void Chassis_Task(void *argument)
{
    (void)argument;
    uint32_t wake = osKernelGetTickCount();

    for (;;)
    {
        /* 1) 遥控指令由 Communicate_Task 统一解码，这里取一份完整快照 */
        Remote_Command_t rc;
        Remote_GetCmd(&rc);

        /* 2) 拨杆值消抖后切换模式 */
        Chassis_UpdateMode(rc.switch_level);

        if (Chassis_GetMode() == CHASSIS_MODE_DISABLED)
        {
            /* 失能：目标清零，并且必须把输出电流清 0。
             * M3508_Voltage_SendAll() 发送的就是 motors[i].output_current，
             * 不清零的话会一直发上一帧的电流。 */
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
            /* 3) 摇杆 -> 云台系目标速度（限幅） */
            Chassis.vx_cmd = rc.vx_norm * CHASSIS_VX_MAX;
            Chassis.vy_cmd = rc.vy_norm * CHASSIS_VY_MAX;

            if (Chassis_GetMode() == CHASSIS_MODE_ENABLED)
            {
                /* 底盘跟随云台：P 律 + 角速度阻尼 */
                Chassis.wz_cmd = KP_FOLLOW * Angle_Wrap(Gimbal.err_yaw) - KD_FOLLOW * gyro_z;
            }
            else /* CHASSIS_MODE_SPIN */
            {
                Chassis.wz_cmd = (float)Chassis_GetSpinDir() * CHASSIS_SPIN_WZ;
            }

            /* 4) 云台系 -> 底盘系 */
            Chassis_ConvertVelocity(Chassis.vx_cmd, Chassis.vy_cmd);

            /* 5) 逆解：得到 4 个轮子的目标转速 rpm */
            Chassis_SetVelocity(Chassis.vx_body, Chassis.vy_body, Chassis.wz_cmd);

            /* 6) 每个轮子跑自己的速度环（PID 实例已归 Chassis 所有） */
            for (uint8_t i = 0; i < MOTOR_NUM; i++)
            {
                Chassis.wheel[i].speed_pid.target  = Chassis.wheel[i].target_rpm;
                Chassis.wheel[i].speed_pid.current = motors[i].feedback.speed_rpm;
                PID_Calc_Out(&Chassis.wheel[i].speed_pid);
                motors[i].output_current = (int16_t)Chassis.wheel[i].speed_pid.total_out;
            }
        }

        /* 7) 发 CAN：失能时也发 0 电流帧，不要直接 return 不发 */
        M3508_Voltage_SendAll(&Chassis_Motor_CAN, motors, MOTOR_NUM, Chassis_Motor_Send_CAN_ID);

        wake += CHASSIS_TASK_PERIOD_TICKS;
        osDelayUntil(wake);
    }
}
