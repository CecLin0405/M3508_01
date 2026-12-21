#include "chassis.h"
#include "M3508.h"
#include "fs_i6x.h"
#include "math.h"
#include "gimbal.h"

// 运动学逆解算
// 设定x轴正方向向前，y轴正方向向左，w逆时针为正

CHASSIS_SPEED chassis_speed = {0};

/*世界坐标系下底盘朝向*/
float base_yaw = 0.0f;

static volatile ChassisMode_t sw_mode = CHASSIS_MODE_DISABLED;  /*当前模式*/
static int8_t   sw_last = I6X_SW_DOWN;                          /*记录上一次模式*/
static uint16_t sw_same = 0;                                    /*时间采样，消抖的一环*/
static volatile int8_t spin_dir = 1;                            /*小陀螺方向：+1 正向 / -1 反向*/


/*将摇杆在云台坐标系下的速度转换到底盘坐标系*/
void Chassis_ConvertVelocity(float vx_raw, float vy_raw)
{
	/* [CHANGE] 用云台相对底盘的实际 yaw：云台正方向为 x、云台左侧为 y。
	 * v_body = R(phi) * v_gimbal，phi = joint_now - joint_front。 */
	float phi = joint_now - joint_front;
	float c = cosf(phi);
	float s = sinf(phi);
	chassis_speed.convert.vx_body = c * vx_raw - s * vy_raw;
	chassis_speed.convert.vy_body = s * vx_raw + c * vy_raw;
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
    motors[0].target_speed_rpm = (-c*vx_body + c*vy_body + w * CHASSIS_RADIUS_M) * KIN_SCALE;
    motors[1].target_speed_rpm = ( c*vx_body + c*vy_body + w * CHASSIS_RADIUS_M) * KIN_SCALE;
    motors[2].target_speed_rpm = (-c*vx_body - c*vy_body + w * CHASSIS_RADIUS_M) * KIN_SCALE;
    motors[3].target_speed_rpm = ( c*vx_body - c*vy_body + w * CHASSIS_RADIUS_M) * KIN_SCALE;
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
        motors[i].target_speed_rpm = 0.0f;
        motors[i].output_current = 0;
        motors[i].speed_pid.target = 0.0f;
        motors[i].speed_pid.current = 0.0f;
        motors[i].speed_pid.last_current = 0.0f;
        motors[i].speed_pid.i_out = 0.0f;        /*最重要的就是清积分*/
        motors[i].speed_pid.total_out = 0.0f;
    }
}

/*底盘模式切换*/
/*逻辑：先判断是否是失能状态，失能状态具有最高优先级，不等待same计数*/
/*若是，则记录，清空计数，清空速度环，返回，截断后面所有逻辑；若否，则继续判断*/
/*再判断检测值是否与当前模式一致*/
/*若否，则记录，same赋值为1，返回，等待下一周期计数；若是，向下执行但有next != s_mode所以无事发生状态不变*/
/*如果满足s_sw_same < SW_STABLE_TICKS判断，就自增并返回，不继续运行，等待函数下一个周期在定时器里被调用，直到s_sw_same >= SW_STABLE_TICKS,才会执行下面的改写逻辑；*/
/*要是在这个过程中一旦sw_level != s_sw_last（抖动或者跨档），就又被赋为1，重新开始计数*/
/*通过消抖后，临时区改变模式，只有当前模式不等于临时区时才更新sw_mode*/
/*小陀螺方向：每次离开 SPIN（回使能或直接失能）时翻转 spin_dir，下一次进入即反向*/
/*参数：sw_level - 模式检测值，在定时器里采样*/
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


