#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>

#define WHEEL_DIAMETER_M 0.166f
#define WHEEL_RADIUS_M (WHEEL_DIAMETER_M / 2.0f)
#define CHASSIS_GEAR_RATIO 15.7647f
#define CHASSIS_RADIUS_M 0.196f

#define CHASSIS_VX_MAX      1.2f     /* m/s */
#define CHASSIS_VY_MAX      1.2f
#define CHASSIS_WZ_MAX      6.0f     /* rad/s */
#define CHASSIS_SPIN_WZ     6.0f     /* rad/s */

#define KP_FOLLOW           5.0f     /* 底盘跟随云台的增益*/
#define KD_FOLLOW           0.01f    /* 小阻尼抗底盘云台err耦合 */ /* 不知道效果怎么样orz */

#define KIN_SCALE ((60.0f / (6.2831853f * WHEEL_RADIUS_M)) * CHASSIS_GEAR_RATIO) /* 速度换算 轮子角速度 * KIN_SCALE */

typedef enum
{
    CHASSIS_MODE_DISABLED = 0,  /* 下档：失能 */
    CHASSIS_MODE_ENABLED,       /* 中档：使能 */
    CHASSIS_MODE_SPIN           /* 上档：小陀螺 */
} ChassisMode_t;

#define SW_STABLE_TICKS 10U   /* 1ms × 10 = 10ms 去抖 */

typedef struct 
{
    struct
    {
        float vx;
        float vy;
        float w; 
    }cmd;
    struct
    {
        float vx_body;
        float vy_body;
    }convert; 
}CHASSIS_SPEED;

extern CHASSIS_SPEED chassis_speed;

extern float base_yaw;

void Chassis_ConvertVelocity(float vx_raw, float vy_raw);

void Chassis_SetVelocity(float vx, float vy, float w);

ChassisMode_t Chassis_GetMode(void);
int8_t Chassis_GetSpinDir(void);   /* 小陀螺方向：+1 正向，-1 反向 */
static void Chassis_ResetSpeedLoops(void);
void Chassis_UpdateMode(int8_t sw_level);

#endif // CHASSIS_H