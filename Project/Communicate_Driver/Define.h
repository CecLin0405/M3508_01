//======================================================================
//                    Define[全局定义]
//      这里定义了一些可能需要经常修改或者引用的宏定义
//======================================================================

#ifndef __Define__
#define __Define__

#include "main.h"
#include "fdcan.h"
#include "spi.h"

/*===| 外设接口定义 |===*/
#define IMU_SPI                                 &hspi4

/*===| CAN 句柄定义 |===*/
/* 云台 */
#define Gimbal_Yaw_CAN                          hfdcan2
/* 底盘 */
#define Chassis_Motor_CAN                       hfdcan3

/*===| CAN ID 定义 |===*/
/* 云台 */
#define Gimbal_Yaw_Feedback_CAN_ID              0x106    /* 反馈 */
#define Gimbal_Yaw_Send_CAN_ID                  0x06     /* 发送 */
/* 底盘 */
#define Chassis_Motor_Send_CAN_ID               0x200    /* 发送 */
#define Chassis_Motor1_Feedback_CAN_ID          0x201    /* 反馈1 */
#define Chassis_Motor2_Feedback_CAN_ID          0x202    /* 反馈2 */
#define Chassis_Motor3_Feedback_CAN_ID          0x203    /* 反馈3 */
#define Chassis_Motor4_Feedback_CAN_ID          0x204    /* 反馈4 */

/*===| 电机/底盘机械参数定义 |===*/
#define WHEEL_DIAMETER_M                        0.166f
#define WHEEL_RADIUS_M                          (WHEEL_DIAMETER_M / 2.0f)
#define CHASSIS_GEAR_RATIO                      15.7647f
#define CHASSIS_RADIUS_M                        0.196f

/* 轮子角速度(rad/s)换算成转子 rpm 的系数 */
#define KIN_SCALE                               ((60.0f / (6.2831853f * WHEEL_RADIUS_M)) * CHASSIS_GEAR_RATIO)

/*===| 底盘运动参数定义 |===*/
#define CHASSIS_VX_MAX                          1.2f     /* m/s */
#define CHASSIS_VY_MAX                          1.2f     /* m/s */
#define CHASSIS_WZ_MAX                          6.0f     /* rad/s */
#define CHASSIS_SPIN_WZ                         6.0f     /* rad/s */
#define KP_FOLLOW                               5.0f     /* 底盘跟随云台的增益 */
#define KD_FOLLOW                               0.01f    /* 小阻尼抗底盘云台err耦合 */
#define SW_STABLE_TICKS                         10U      /* 1ms × 10 = 10ms 去抖 */

/*===| 云台运动参数定义 |===*/
#define PI_F                                    3.14159265f
#define TWO_PI_F                                6.28318531f
#define YAW_RATE_MAX                            3.0f     /* rad/s 右摇杆满偏时的云台转速 */
#define JOINT_VEL_MAX                           8.0f     /* rad/s 关节相对底盘最大角速度 */
#define YAW_HEADING_KP                          1.0f     /* 比例系数，从小往大调 */
#define JOINT_FRONT                             3.39403f /* 云台初始位置，需实测机械零位 */
#define IMU_YAW_SIGN                            (+1.0f)  /* IMU 安装方向相反时改为 -1.0f */

/*===| IMU 温控参数定义 |===*/
#define BMI088_TARGET_HEAT                      40.0f    /* BMI088 目标温度(℃) */

/*===| 任务周期定义（当前 FreeRTOS tick = 1ms） |===*/
#define CHASSIS_TASK_PERIOD_TICKS               1U
#define GIMBAL_TASK_PERIOD_TICKS                1U
#define INS_TASK_PERIOD_TICKS                   1U
#define COMMUNICATE_TASK_PERIOD_TICKS           1U
#define ROBO_TASK_PERIOD_TICKS                  1U
#define DEFAULT_TASK_PERIOD_TICKS               10U

#endif
