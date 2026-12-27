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
#define KP_FOLLOW                               5.0f     /* 底盘跟随关节相对角的增益 */
#define KD_FOLLOW                               0.1f    /* 跟随阻尼（底盘 gyro_z）；值小，主要靠轮速环阻尼 */
#define CHASSIS_FOLLOW_REL                      0U       /* 1: 底盘跟随关节相对角(解耦)；0: 旧的世界误差跟随 */
#define SW_STABLE_TICKS                         10U      /* 1ms × 10 = 10ms 去抖 */

/*===| 云台运动参数定义 |===*/
#define PI_F                                    3.14159265f
#define TWO_PI_F                                6.28318531f
#define YAW_RATE_MAX                            3.0f     /* rad/s 右摇杆满偏时的云台转速 */
#define JOINT_VEL_MAX                           10.0f    /* rad/s 关节相对底盘最大角速度 */
#define YAW_HEADING_KP                          1.0f     /* 比例系数，从小往大调 */
#define JOINT_FRONT                             -1.36f /* 云台初始位置，需实测机械零位 */
#define IMU_YAW_SIGN                            (+1.0f)  /* IMU 安装方向相反时改为 -1.0f */

/*===| 云台世界系前馈（底盘-云台解耦） |===*/
#define GIMBAL_USE_BASE_RATE_FF                 0U      /* 1: 关节速度目标 = 世界目标 - 底盘 yaw 角速度 */

/*===| IMU 温控参数定义 |===*/
#define BMI088_TARGET_HEAT                      40.0f    /* BMI088 目标温度(℃) */

/*===| 使能前陀螺零漂校准 |===*/
#ifndef PRE_ENABLE_CALIB_ENABLE
#define PRE_ENABLE_CALIB_ENABLE                 1U      /* 1: 每次从失能进入使能/小陀螺前，先静止采样更新 z 轴零偏；0: 关闭；也可用 -DPRE_ENABLE_CALIB_ENABLE=1U 临时打开 */
#endif
#define PRE_ENABLE_CALIB_SAMPLES                500U    /* 连续静止采样数（1ms × 500 = 0.5s） */
#define PRE_ENABLE_CALIB_TIMEOUT_MS             1500U   /* 最多等待多久；超时后沿用旧零偏使能，避免永久失能 */
#define PRE_ENABLE_CALIB_WHEEL_RPM_MAX          10.0f   /* 判定静止：四轮转速绝对值上限（转子 rpm） */
#define PRE_ENABLE_CALIB_GYRO_XY_MAX            0.50f   /* 判定静止：gyro x/y 角速度绝对值上限（rad/s）；不再用 z 轴原始值做门槛 */
#define PRE_ENABLE_CALIB_BIAS_MAX               1.00f   /* 原始 z 均值的合理性上限（rad/s）；原始零偏可能远大于 0.2 */

/*===| 任务周期定义（当前 FreeRTOS tick = 1ms） |===*/
#define CHASSIS_TASK_PERIOD_TICKS               1U
#define GIMBAL_TASK_PERIOD_TICKS                1U
#define INS_TASK_PERIOD_TICKS                   1U
#define COMMUNICATE_TASK_PERIOD_TICKS           1U
#define ROBO_TASK_PERIOD_TICKS                  1U
#define DEFAULT_TASK_PERIOD_TICKS               10U

#endif
