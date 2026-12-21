#ifndef __ANGLE_WRAP_H__
#define __ANGLE_WRAP_H__

#define PI_F      3.14159265f
#define TWO_PI_F  6.28318531f

#define YAW_RATE_MAX     3.0f     /* rad/s 右摇杆满偏时的云台转速 */
#define JOINT_VEL_MAX    8.0f     /* rad/s，关节相对底盘最大角速度 */
#define YAW_HEADING_KP   1.0f     /* 比例系数，从小往大调 */

#define JOINT_FRONT  3.39403f   /* 云台初始位置 */ /*要去实测初始机械偏角，读joint_now变量，是角度，不是弧度 */

/* BMI088 Yaw / gyro_z 的符号：正常安装取 +1.0f，IMU 反馈方向相反时取 -1.0f。*/
/*不扩大数值，只是改变符号*/
#define IMU_YAW_SIGN  (+1.0f)

extern float aim_yaw;
extern float err_yaw;
extern float gyro_z;
extern float joint_front;
extern float target_joint;
extern float joint_now;

float Angle_Wrap(float angle);

#endif
