// 获取姿态角
#include "INS.h"
#include "bmi088.h"
#include "mahony.h"
#include "DWT.h"
#include "cmsis_os2.h"

/* Mahony 输出，供底盘跟随使用 */
static float gyro_z = 0.0f;

/* 数据就绪标志：EXTI 只负责置位，SPI 读取放到 INS 任务中 */
static volatile uint8_t ins_acc_ready = 0U;
static volatile uint8_t ins_gyro_ready = 0U;

/* 姿态解算就绪标志：由 INS 任务更新，供云台等其它任务查询 */
static volatile uint8_t ins_ready = 0U;

/* 温度控制分频计数，1ms × 100 = 100ms */
static uint16_t temp_cnt = 0U;

/* 初始化，在调度器启动前由 main 调用 */
void INS_Init(void)
{
    bmi088_init(&bmi088_data, IMU_SPI, CS_ACC_GPIO_Port, CS_ACC_Pin, CS_GYRO_GPIO_Port, CS_GYRO_Pin);
    bmi088_range_set(&bmi088_data, BMI088_ACC_RANGE_6, BMI088_GYRO_RANGE_2000);
    bmi088_temp_set(&bmi088_data, BMI088_TARGET_HEAT);
    Mahony_init(&Mahony_Data, 1000, 0.001f, 1.0f, 1.0f, 0.005f, 0.005f, 0.0f);

    ins_acc_ready = 0U;
    ins_gyro_ready = 0U;
    temp_cnt = 0U;
    gyro_z = 0.0f;
    ins_ready = 0U;
}

/* 姿态解算是否已就绪：开机零漂校准完成才返回 1 */
uint8_t INS_IsReady(void)
{
    return ins_ready;
}

/* 给决策层的getter */
float INS_GetGyroZ(void)
{
    return gyro_z;
}

// 温控：每 100ms 读取一次温度并控制加热
void Temp_Control(void)
{
    if (++temp_cnt >= 100U)
    {
        temp_cnt = 0U;
        bmi088_temp_ctrl(&bmi088_data);
    }
}

// EXTI 回调：只记录 BMI088 数据就绪，不在中断里做 SPI 读写
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == INT_ACC_Pin)
    {
        ins_acc_ready = 1U;
    }
    if (GPIO_Pin == INT_GYRO_Pin)
    {
        ins_gyro_ready = 1U;
    }
}

/* INS 1ms 任务 */
void INS_Task(void *argument)
{
    (void)argument;
    uint32_t wake = osKernelGetTickCount();
    uint32_t dwt_last = DWT_GetCount();

    for (;;)
    {
        /* 先清标志再读，避免清掉读取期间新到的中断标志 */
        if (ins_acc_ready)
        {
            ins_acc_ready = 0U;
            bmi088_acc_read(&bmi088_data);
        }
        if (ins_gyro_ready)
        {
            ins_gyro_ready = 0U;
            bmi088_gyro_read(&bmi088_data);
        }

        /* Mahony 积分使用DWT实测dt，不再用固定1ms */
        Mahony_Data.delta_time = DWT_GetDeltaT(&dwt_last);
        ins_ready = Mahony_exe();
        gyro_z = IMU_YAW_SIGN * Mahony_Data.gz;
        Temp_Control();

        wake += INS_TASK_PERIOD_TICKS;
        osDelayUntil(wake);
    }
}