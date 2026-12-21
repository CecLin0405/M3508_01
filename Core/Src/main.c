/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.、
	
	
	
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "M3508.h"
#include "pid.h"
#include "fs_i6x.h"
#include "chassis.h"
#include "Motor_DAMIAO_Driver.h"
#include "bmi088.h"
#include "Mahony.h"
#include "gimbal.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BMI088_TARGET_HEAT 40.0f // BMI088目标温度
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static volatile uint16_t temp_cnt = 0; /* 静态变量，用来数 1ms 的节拍 */
static uint8_t yaw_inited = 0; /* Mahony yaw 是否已经完成第一次连续化 */
static float yaw_last = 0.0f;  /* 上一拍的 Mahony yaw(rad)，用于跨 ±180° 连续化 */
static uint8_t aim_inited = 0; /* 云台目标是否已经同步过实际关节角 */
static ChassisMode_t last_chassis_mode = CHASSIS_MODE_DISABLED; /* 用于检测模式切换 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void IBUS_StartReceive(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Init_All_PID(void) 
{
	/* ============================ 参数整定说明 ============================
	 * 整定顺序（务必按序，一次只动一个参数）：
	 *   1) 只调 Kp：目标给 200 rpm，从 1 开始往上加，加到刚好开始振荡为止，
	 *      再退回到它的一半。这时的转速响应应该干净、无啸叫。
	 *   2) 再加 Ki 消静差。Ki 大了会出现低频"悠"（转速一冲一掉），悠就回调。
	 *   3) Kd 保持 0：转速信号噪声大，微分只会放大抖动。
	 *   4) 最后再放大 MaxOutput（电流上限），它是功率和加速能力的上限。
	 * 判据：同一档目标下转速应稳定在目标附近；如果轮子又开始正反来回抖，
	 *      说明增益回到了继电器状态，先降 Kp，别碰 Ki。
	 * ==================================================================== */
	/* ---------------- 轮子 1（电机 ID = 1）---------------- */
	motors[0].speed_pid.Kp = 10.0f;      /* 100 rpm 误差 → 1000 count(1.2 A) */
	motors[0].speed_pid.Ki = 0.01f;
	motors[0].speed_pid.Kd = 0.0f;
	motors[0].speed_pid.I_Band = 1000.0f;
	motors[0].speed_pid.IntegralLimit = 6000.0f;
	motors[0].speed_pid.MaxOutput    = 6000.0f;

	motors[0].target_speed_rpm = 0.0f;  /* input 0~8000 */

	/* ---------------- 轮子 2（电机 ID = 2）---------------- */
	motors[1].speed_pid.Kp = 10.0f;
	motors[1].speed_pid.Ki = 0.01f;
	motors[1].speed_pid.Kd = 0.0f;
	motors[1].speed_pid.I_Band = 1000.0f;
	motors[1].speed_pid.IntegralLimit = 6000.0f;
	motors[1].speed_pid.MaxOutput    = 6000.0f;

	motors[1].target_speed_rpm = 0.0f;

	/* ---------------- 轮子 3（电机 ID = 3）---------------- */
	motors[2].speed_pid.Kp = 10.0f;
	motors[2].speed_pid.Ki = 0.01f;
	motors[2].speed_pid.Kd = 0.0f;
	motors[2].speed_pid.I_Band = 1000.0f;
	motors[2].speed_pid.IntegralLimit = 6000.0f;
	motors[2].speed_pid.MaxOutput    = 6000.0f;
	motors[2].target_speed_rpm = 0.0f;

	/* ---------------- 轮子 4（电机 ID = 4）---------------- */
	motors[3].speed_pid.Kp = 20.0f;
	motors[3].speed_pid.Ki = 0.01f;
	motors[3].speed_pid.Kd = 0.0f;
	motors[3].speed_pid.I_Band = 1000.0f;
	motors[3].speed_pid.IntegralLimit = 6000.0f;
	motors[3].speed_pid.MaxOutput    = 6000.0f;

	motors[3].target_speed_rpm = 0.0f;

	/*---------------- 云台 yaw（达妙电机）-------------------*/
	/* [TUNE] 仅本次整定：PID 每 1ms 调用一次且积分未乘 dt，按采样执行。
	 * 内环 P 原为 1.0，远小于积分作用，速度环阻尼不足是低阻尼摆动的主因，先大幅提高。
	 * 以下内环增益按电机 TMAX=10N·m、代码 T_MIN/T_MAX=±16384 估算；
	 * 若实际 TMAX 不是 10N·m，内环 Kp 应约按 10/TMAX 等比缩放。 */
	/*外环*/
	Motor_control.angle_pid.Kp = 10.0f;
	Motor_control.angle_pid.Ki = 0.1f;      /* 0.01/ms ≈ 10/s^2，避免原先0.5/ms过大 */
	Motor_control.angle_pid.Kd = 0.0f;
	Motor_control.angle_pid.I_Band = 2.0f;
	Motor_control.angle_pid.IntegralLimit = 10.0f;
	Motor_control.angle_pid.MaxOutput = 20.0f;
	/*内环*/
	Motor_control.speed_pid.Kp = 1100.0f;
	Motor_control.speed_pid.Ki = 0.5f;
	Motor_control.speed_pid.Kd = 0.0f;
	Motor_control.speed_pid.I_Band = 1000.0f;
	Motor_control.speed_pid.IntegralLimit = 11800.0f;
	Motor_control.speed_pid.MaxOutput = 11800.0f;

	Motor_control.target_torque = 0.0f; /* -16384 ~ 16384 */
}

// 重挂IBUS接收，IDLE断帧中断触发
static void IBUS_StartReceive(void)
{
	if (HAL_UARTEx_ReceiveToIdle_DMA(&huart4, sbus_dma_rx_buf, IBUS_FRAME_LEN) != HAL_OK)
	{
		(void)HAL_UART_AbortReceive(&huart4);
		(void)HAL_UARTEx_ReceiveToIdle_DMA(&huart4, sbus_dma_rx_buf, IBUS_FRAME_LEN);
	}

	__HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM6_Init();
  MX_FDCAN3_Init();
  MX_FDCAN2_Init();
  MX_TIM7_Init();
  MX_UART4_Init();
  MX_SPI4_Init();
  /* USER CODE BEGIN 2 */
  M3508_Init(&hfdcan3);
  J4310_Init(&hfdcan2);
  Init_All_PID();
  bmi088_init(&bmi088_data, &hspi4, CS_ACC_GPIO_Port, CS_ACC_Pin, CS_GYRO_GPIO_Port, CS_GYRO_Pin);
  bmi088_range_set(&bmi088_data, BMI088_ACC_RANGE_6, BMI088_GYRO_RANGE_2000);
  bmi088_temp_set(&bmi088_data, BMI088_TARGET_HEAT);
  Mahony_init(&Mahony_Data, 1000, 0.001f, 1.0f, 1.0f, 0.005f, 0.005f, 0.0f);
  FS_i6x_Init();                 /* 先把通道值/时间戳复位，再开接收 */
  HAL_TIM_Base_Start_IT(&htim6);
  HAL_TIM_Base_Start_IT(&htim7);
  IBUS_StartReceive();           /* IBUS：DMA + IDLE 断帧，失败会自动重挂 */
  HAL_Delay(100); 
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	// 温控
	if (temp_cnt >= 100)
	{bmi088_temp_ctrl(&bmi088_data);
		temp_cnt = 0;
	}
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV3;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
// EXTI回调，接收BMI088数据
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{// ACC
	if (GPIO_Pin == INT_ACC_Pin)
	{bmi088_acc_ready_callback(&bmi088_data);
	}
	// GYRO
	if (GPIO_Pin == INT_GYRO_Pin)
	{bmi088_gyro_ready_callback(&bmi088_data);
	}
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{// 底盘
	if (hfdcan == &hfdcan3)
	{if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
		{uint8_t can_rx_data[64] = {0};
			FDCAN_RxHeaderTypeDef rx_header = {0};
			if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, can_rx_data) == HAL_OK)
			 {if ((rx_header.DataLength <= 8U) && (rx_header.RxFrameType == FDCAN_DATA_FRAME))
				{uint8_t physical_id = rx_header.Identifier - 0x200;
					// 轮询所有电机匹配ID，匹配到就解码
					for (uint8_t i = 0; i < MOTOR_NUM; i++) 
					{if (motors[i].motor_ID == physical_id)
						{M3508_Decode(can_rx_data, &motors[i]);
							break;
						}
					}
				}
			}
		}
  	}
	// 云台
	if (hfdcan == &hfdcan2)
		{
			if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
			{uint8_t can_rx_data[64] = {0};
				FDCAN_RxHeaderTypeDef rx_header = {0};
				if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, can_rx_data) == HAL_OK)
				 {if ((rx_header.DataLength <= 8U) && (rx_header.RxFrameType == FDCAN_DATA_FRAME))
					{if (rx_header.Identifier == MOTOR_FEEDBACK_ID)
						{uint8_t temp_code = can_rx_data[0] >> 4;
							if (temp_code >= 8)
							{motor_fault = 1;} // 反馈帧故障标志位
							else if (temp_code == 1)
							{motor_fault = 0;} // 清除故障标志位
							Motor_DM_Storage_Data(can_rx_data, &Motor);
						}
					}
				}
			}
		}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{// 底盘
	if (htim == &htim6)
  {
		// 遥控器数值取出
		/*拨杆值*/
		int8_t sw_level = Switch_Decode(RC_CtrlData.rc.ch5);
		Chassis_UpdateMode(sw_level);

		 if (Chassis_GetMode() == CHASSIS_MODE_DISABLED)
    	{
			Chassis_SetVelocity(0.0f, 0.0f, 0.0f);
			for (int i = 0; i < MOTOR_NUM; i++)
			{
				motors[i].target_speed_rpm = 0.0f;
				motors[i].output_current = 0;
			}
			/* 失能时仍然要发 0 电流帧，不要直接 return 不发 */
    	}

		else
		{
			/*速度*/
			chassis_speed.cmd.vy = (float)((Channel_Decode(RC_CtrlData.rc.ch4, 30)) * CHASSIS_VY_MAX);
			chassis_speed.cmd.vx = (float)((Channel_Decode(RC_CtrlData.rc.ch3, 80)) * CHASSIS_VX_MAX);
			if (Chassis_GetMode() == CHASSIS_MODE_ENABLED)
			{
				chassis_speed.cmd.w = KP_FOLLOW * Angle_Wrap(err_yaw) - KD_FOLLOW * gyro_z;
			}
			else if (Chassis_GetMode() == CHASSIS_MODE_SPIN)
			{
				chassis_speed.cmd.w = (float)Chassis_GetSpinDir() * CHASSIS_SPIN_WZ;
			}
			else {chassis_speed.cmd.w = 0.0f;}
			// 解算并设定目标值
			Chassis_ConvertVelocity(chassis_speed.cmd.vx, chassis_speed.cmd.vy);
			Chassis_SetVelocity(chassis_speed.convert.vx_body, chassis_speed.convert.vy_body, chassis_speed.cmd.w);
			
			for (int i = 0; i < MOTOR_NUM; i++)
			{
				motors[i].speed_pid.target  = motors[i].target_speed_rpm;
				motors[i].speed_pid.current = motors[i].feedback.speed_rpm;
				PID_Calc_Out(&motors[i].speed_pid);
				motors[i].output_current = (int16_t)motors[i].speed_pid.total_out;
			}
		}
		M3508_Voltage_SendAll(&hfdcan3, motors, MOTOR_NUM);
  }
	// 云台
	if (htim == &htim7)
	{
		uint8_t enable_request = (Chassis_GetMode() != CHASSIS_MODE_DISABLED); /*0 失能；非0 使能*/
		// IMU读取
		Mahony_exe();
		gyro_z = IMU_YAW_SIGN * Mahony_Data.gz;
		if (gimbal_flag)
		{
			gimbal_flag=0;
			Motor_control.target_position = 0; 
  			Motor_control.target_velocity = 0; 
  			Motor_control.target_torque = 0;  
		  
			return;// 结束本次中断
		}

		// 遥控器数值取出
		if (motor_flag)
		{
			/* Mahony yaw 是度，而且会在 ±180° 折返；换算成弧度并连续化 */
			float yaw_now = IMU_YAW_SIGN * Mahony_Data.yaw * (PI_F / 180.0f);
			if (!yaw_inited)
			{
				base_yaw = yaw_now;
				yaw_last = yaw_now;
				yaw_inited = 1;
			}
			else
			{
				base_yaw += Angle_Wrap(yaw_now - yaw_last);
				yaw_last = yaw_now;
			}

			/* 第一次就绪、或切换模式时，把云台目标同步到当前实际姿态，避免目标跳变 */
			ChassisMode_t mode = Chassis_GetMode();
			joint_now = Motor.Total_Angle * (PI_F / 180.0f);
			if (!aim_inited || mode != last_chassis_mode)
			{
				/* joint_front 保持固定机械零位，不再用当前关节角覆盖；
				 * 用当前关节角初始化云台世界目标，避免目标跳变，同时不改变“云台正方向”。 */
				aim_yaw = base_yaw + (joint_now - joint_front);
				err_yaw = 0.0f;            /* 清掉底盘跟随误差 */
				aim_inited = 1;
				last_chassis_mode = mode;
			}

			float rate_yaw = 0;
			rate_yaw = (float)(Channel_Decode(RC_CtrlData.rc.ch1, 50) * YAW_RATE_MAX);
			float speed_factor_yaw = 0.001f;
			aim_yaw += rate_yaw * speed_factor_yaw;
			// 解算并设定目标值
			err_yaw = aim_yaw - base_yaw;

			// PID 不使用达妙MIT自带的
			 /* [新增] 关节反馈，统一 rad / rad/s */
			joint_now = Motor.Total_Angle * (PI_F / 180.0f);
			float joint_vel = Motor.Speed_RPM * (PI_F / 180.0f);

			/* [FIX P0-1] yaw 关节允许连续多圈：位置环目标不能用 Angle_Wrap，
			 * 否则小陀螺自转时每半圈目标会跳变 2π；反馈 Total_Angle 本身也是多圈的。 */
			target_joint = joint_front + err_yaw;
			Motor_control.angle_pid.target  = target_joint;
			Motor_control.angle_pid.current = joint_now;
			PID_Calc_Out(&Motor_control.angle_pid);

			/* [新增] 位置环输出作为速度环目标，限幅到最大关节角速度 */
			float vel_target = Motor_control.angle_pid.total_out;
			if (vel_target >  JOINT_VEL_MAX) vel_target =  JOINT_VEL_MAX;
			if (vel_target < -JOINT_VEL_MAX) vel_target = -JOINT_VEL_MAX;

			/* [新增] 速度环：目标 = 位置环输出，反馈 = joint_vel */
			Motor_control.speed_pid.target  = vel_target;
			Motor_control.speed_pid.current = joint_vel;
			PID_Calc_In(&Motor_control.speed_pid);

			/* [新增] 速度环输出给力矩，clamp 到 T_MIN/T_MAX */
			float tq = Motor_control.speed_pid.total_out;
			if (tq > T_MAX) tq = T_MAX;
			if (tq < T_MIN) tq = T_MIN;
			Motor_control.target_torque = tq;

			/* [修改] 关闭达妙内部位置/速度环，只吃前馈力矩 */
			Motor_control.target_position = 0.0f;
			Motor_control.target_velocity = 0.0f;
			Motor_control.target_kp = 0.0f;
			Motor_control.target_kd = 0.0f;

			/* 失能时清积分和力矩，避免重新使能冲击 */
			if (!enable_request)
			{
				Motor_control.target_torque = 0.0f;
				Motor_control.angle_pid.i_out = 0.0f;
				Motor_control.speed_pid.i_out = 0.0f;
			}

			// 发送
			Motor_Timer_1ms(&hfdcan2, MOTOR_MASTER_ID, &Motor_control, enable_request);
		}
	}

	// 温度控制
	temp_cnt++;
}
//串口错误回调：ORE/FE/NE 之后 HAL 会停掉接收，必须在这里重新挂上
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart4)
	{
		__HAL_UART_CLEAR_OREFLAG(huart);
		IBUS_StartReceive();
	}
}

// IBUS 接收事件回调（IDLE 断帧 或 DMA 收满 25 字节）
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	/* 只处理 SBUS 这一路。原来重挂 DMA 的代码写在这个 if 外面，
	 * 一旦别的串口也开接收，就会拿 huart1 的句柄/缓冲区去重挂，直接坏掉。 */
	if (huart != &huart4)
	{
		return;
	}

	FS_i6x_ParseFrame(sbus_dma_rx_buf, Size);

	IBUS_StartReceive();
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
