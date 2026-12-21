#include "Motor_DAMIAO_Driver.h"
#include "fdcan.h"

// 定义单个达妙电机结构体，只用于反馈和超时，不用于控制，控制直接使用库函数传参
Motor_Data_StructTypeDef Motor = {0};

// 反馈帧故障标志位
volatile uint8_t motor_fault = 0; // 1故障

// 电机状态机
static Motor_StateTypeDef Motor_state = MOTOR_STATE_DISABLED; /*默认失能，上层不允许达妙工作*/
static uint32_t Motor_state_timer = 0; // 状态机计时器,状态机超时判断

// 电机控制结构体
Motor_Control_StructTypeDef Motor_control = 
    {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}; // 默认位置环增益5.0，速度环增益2.0

//电机-达妙-指令-CAN发送(FDCAN，上位机CAN_ID)
void CAN_Send_Data_STD(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID, uint8_t *Data)
{
    FDCAN_TxHeaderTypeDef TxHeader;

    TxHeader.Identifier = CAN_ID;                  // 标准11位ID
    TxHeader.IdType = FDCAN_STANDARD_ID;           // 标准帧
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;       // 数据帧
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;       // 8字节
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;        // 不启用可变速率
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;         // 经典CAN（达妙默认通常不是CAN FD）
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    /* [FIX] 本函数在 TIM7 中断里调用，发送 FIFO 满时直接丢弃本帧，
     * 由调用方下一周期重发，避免总线异常时在中断里无超时死等。 */
    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
    {
        return;
    }
    (void)HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, Data);
}

// 初始化函数
void J4310_Init(FDCAN_HandleTypeDef *hfdcan)
{// 配置滤波器
    FDCAN_FilterTypeDef filter = {0};
    filter.IdType = FDCAN_STANDARD_ID;
	filter.FilterIndex = 0;
	filter.FilterType = FDCAN_FILTER_MASK;
	filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	filter.FilterID1 = 0x000;
	filter.FilterID2 = 0x000;// 啥也不滤
	
	HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT,FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

	if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK)
	{
		Error_Handler();   /* 滤波器没配好就不要再跑，否则收到的是无过滤数据 */
	}
    // 启动CAN
	if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
	{
		Error_Handler();
	}
	// 启动FIFO收到新值的中断
	if (HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
}

//电机-达妙-指令-使能（FDCAN，上位机CAN_ID）
void Motor_DM_CMD_Enable(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID)
{
    uint8_t DM_Enable_Data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};
    CAN_Send_Data_STD(hfdcan, CAN_ID, DM_Enable_Data);
}

//电机-达妙-指令-失能（FDCAN，上位机CAN_ID）
void Motor_DM_CMD_Disable(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID)
{
    uint8_t DM_Disable_Data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD};
    CAN_Send_Data_STD(hfdcan, CAN_ID, DM_Disable_Data);
}

//电机-达妙-指令-设置零点（FDCAN，上位机CAN_ID）
void Motor_DM_CMD_SetZero(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID)
{
    uint8_t DM_SetZero_Data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFE};
    CAN_Send_Data_STD(hfdcan, CAN_ID, DM_SetZero_Data);
}

//电机-达妙-指令-清除错误（FDCAN，上位机CAN_ID）
void Motor_DM_CMD_ClearErr(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID)
{
    uint8_t DM_ClearErr_Data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFB};
    CAN_Send_Data_STD(hfdcan, CAN_ID, DM_ClearErr_Data);
}

//电机-达妙-指令-MID控制（FDCAN，上位机CAN_ID，位置，速度，Kp，Kd，力矩）
uint8_t DM_Send_Data[8];
void Motor_DM_CMD_MIT(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID, float _pos, float _vel,float _KP, float _KD, float _torq)
{
    uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
    
    pos_tmp = DM_float_to_uint(_pos, P_MIN, P_MAX, 16);
    vel_tmp = DM_float_to_uint(_vel, V_MIN, V_MAX, 12);
    kp_tmp = DM_float_to_uint(_KP, KP_MIN, KP_MAX, 12);
    kd_tmp = DM_float_to_uint(_KD, KD_MIN, KD_MAX, 12);
    tor_tmp = DM_float_to_uint(_torq, T_MIN, T_MAX, 12);

    DM_Send_Data[0] = (pos_tmp >> 8);
    DM_Send_Data[1] = pos_tmp;
    DM_Send_Data[2] = (vel_tmp >> 4);
    DM_Send_Data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
    DM_Send_Data[4] = kp_tmp;
    DM_Send_Data[5] = (kd_tmp >> 4);
    DM_Send_Data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
    DM_Send_Data[7] = tor_tmp;
    
    CAN_Send_Data_STD(hfdcan, CAN_ID, DM_Send_Data);
}

//电机-达妙-指令-位置控制（FDCAN，上位机CAN_ID，位置，速度）
void Motor_DM_CMD_Position(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID, float Position, float Speed)
{
    float Position_Speed_Buf[2] = {Position, Speed};
    
    CAN_Send_Data_STD(hfdcan, CAN_ID, (uint8_t *)Position_Speed_Buf);
}

//电机-达妙-指令-速度控制（FDCAN，上位机CAN_ID，速度）
void Motor_DM_CMD_Speed(FDCAN_HandleTypeDef* hfdcan, uint16_t CAN_ID, float Speed)
{
    float Speed_Buf[1] = {Speed};
    
    CAN_Send_Data_STD(hfdcan, CAN_ID, (uint8_t *)Speed_Buf);
}

//电机-uint转float（供其他函数调用，根据.h文件内的范围进行数据映射）
float DM_uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

//电机-float转uint（供其他函数调用，根据.h文件内的范围进行数据映射）
int DM_float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}

//电机-达妙-存储反馈数据（CAN收到的反馈数组地址，电机数据结构体）
void Motor_DM_Storage_Data(uint8_t *Data, Motor_Data_StructTypeDef *Motor_Data_Struct)
{
    /*===| 协议解包 |===*/
    uint8_t Error_ID =  Data[0] >> 4;
    int p_int=(Data[1]<<8)|Data[2];
    int v_int=(Data[3]<<4)|(Data[4]>>4);
    int t_int=((Data[4]&0xF)<<8)|Data[5];
    int tempture=Data[7];
    
    /*===| 转移数据 |===*/
    Motor_Data_Struct->Angle = DM_uint_to_float(p_int, P_MIN, P_MAX, 16) / 2.0f/PI * 360.0f;// (-12.5,12.5)
    Motor_Data_Struct->Speed_RPM = DM_uint_to_float(v_int, V_MIN, V_MAX, 12) / 2.0f/PI * 360.0f;// (-45.0,45.0)
    Motor_Data_Struct->Torque = DM_uint_to_float(t_int, T_MIN, T_MAX, 12); //(-18.0,18.0)
    Motor_Data_Struct->Temperature = tempture;
    Motor_Data_Struct->Err_Code = Error_ID;
    
    /*===| 得到总角度值 |===*/
    if      (Motor_Data_Struct->Angle - Motor_Data_Struct->Angle_Last >  180)    Motor_Data_Struct->Round--;
    else if (Motor_Data_Struct->Angle - Motor_Data_Struct->Angle_Last < -180)    Motor_Data_Struct->Round++;
    Motor_Data_Struct->Total_Angle = 360.0f * Motor_Data_Struct->Round + Motor_Data_Struct->Angle - Motor_Data_Struct->Total_Angle_Offset;
    
    /*===| 记录编码器值 |===*/
    Motor_Data_Struct->Angle_Last = Motor_Data_Struct->Angle;
    
    if(Error_ID == 1)
    {
        Motor_Data_Struct->Ticker = 0;
        Motor_Data_Struct->If_Online = 1; // 1使能时，置1表示在线
    }
}

//电机-达妙1拖4-存储反馈数据（CAN收到的反馈数组地址，电机数据结构体）
void Motor_DM1to4_Storage_Data(uint8_t *Data, Motor_Data_StructTypeDef *Motor_Data_Struct)
{
    /*===| 协议解包 |===*/
    Motor_Data_Struct->Encoder = (int16_t)(Data[0] << 8 | Data[1]);
    Motor_Data_Struct->Speed_RPM = (int16_t)(Data[2] << 8 | Data[3]) / 100.0f;
    Motor_Data_Struct->Torque = (int16_t)(Data[4] << 8 |Data[5]);
    Motor_Data_Struct->Temperature = (int16_t)(Data[6]);
    
    Motor_Data_Struct->Angle = (Motor_Data_Struct->Encoder - 4096.0f) * 180.0f / 4096.0f;
    
    /*===| 得到总角度值 |===*/
    if      (Motor_Data_Struct->Encoder - Motor_Data_Struct->Encoder_Last >  4096)    Motor_Data_Struct->Round--;
    else if (Motor_Data_Struct->Encoder - Motor_Data_Struct->Encoder_Last < -4096)    Motor_Data_Struct->Round++;
    Motor_Data_Struct->Total_Angle = 360.0f * (Motor_Data_Struct->Round + Motor_Data_Struct->Encoder / 8192.0f) - Motor_Data_Struct->Total_Angle_Offset;
    
    /*===| 记录编码器值 |===*/
    Motor_Data_Struct->Encoder_Last = Motor_Data_Struct->Encoder;
    Motor_Data_Struct->Angle_Last = Motor_Data_Struct->Angle;
    
    Motor_Data_Struct->Ticker = 0;
    Motor_Data_Struct->If_Online = 1; 
}

//电机-达妙1拖4-发送电流控制帧（FDCAN，上位机CAN_ID，1号电机电流，2号电机电流，3号电机电流，4号电机电流）
void Motor_DM1to4_SendCurrent(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID, int16_t ID1_Currnet, int16_t ID2_Currnet, int16_t ID3_Currnet, int16_t ID4_Currnet)
{
    uint8_t Motor_Tx_Data[8];
        Motor_Tx_Data[1] = ID1_Currnet >> 8;
        Motor_Tx_Data[0] = ID1_Currnet & 0xFF;
    Motor_Tx_Data[3] = ID2_Currnet >> 8;
        Motor_Tx_Data[2] = ID2_Currnet & 0xFF;
    Motor_Tx_Data[5] = ID3_Currnet >> 8;
        Motor_Tx_Data[4] = ID3_Currnet & 0xFF;
    Motor_Tx_Data[7] = ID4_Currnet >> 8;
        Motor_Tx_Data[6] = ID4_Currnet & 0xFF;
    
        CAN_Send_Data_STD(hfdcan, CAN_ID, Motor_Tx_Data);
}

//电机-达妙1拖4-清除错误
void Motor_DM1to4_ClearErr(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID)
{
    uint8_t Motor_Tx_Data[8];
        Motor_Tx_Data[0] = CAN_ID & 0xFF;
        Motor_Tx_Data[1] = CAN_ID >> 8;
    Motor_Tx_Data[2] = 0x55;
        Motor_Tx_Data[3] = 0x3C;
    Motor_Tx_Data[4] = 0;
        Motor_Tx_Data[5] = 0;
    Motor_Tx_Data[6] = 0;
        Motor_Tx_Data[7] = 0;
    
        CAN_Send_Data_STD(hfdcan, 0x7FF, Motor_Tx_Data);
}

// 电机—自检(可以考虑拆出去)
void Motor_Timer_1ms(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID, Motor_Control_StructTypeDef *Motor_Control, uint8_t enable_request)
{
     /* ===== 外层不允许使能：强制失能并保持 ===== */
    if (!enable_request) /*0 失能,执行if内代码；非0 使能，跳过*/
    {
        if (Motor_state != MOTOR_STATE_DISABLED)
        {
            Motor_DM_CMD_Disable(hfdcan, CAN_ID);
            Motor_state = MOTOR_STATE_DISABLED;
            Motor_state_timer = 0;
            Motor.Ticker = 0;
            Motor.If_Online = 0;
            motor_fault = 0;
        }
        /*如果本来就是 DISABLED，每 10 个周期补发一次*/
        else if (++Motor_state_timer >= MOTOR_DISABLE_RESEND_TICKS)
        {
            Motor_state_timer = 0;
            Motor_DM_CMD_Disable(hfdcan, CAN_ID);  /* 周期重发，容忍丢帧 */
        }
        return;   /* 不往下走，禁止自动 Enable / 禁止发 MIT */
    }

    /* ===== 外层允许使能：从失能态回到握手起点 ===== */
    /*失能的一定在达妙下位逻辑之前改为使能*/
    if (Motor_state == MOTOR_STATE_DISABLED)
    {
        Motor_state = MOTOR_STATE_WAIT_ENABLE;
        Motor_state_timer = 0;
    }
    // 超时计时器限幅
    if (Motor.Ticker < 0xFFFF) Motor.Ticker++;
    // 重装载
    if (Motor.Ticker > OFFLINE_TICKS) Motor.If_Online = 0; // 超过50ms无反馈，判掉线

    // 状态机
    switch (Motor_state)
    {
        case MOTOR_STATE_WAIT_ENABLE:
            Motor_DM_CMD_Enable(hfdcan, CAN_ID);
            Motor_state_timer = 0;
            Motor_state = MOTOR_STATE_ENABLING;
            break;

        case MOTOR_STATE_ENABLING:
            Motor_state_timer++;
            // 收到正常反馈（Error_ID==1）则进入正常态
            if (Motor.If_Online && Motor.Err_Code == 1 && !motor_fault)
            {
                Motor_state = MOTOR_STATE_NORMAL;
                Motor_state_timer = 0;
            }
            else if (Motor_state_timer > ENABLE_TIMEOUT)
            {
                Motor_state = MOTOR_STATE_ERROR;   // 使能失败，转错误处理
                Motor_state_timer = 0;
            }
            break;

        case MOTOR_STATE_NORMAL:
            if (!Motor.If_Online || motor_fault)
            {
                Motor_state = MOTOR_STATE_ERROR;
                Motor_state_timer = 0;
                break;
            }
            // 正常：周期发 MIT 帧
            Motor_DM_CMD_MIT(hfdcan, CAN_ID,
                            Motor_Control->target_position, Motor_Control->target_velocity,
                            Motor_Control->target_kp, Motor_Control->target_kd, Motor_Control->target_torque);
            break;    

        case MOTOR_STATE_ERROR:
            // 先清错，再失能，再重新使能
            Motor_DM_CMD_ClearErr(hfdcan, CAN_ID);
            Motor_DM_CMD_Disable(hfdcan, CAN_ID);
            motor_fault = 0;
            Motor.If_Online = 0;
            Motor.Ticker = 0;
            Motor_state = MOTOR_STATE_WAIT_ENABLE;
            break;
        case MOTOR_STATE_DISABLED:
            // 失能态不应该走到这里，外层已经处理了
            break;
    }
}
   
