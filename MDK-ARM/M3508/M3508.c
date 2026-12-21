// 用于M3508电机集群的解包和驱动

#include "M3508.h"

M3508_Motor motors[MOTOR_NUM] = 
{
	{.motor_ID = MOTOR_ID_1, .output_current = 0},
	{.motor_ID = MOTOR_ID_2, .output_current = 0},
	{.motor_ID = MOTOR_ID_3, .output_current = 0},
	{.motor_ID = MOTOR_ID_4, .output_current = 0}
};

// 准备发送结构体存放发送设置，为了每次不重配浪费内存，放到静态变量里去
static FDCAN_TxHeaderTypeDef tx_header_M3508 = {0};
// 初始化函数
void M3508_Init(FDCAN_HandleTypeDef *hfdcan)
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
    // 发送帧头
    tx_header_M3508.IdType = FDCAN_STANDARD_ID;
    tx_header_M3508.TxFrameType = FDCAN_DATA_FRAME;
    tx_header_M3508.DataLength = FDCAN_DLC_BYTES_8;
    tx_header_M3508.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header_M3508.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header_M3508.FDFormat = FDCAN_CLASSIC_CAN;
    tx_header_M3508.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header_M3508.MessageMarker = 0;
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

// M3508电机解包函数
// 输入CAN接收报文，输出电机结构体中的电机反馈数据
void M3508_Decode(uint8_t *rx_data, M3508_Motor *motor)
{// 预处理，拼接数据
    /* [FIX-15] 显式拼接：两个字节都先转 uint16_t 再移位，
     * 避免 "uint8_t 左移 8 位" 这种隐式提升造成的告警/未定义行为。 */
    uint16_t raw_angle   = (uint16_t)(((uint16_t)rx_data[0] << 8) | (uint16_t)rx_data[1]); // 机械角度 0~8191
    int16_t  raw_speed   = (int16_t)(((uint16_t)rx_data[2] << 8) | (uint16_t)rx_data[3]);  // 转速 rpm
    int16_t  raw_current = (int16_t)(((uint16_t)rx_data[4] << 8) | (uint16_t)rx_data[5]);  // 实际转矩电流
    uint8_t  raw_state   = rx_data[7];                                                     // 电机状态

    // 数值缩放（一圈是 8192 个刻度，原来写 8191 会让 360° 附近差 0.04°）
    motor->feedback.angle_degree = (float)raw_angle * (360.0f / 8192.0f);
    motor->feedback.speed_rpm = raw_speed;
    motor->feedback.current_raw = raw_current;
    motor->feedback.current_ampere = CURRENT_RAW_TO_AMP(raw_current);
    motor->feedback.temp = rx_data[6];
    motor->feedback.motor_state = raw_state;
}

// M3508电机驱动函数（电流控制）
// 传入目标电流，自动打包成8字节CAN报文发送
void M3508_Voltage_SendAll(FDCAN_HandleTypeDef *hfdcan, M3508_Motor *motors, uint8_t num)
{
    /* [FIX-3] bus-off 自恢复。
     * 总线上没有人应答（电调没上电 / H、L 接反 / 没有收发器 / 没共地）时，FDCAN 硬件
     * 会自动把 CCCR.INIT 置 1 进入 bus-off，并取消所有发送请求。但 HAL 的 State 仍停在
     * BUSY，AddMessageToTxFifoQ() 照常返回 HAL_OK —— 表现就是函数进去了、报文没发出去、
     * 也不进 Error_Handler。这里每个控制周期查一次，发现 INIT 被置 1 就手动清掉。 */
    if ((hfdcan->Instance->CCCR & FDCAN_CCCR_INIT) != 0U)
    {
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    }

    // 准备两个 8 字节存放报文，分别对应 0x200 和 0x1FF 报文的数据区，全部初始化
    uint8_t _200_tx_data[CAN_DATA_COUNT] = {0}; // 装1~4号电机
    uint8_t _1FF_tx_data[CAN_DATA_COUNT] = {0}; // 装5~8号电机
    // 设置两个标志位
    uint8_t _200_tx_flag = 0;
    uint8_t _1FF_tx_flag = 0;

    // 遍历所有电机，进行数据拼包
    for (int i = 0; i < num; i++)
    {// 取出电流,output是PID最终计算值
        int16_t vol = motors[i].output_current;
        // 检查电流并防止溢出，传入电流设为电机目标电流
        if (vol < TARGET_CURRENT_MIN)
        {vol = TARGET_CURRENT_MIN;
        }
        else if (vol > TARGET_CURRENT_MAX)
        {vol = TARGET_CURRENT_MAX;
        }
        // 取出ID
        uint8_t id = motors[i].motor_ID;
        /* [FIX-2] 原来 1~4 号把数据写进了 _1FF_tx_data，但下面发的却是 _200_tx_data（全 0），
         * 结果 0x200 帧的电流恒为 0A，电机永远不转；而 0x1FF 又从来不发。
         * 按手册 P8/P9：0x200 对应 ID1~4，0x1FF 对应 ID5~8。 */
        if (id >= 1 && id <= 4)
        {_200_tx_flag = 1;
            // 计算电机ID对应的偏移量 ID1->0 ID2->2 ID3->4 ID4->6
            uint8_t offset = (id - 1) * 2;
            // 存入对应的数据槽位
            _200_tx_data[offset] = (uint16_t)vol >> 8; // 高8位
            _200_tx_data[offset + 1] = (uint16_t)vol & 0xFF;// 低8位
        }
        else if (id >= 5 && id <= 8)   // [FIX-2] 原为 id <= 7，ID8 的电机被静默丢弃
        {_1FF_tx_flag = 1;
            // 计算电机ID对应的偏移量 ID5->0 ID6->2 ID7->4 ID8->6
            uint8_t offset = (id - 5) * 2;
            // 存入对应的数据槽位
            _1FF_tx_data[offset] = (uint16_t)vol >> 8; // 高8位
            _1FF_tx_data[offset + 1] = (uint16_t)vol & 0xFF;// 低8位
        }
        // 非法ID直接进行下一轮
    }

    // CAN发送数据,按需发送,在发送前赋ID
    // 邮箱为空时发送
    if (_200_tx_flag && HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) > 0)
    {tx_header_M3508.Identifier = 0X200;
        HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header_M3508, _200_tx_data);
    }
    if (_1FF_tx_flag && HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) > 0)
    {tx_header_M3508.Identifier = 0X1FF;
        HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header_M3508, _1FF_tx_data);
    }
}       
