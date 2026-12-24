#include "CAN_Driver.h"
#include "M3508.h"
#include "Motor_DAMIAO_Driver.h"
#include "Define.h"

// CAN-中断回调接收数据
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {uint8_t can_rx_data[64] = {0};
        FDCAN_RxHeaderTypeDef rx_header = {0};
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, can_rx_data) == HAL_OK)
            {if ((rx_header.DataLength <= 8U) && (rx_header.RxFrameType == FDCAN_DATA_FRAME))
            {uint16_t CAN_RX_ID = rx_header.Identifier;   
                /*===| 云台电机数据 |===*/
                if      (hfdcan == &Gimbal_Yaw_CAN      && CAN_RX_ID == Gimbal_Yaw_Feedback_CAN_ID)
                {
                    uint8_t err_code = can_rx_data[0] >> 4;
                    if (err_code >= 8U)
                    {
                        motor_fault = 1U;
                    }
                    else if (err_code == 1U)
                    {
                        motor_fault = 0U;
                    }
                    Motor_DM_Storage_Data(can_rx_data, &Motor);
                }

                /*===| 底盘电机数据 |===*/
                else if (hfdcan == &Chassis_Motor_CAN   && CAN_RX_ID == Chassis_Motor1_Feedback_CAN_ID)   M3508_Decode(can_rx_data, &motors[0]);
                else if (hfdcan == &Chassis_Motor_CAN   && CAN_RX_ID == Chassis_Motor2_Feedback_CAN_ID)   M3508_Decode(can_rx_data, &motors[1]);
                else if (hfdcan == &Chassis_Motor_CAN   && CAN_RX_ID == Chassis_Motor3_Feedback_CAN_ID)   M3508_Decode(can_rx_data, &motors[2]);
                else if (hfdcan == &Chassis_Motor_CAN   && CAN_RX_ID == Chassis_Motor4_Feedback_CAN_ID)   M3508_Decode(can_rx_data, &motors[3]);
            }
        }
    }	
}

// CAN-配置滤波器
void CAN_Filter_Init(FDCAN_HandleTypeDef *hfdcan) 
{
    // 配置滤波器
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
}

//CAN-发送标准帧(FDCAN, CANID，发送数据数组（八字节））
void CAN_Send_Data_STD(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *TX_Data)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    // 发送帧头
    TxHeader.Identifier = ID;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;
    
    // 发送
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, TX_Data);
}

// 初始化函数
void CAN_Init(void)
{
    /* 顺序必须是：配滤波器 -> 启动 CAN -> 打开 RX FIFO0 中断。*/
    CAN_Filter_Init(&Gimbal_Yaw_CAN);
    CAN_Filter_Init(&Chassis_Motor_CAN);

    if (HAL_FDCAN_Start(&Gimbal_Yaw_CAN) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_Start(&Chassis_Motor_CAN) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_FDCAN_ActivateNotification(&Gimbal_Yaw_CAN, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&Chassis_Motor_CAN, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
    {
        Error_Handler();
    }
}