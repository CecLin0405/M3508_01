#include "UART_Driver.h"
#include "fs_i6x.h"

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

//串口错误回调：ORE/FE/NE 之后 HAL 会停掉接收，必须在这里重新挂上
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart4)
	{
		__HAL_UART_CLEAR_OREFLAG(huart);
		IBUS_StartReceive();
	}
}


// 串口通信初始化
void UART_Init (void)
{
    FS_i6x_Init();
    IBUS_StartReceive();
}

