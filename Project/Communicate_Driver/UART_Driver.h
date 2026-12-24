#ifndef __USART_Driver__
#define __USART_Driver__

#include "usart.h"

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void UART_Init (void);

#endif 