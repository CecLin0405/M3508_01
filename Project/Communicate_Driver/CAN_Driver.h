#ifndef __CAN_Driver__
#define __CAN_Driver__

#include "fdcan.h"

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);
void CAN_Filter_Init(FDCAN_HandleTypeDef *hfdcan);
void CAN_Send_Data_STD(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *TX_Data);
void CAN_Init(void);

#endif