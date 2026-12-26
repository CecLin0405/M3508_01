#include "fs_i6x.h"
#include "stm32g4xx_hal.h"   /* HAL_GetTick */
#include <stddef.h>

/* 上电默认值必须是"中位"，绝对不能是 0！
 * C 语言把全局变量默认清零，而 0 远小于 iBUS 的最小值 1000，
 * 在 Channel_Decode() 里会被算成 -1.0（满杆），
 * 结果就是"遥控器没开机，一上电底盘满速自转"。 */
RC_Ctl_t RC_CtrlData =
{
    .rc = { .ch1 = RC_CH_VALUE_OFFSET,
            .ch2 = RC_CH_VALUE_OFFSET,
            .ch3 = RC_CH_VALUE_OFFSET,
		    .ch4 = RC_CH_VALUE_OFFSET,
            .ch5 = RC_CH_VALUE_OFFSET,
            .ch6 = RC_CH_VALUE_OFFSET,
            .ch7 = RC_CH_VALUE_OFFSET,
		    .ch8 = RC_CH_VALUE_OFFSET}
};

/* 各摇杆的独立实测量程，下标 = 通道号（1~4），[0] 不使用。
 * 标定方法：把对应摇杆分别推到两端、回中，读出 RC_CtrlData.rc.chN 的实际值，
 * 填到下面的 min / mid / max。量程里填的不是 1000/1500/2000 也没关系，
 * Channel_Decode() 会按 mid 分别对正向、负向量程做归一化。
 * 默认值与原行为完全一致（1000 / 1500 / 2000）。 */
RC_ChannelRange_t RC_ChannelRange[5] =
{
    { 0, 0, 0 },                                                        /* [0] 不使用 */
    { 1039, 1494, 1952 },           /* ch1 右摇杆水平 */
    { RC_CH_VALUE_MIN, RC_CH_VALUE_OFFSET, RC_CH_VALUE_MAX },           /* ch2 右摇杆垂直 */
    { 1070, 1505, 1992 },                               /* ch3 左摇杆垂直 */
    { 1011, 1502, 1986 },                               /* ch4 左摇杆水平 */
};

/* DMA 接收缓冲区：长度必须正好等于一帧 iBUS（32 字节），这是整个方案的前提 */
uint8_t sbus_dma_rx_buf[IBUS_FRAME_LEN];

/* 最近一次收到有效帧的时刻，失联超时判断用 */
static volatile uint32_t ibus_last_tick = 0;

void FS_i6x_Init(void)
{
    RC_CtrlData.rc.ch1 = RC_CH_VALUE_OFFSET;
    RC_CtrlData.rc.ch2 = RC_CH_VALUE_OFFSET;
    RC_CtrlData.rc.ch3 = RC_CH_VALUE_OFFSET;
	RC_CtrlData.rc.ch4 = RC_CH_VALUE_OFFSET;
    RC_CtrlData.rc.ch5 = RC_CH_VALUE_OFFSET;
    RC_CtrlData.rc.ch6 = RC_CH_VALUE_OFFSET;
    RC_CtrlData.rc.ch7 = RC_CH_VALUE_OFFSET;
	RC_CtrlData.rc.ch8 = RC_CH_VALUE_OFFSET;
    // 初始时间戳设为“已经超时”，避免上电后还没收到第一帧就暂时被当成中档
    ibus_last_tick = HAL_GetTick() - IBUS_TIMEOUT_MS - 1U;
}

/**
  * @brief  校验位计算
  * @param  buf 指向一帧的起始字节（0x20 0x40）
  * @retval 0xFFFF - sum(字节 0~29)，结果以小端放在字节 30(低)、31(高)
  */
static uint16_t IBUS_CalcChecksum(const uint8_t *buf)
{
    uint16_t sum = 0xFFFFU;

    for (int i = 0; i < IBUS_FRAME_LEN - 2; i++)
    {
        sum = (uint16_t)(sum - buf[i]);
    }

    return sum;
}

/**
  * @brief  解析一帧 iBUS，只留下底盘用到的三路摇杆数据
  * @param  pData 指向一帧的起始字节（必须指向 0x20 0x40）
  */
static void RemoteDataProcess(uint8_t *pData)
{
    if (pData == NULL) return;

    /* 小端：ch1 = 字节2(低) + 字节3(高)；ch2 = 字节4/5；ch3 = 字节6/7 */
    RC_CtrlData.rc.ch1 = ((uint16_t)pData[3] << 8) | (uint16_t)pData[2];
    RC_CtrlData.rc.ch2 = ((uint16_t)pData[5] << 8) | (uint16_t)pData[4];
    RC_CtrlData.rc.ch3 = ((uint16_t)pData[7] << 8) | (uint16_t)pData[6];
    RC_CtrlData.rc.ch4 = ((uint16_t)pData[9] << 8) | (uint16_t)pData[8];
    RC_CtrlData.rc.ch5 = ((uint16_t)pData[11] << 8) | (uint16_t)pData[10];
    RC_CtrlData.rc.ch6 = ((uint16_t)pData[13] << 8) | (uint16_t)pData[12];
    RC_CtrlData.rc.ch7 = ((uint16_t)pData[15] << 8) | (uint16_t)pData[14];
    RC_CtrlData.rc.ch8 = ((uint16_t)pData[17] << 8) | (uint16_t)pData[16];
    

    /* 刷新"最近一次收到有效帧"的时刻，供 Channel_Decode 判断失联 */
    ibus_last_tick = HAL_GetTick();
}

/**
  * @brief  将遥控器通道原始值映射为带死区的 -1.0 ~ 1.0 比例值
  * @param  raw_value 原始值（范围由 range 指定，不再固定 1000 ~ 2000）
  * @param  deadband  死区大小（相对 range->mid 的原始值单位）
  * @param  range     该通道的实测量程（min / mid / max）
  */
float Channel_Decode(uint16_t raw_value, uint16_t deadband, const RC_ChannelRange_t *range)
{
    /* 失联保护：超过 IBUS_TIMEOUT_MS 没收到一帧有效数据，直接按回中返回。
     * 否则接收机断电 / 遥控器关机 / 排线松动时，通道值会停在最后一帧，
     * 底盘会保持最后的速度一直跑下去。 */
    if ((uint32_t)(HAL_GetTick() - ibus_last_tick) > IBUS_TIMEOUT_MS)
    {
        return 0.0f;
    }

    if (range == NULL)
    {
        return 0.0f;
    }

    int32_t offset = (int32_t)raw_value - (int32_t)range->mid;
    int32_t db     = (int32_t)deadband;
    int32_t span;

    /* 死区判断，同时取该方向的半程量程：正向用 max-mid，负向用 mid-min */
    if (offset > db)
    {
        offset -= db;               /* 扣除死区 */
        span = (int32_t)range->max - (int32_t)range->mid - db;
    }
    else if (offset < -db)
    {
        offset += db;
        span = (int32_t)range->mid - (int32_t)range->min - db;
    }
    else
    {
        return 0.0f;
    }

    /* 量程配置异常（端点填反或比死区还小）时按回中处理，避免除零/反向满杆 */
    if (span <= 0)
    {
        return 0.0f;
    }

    /* 映射到 -1.0 ~ 1.0 */
    float result = (float)offset / (float)span;

    /* 映射值限幅 */
    if (result > 1.0f)       { result =  1.0f; }
    else if (result < -1.0f) { result = -1.0f; }

    return result;
}

/**
  * @brief  将单个拨杆原始值转换为开关状态
  * @param  raw_value 原始值（1000 ~ 2000）
  * @retval I6X_SW_UP / I6X_SW_MID / I6X_SW_DOWN
  * @note   失联时统一返回 MID 作为安全态；
  *         两档开关只会在 UP/DOWN 之间跳，MID 不会出现。
  */
int8_t Switch_Decode(uint16_t raw_value)
{
    /* 失联保护：与 Channel_Decode 保持一致 */
    if ((uint32_t)(HAL_GetTick() - ibus_last_tick) > IBUS_TIMEOUT_MS)
    {
        return I6X_SW_DOWN; // 0
    }

    if (raw_value > (uint16_t)(RC_CH_VALUE_OFFSET + I6X_SW_THRESHOLD))
    {
        return I6X_SW_UP; // 1
    }
    else if (raw_value < (uint16_t)(RC_CH_VALUE_OFFSET - I6X_SW_THRESHOLD))
    {
        return I6X_SW_DOWN; // -1
    }
    else
    {
        return I6X_SW_MID; // 0
    }
}

/**
  * @brief  解析一段刚收到的原始字节
  * @param  buf 本次收到的字节（DMA 缓冲区）
  * @param  len 本次实际收到的字节数（HAL 回调给出的 Size）
  * @note   正常情况下 len == 32 且 buf[0]==0x20、buf[1]==0x40。
  *         若出现 31/33 字节等异常，这里逐字节找帧头，能容忍 ±n 的偏移；
  *         校验不过就丢掉本次数据 —— 遥控是 ~143Hz 的连续流，丢一帧无感。
  */
void FS_i6x_ParseFrame(uint8_t *buf, uint16_t len)
{
    if (buf == NULL) return;

    for (uint16_t i = 0; (uint16_t)(i + IBUS_FRAME_LEN) <= len; i++)
    {
        if (buf[i] != 0x20 || buf[i + 1] != 0x40) continue;

        uint16_t rx_sum = (uint16_t)buf[i + IBUS_FRAME_LEN - 2] |
                          ((uint16_t)buf[i + IBUS_FRAME_LEN - 1] << 8);

        if (IBUS_CalcChecksum(&buf[i]) == rx_sum)
        {
            RemoteDataProcess(&buf[i]);
            return;
        }
    }
}

