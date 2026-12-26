#ifndef __FS_I6X_H__
#define __FS_I6X_H__

#include <stdint.h>

#define IBUS_FRAME_LEN      32

/* ----------------- RC Channel Definition (摇杆范围定义) ------------------- */
/* iBUS 协议里，摇杆的中立值（正中间）是 1500，两端分别是 1000 和 2000。
 * 这只是理论默认值；实测每个摇杆的两端/中位都不完全等于它，
 * ch1~4 各自的量程在 fs_i6x.c 的 RC_ChannelRange[] 里单独标定。 */
#define RC_CH_VALUE_MIN     ((uint16_t)1000)
#define RC_CH_VALUE_OFFSET  ((uint16_t)1500)
#define RC_CH_VALUE_MAX     ((uint16_t)2000)
#define RC_CH_VALUE_RANGE   ((uint16_t)500)

/* 单个摇杆的实测量程：raw 小于 mid 映射到 -1.0，大于 mid 映射到 +1.0 */
typedef struct
{
    uint16_t min;   /* 摇杆推到负向端点时的原始值（对应 -1.0） */
    uint16_t mid;   /* 摇杆回中时的原始值（对应 0.0） */
    uint16_t max;   /* 摇杆推到正向端点时的原始值（对应 +1.0） */
} RC_ChannelRange_t;

/* ----------------- RC Channel Definition (拨杆范围定义) ------------------- */
#define I6X_SW_UP    ((int8_t)1)        /*小陀螺*/
#define I6X_SW_MID   ((int8_t)0)        /*使能*/
#define I6X_SW_DOWN  ((int8_t)-1)       /*失能*/ 

/* 拨杆上下档的阈值：1500±300 以内视为中档 */
#define I6X_SW_THRESHOLD ((uint16_t)300) 

/* 失联保护：超过这么久没收到一帧有效 iBUS，就把所有通道按"回中"处理。
 * 没有这个判断的话，接收机断电 / 遥控器关机 / 排线松掉时，通道值会停在
 * 最后一帧，底盘会保持最后的速度一直跑下去。 */
#define IBUS_TIMEOUT_MS     100u

/* ----------------- Data Struct (数据存放结构体) -------------------- */
typedef struct __attribute__((packed))
{
    struct
    {
        uint16_t ch1; // 右摇杆水平
        uint16_t ch2; // 右摇杆垂直
		uint16_t ch3; // 左摇杆垂直
		uint16_t ch4; // 左摇杆水平
        uint16_t ch5; // SWC
        uint16_t ch6; // SWD
        uint16_t ch7; // SWB
        uint16_t ch8; // SWA
    }rc;
}RC_Ctl_t;

/* DMA直接接收的缓冲区，长度 = 一帧（32 字节） */
extern uint8_t sbus_dma_rx_buf[IBUS_FRAME_LEN];

/* 遥控通道数据 */
extern RC_Ctl_t RC_CtrlData;

/* 各摇杆的独立量程，数组下标即通道号（1~4），[0] 不使用 */
extern RC_ChannelRange_t RC_ChannelRange[5];

/* 初始化解析状态：通道回中、时间戳复位 */
void FS_i6x_Init(void);

/* 通道原始值 → 带死区的 -1.0 ~ 1.0；量程取 range（用 RC_ChannelRange[ch]） */
float Channel_Decode(uint16_t raw_value, uint16_t deadband, const RC_ChannelRange_t *range);

/* 拨杆原始值 → 开关状态 */
int8_t Switch_Decode(uint16_t raw_value);

/* 解析一段刚收到的原始字节（buf/len 直接来自 HAL 的 RxEvent 回调） */
void FS_i6x_ParseFrame(uint8_t *buf, uint16_t len);

#endif
