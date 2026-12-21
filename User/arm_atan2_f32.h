/**
  ******************************************************************************
  * @file    arm_atan2_f32.h
  * @brief   CMSIS-DSP arm_atan2_f32() compatibility declaration.
  *
  * The CMSIS-DSP 1.6.0 bundled with this project (Drivers/CMSIS/DSP) does not
  * provide arm_atan2_f32().  The implementation in arm_atan2_f32.c is taken from
  * CMSIS-DSP 1.10.0 (Apache-2.0) so that code written for a newer DSP release
  * can still be used here.  If the project's CMSIS-DSP is later upgraded to
  * 1.10.0 or newer, remove arm_atan2_f32.c from the Keil project and include
  * <arm_math.h> directly instead of this header.
  ******************************************************************************
  */
#ifndef __ARM_ATAN2_F32_COMPAT_H__
#define __ARM_ATAN2_F32_COMPAT_H__

#include <arm_math.h>

#ifdef __cplusplus
extern "C" {
#endif

arm_status arm_atan2_f32(float32_t y, float32_t x, float32_t *result);

#ifdef __cplusplus
}
#endif

#endif /* __ARM_ATAN2_F32_COMPAT_H__ */
