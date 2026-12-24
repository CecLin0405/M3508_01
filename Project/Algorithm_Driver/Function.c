#include "Function.h"
#include "Define.h"

// 把角度折到 [-π, π)
float Angle_Wrap(float angle)
{
    angle = fmodf(angle + PI_F, TWO_PI_F);
    if (angle < 0.0f) {
        angle += TWO_PI_F;
    }
    return angle - PI_F;
}