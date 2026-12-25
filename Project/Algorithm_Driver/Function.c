#include "Function.h"
#include "Define.h"
#include <math.h>

/*===|把角度折到 [-π, π)|===*/
float Angle_Wrap(float angle)
{
    angle = fmodf(angle + PI_F, TWO_PI_F);
    if (angle < 0.0f) {
        angle += TWO_PI_F;
    }
    return angle - PI_F;
}

/*===| 限幅 |===*/
void Limit_float(float *Input, float Up, float Down)
{
    if      (*Input > Up)   *Input = Up;
    else if (*Input < Down) *Input = Down;
}
void Limit_int(int *Input, int Up, int Down)
{
    if      (*Input > Up)   *Input = Up;
    else if (*Input < Down) *Input = Down;
}