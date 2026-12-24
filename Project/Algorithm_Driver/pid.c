#include "pid.h"
#include <math.h>

// PID核心算法

// 速度环（外环）
void PID_Calc_Out(PID_TypeDef *pid)
{
    // 计算误差
    pid->e = pid->target - pid->current;
    // 比例P
    pid->p_out = pid->Kp * pid->e;
    // 微分D：微分先行（用测量值差分，目标突变时不会产生冲击）
    pid->d_out = pid->Kd * (pid->last_current - pid->current);

    /* [FIX-14] 抗积分饱和。原来有两个问题：
     *   1) 误差一旦超出 I_Band 就把 i_out 直接清 0 —— 以后启用 Ki 时，
     *      误差跨过阈值那一拍积分量会突跳，输出跟着顶一下；
     *   2) 积分限幅只看 IntegralLimit，它可能比 MaxOutput 还大，
     *      积分项单独就能把输出顶到饱和，退饱和又要很久。
     * 现在：超出 I_Band 只冻结积分（不清零）；积分上限取 IntegralLimit 和
     * MaxOutput 中较小的那个；并且"输出已饱和、误差还在往同方向推"时不再
     * 累加（条件积分），避免越积越深。Ki = 0 时行为与原来完全一致。 */
    float i_limit = pid->IntegralLimit;
    if (i_limit > pid->MaxOutput)
    {
        i_limit = pid->MaxOutput;
    }
    if (i_limit < 0.0f)
    {
        i_limit = 0.0f;
    }

    if (fabs(pid->e) < pid->I_Band)
    {
        float i_next   = pid->i_out + pid->Ki * pid->e;
        float out_next = pid->p_out + i_next + pid->d_out;

        int push_up   = (out_next >  pid->MaxOutput) && (pid->e > 0.0f);
        int push_down = (out_next < -pid->MaxOutput) && (pid->e < 0.0f);

        if (!push_up && !push_down)
        {
            pid->i_out = i_next;
            // 限幅
            if (pid->i_out > i_limit)
            {pid->i_out = i_limit;
            }
            else if (pid->i_out < -i_limit)
            {pid->i_out = -i_limit;
            }
        }
    }
    /* 误差超出 I_Band：保持积分不动，等误差回到带内再继续累加 */

    // 总输出
    pid->total_out = pid->p_out + pid->i_out + pid->d_out;
    // 输出限幅
    if (pid->total_out > pid->MaxOutput)
    {pid->total_out = pid->MaxOutput;
    }
    else if (pid->total_out < -pid->MaxOutput)
    {pid->total_out = -pid->MaxOutput;
    }
    // 更新
    pid->last_e = pid->e;
    pid->last_current = pid->current;
}

// 电流环（内环）
void PID_Calc_In(PID_TypeDef *pid)
{// 计算误差
    pid->e = pid->target - pid->current;
    // 比例P
    pid->p_out = pid->Kp * pid->e;
    // 积分I
    // 积分分离（包含限幅）
    if (fabs(pid->e) < pid->I_Band)
    {pid->i_out += pid->Ki * pid->e; 
        // 限幅
        if (pid->i_out > pid->IntegralLimit)
        {pid->i_out = pid->IntegralLimit;
        }
        else if (pid->i_out < -pid->IntegralLimit)
        {pid->i_out = -pid->IntegralLimit;
        }
    }
    else
    {pid->i_out = 0; // 不启用
    }
    // 微分D
    pid->d_out = pid->Kd * (pid->e - pid->last_e);
    // 总输出
    pid->total_out = pid->p_out + pid->i_out + pid->d_out;
    // 输出限幅
    if (pid->total_out > pid->MaxOutput)
    {pid->total_out = pid->MaxOutput;
    }
    else if (pid->total_out < -pid->MaxOutput)
    {pid->total_out = -pid->MaxOutput;
    }
    // 更新
    pid->last_e = pid->e;
}


