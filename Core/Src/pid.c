//
// Created by 15988 on 2026/12/4.
//

#include "pid.h"

// 1. 初始化并清零
//    积分限幅默认取输出上限，取自 HNU 框架 pid.c 的 MaxOut / IntegralLimit
void PID_Init(PID_t* pid, float kp, float ki, float kd, float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->integral_limit = (out_max > -out_min) ? out_max : -out_min;
    PID_Reset(pid);
}

// 2. 在线改增益，积分量保留，避免切参数时输出跳变
void PID_SetGains(PID_t* pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

// 3. 单独设置积分限幅
//    限幅收紧时把已有积分压回限幅内，避免设置之后第一拍输出跳变；取自 HNU 框架 pid.h
void PID_SetIntegralLimit(PID_t* pid, float limit)
{
    pid->integral_limit = (limit > 0.0f) ? limit : 0.0f;
    if (pid->integral > pid->integral_limit)
    {
        pid->integral = pid->integral_limit;
    }
    else if (pid->integral < -pid->integral_limit)
    {
        pid->integral = -pid->integral_limit;
    }
}

// 4. 清空积分与微分历史
void PID_Reset(PID_t* pid)
{
    pid->integral = 0.0f;
    pid->err_prev = 0.0f;
    pid->output = 0.0f;
}

// 5. 计算一拍 PID：梯形积分，输出按 out_min/out_max 限幅，积分按 integral_limit 限幅
float PID_Calc(PID_t* pid, float target, float actual, float dt)
{
    float err;
    float integral;
    float derivative;
    float out;

    // 1. dt 非法时保持上一次输出
    if (dt <= 0.0f)
    {
        return pid->output;
    }

    err = target - actual;

    // 2. 梯形积分，按 integral_limit 限幅
    integral = pid->integral + (pid->ki * dt) * 0.5f * (err + pid->err_prev);
    if (integral > pid->integral_limit)
    {
        integral = pid->integral_limit;
    }
    else if (integral < -pid->integral_limit)
    {
        integral = -pid->integral_limit;
    }

    derivative = (err - pid->err_prev) / dt;

    // 3. 计算输出，按 out_min/out_max 限幅
    out = pid->kp * err + integral + pid->kd * derivative;
    if (out > pid->out_max)
    {
        out = pid->out_max;
    }
    else if (out < pid->out_min)
    {
        out = pid->out_min;
    }

    pid->integral = integral;
    pid->err_prev = err;
    pid->output = out;

    return out;
}
