//
// Created by 15988 on 2026/12/4.
//

#ifndef __PID_H__
#define __PID_H__

// 1. 位置式 PID 对象
typedef struct {
    float kp;             // 比例系数
    float ki;             // 积分系数，单位 输出/(误差·s)
    float kd;             // 微分系数，单位 输出/(误差/s)
    float out_min;        // 输出下限
    float out_max;        // 输出上限
    float integral_limit; // 积分限幅，搬自 HNU 框架 pid.h:71 的 IntegralLimit，与输出限幅分开
    float integral;       // 积分累计量
    float err_prev;       // 上一次误差
    float output;         // 上一次输出
} PID_t;

// 2. 接口
void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max);
void PID_SetGains(PID_t *pid, float kp, float ki, float kd);
void PID_SetIntegralLimit(PID_t *pid, float limit);
void PID_Reset(PID_t *pid);
float PID_Calc(PID_t *pid, float target, float actual, float dt);

#endif
