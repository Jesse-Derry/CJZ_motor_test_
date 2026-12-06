//
// Created by 15988 on 2026/12/4.
//

#ifndef __MOTOR_H__
#define __MOTOR_H__

#include <stdint.h>

// 1. C620 电调与 M3508 电机参数
#define ESC_CAN_ID                  1U                            // 电调 ID，1~8
#define ESC_CONTROL_ID              0x200U                        // 电流控制帧 ID
#define ESC_FEEDBACK_ID             (ESC_CONTROL_ID + ESC_CAN_ID) // 反馈帧 ID，0x201
#define MOTOR_GEAR_RATIO            (3591.0f / 187.0f)            // 减速比，3591/187
#define MOTOR_ENCODER_RES           8192.0f                       // 转子单圈编码器计数
#define MOTOR_CURRENT_LIMIT         16384                         // 电流指令限幅，C620 刻度（约 ±20 A）
#define MOTOR_OVERSPEED_RPM         8000                          // 转子超速阈值，rpm
#define MOTOR_FEEDBACK_TIMEOUT_MS   20U                           // 反馈超时判定，ms

// 2. 反馈一阶低通系数，取自 HNU 框架 dji_motor.c 的 SPEED_SMOOTH_COEF / CURRENT_SMOOTH_COEF
#define MOTOR_SPEED_FILTER_COEF     0.85f                         // 转子转速低通系数
#define MOTOR_CURRENT_FILTER_COEF   0.90f                         // 转矩电流低通系数

// 3. LinkScope 观测变量
extern volatile uint16_t rotor_encoder;         // 转子编码器，0~8191
extern volatile int16_t rotor_speed_rpm;        // 转子转速，rpm（原始值）
extern volatile int16_t torque_current;         // 转矩电流反馈，C620 刻度
extern volatile uint8_t motor_temperature_c;    // 电机温度，℃
extern volatile float rotor_speed_filtered;     // 滤波后的转子转速，rpm
extern volatile float rotor_current_filtered;   // 滤波后的转矩电流，C620 刻度
extern volatile uint32_t feedback_frame_count;  // 有效反馈累计帧数
extern volatile uint8_t feedback_online;        // 1 表示反馈在线
extern volatile int16_t motor_current_command;  // 已限幅的电流指令，C620 刻度
extern volatile uint32_t motor_tx_error_count;  // 发送失败累计数，当前无写入

// 4. CAN 链路诊断变量
extern volatile uint32_t can_rx_total;      // 收到的任意帧总数
extern volatile uint32_t can_rx_bad;        // 收到但不是 0x201 标准数据帧
extern volatile uint32_t can_rx_overflow;   // FIFO0 溢出次数
extern volatile uint32_t can_rx_age_ms;     // 距最近一帧的毫秒数，持续增长即无帧
extern volatile uint32_t can_last_id;       // 最近一帧的 ID
extern volatile uint8_t can_last_dlc;       // 最近一帧的 DLC
extern volatile uint32_t can_esr;           // CAN1 ESR 原始值
extern volatile uint8_t can_lec;            // 最后错误码，3 为 ACK 错
extern volatile uint16_t can_tec;           // 发送错误计数
extern volatile uint16_t can_rec;           // 接收错误计数
extern volatile uint8_t can_boff;           // 1 表示当前 bus-off
extern volatile uint32_t can_boff_count;    // bus-off 累计次数
extern volatile uint8_t can_link_state;     // 0 无帧，1 有帧但无 0x201，2 正常
extern volatile uint32_t can_isr_frames;    // 接收中断里收到的帧数

// 5. 对外接口
void Motor_Init(void);      // 配置滤波器、启动 CAN1、开启接收中断
void Motor_Poll(void);      // 读取 CAN 错误状态并判定反馈在线
uint8_t Motor_Online(void); // 反馈是否在线，1 在线

#endif
