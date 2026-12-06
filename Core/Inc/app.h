//
// Created by 15988 on 2026/12/4.
//

#ifndef __APP_H__
#define __APP_H__

#include <stdint.h>

// 1. 控制与保护参数
#define APP_CONTROL_PERIOD_MS    1U      // 控制周期 1 ms
#define APP_KEY_DEBOUNCE_MS      20U     // 按键消抖
#define APP_KEY_LONG_PRESS_MS    1500U   // 长按进入自检
#define APP_FEEDBACK_GAP_MS      20U     // 断帧超过 20 ms 位置失效
#define APP_READY_STABLE_MS      50U     // 反馈稳定 50 ms 才允许启动
#define APP_FAULT_CLEAR_MS       200U    // 故障恢复保持时间
#define APP_FAULT_CLEAR_RPM      100     // 故障恢复转速门限

// 2. 开环（任务 2）
#define APP_OPEN_LOOP_CURRENT    800     // 约 1 A
#define APP_OPEN_LOOP_MS         1000U   // 单次驱动不超过 1 s
#define APP_STANDSTILL_RPM       60      // 换向前停稳门限
#define APP_REVERSE_TIMEOUT_MS   2000U   // 等停稳超时

// 3. 速度环（任务 3）
#define APP_MAX_OUTPUT_RPM       120.0f
#define APP_SPEED_KP_DEFAULT     55.0f
#define APP_SPEED_KI_DEFAULT     300.0f
#define APP_SPEED_KP_MAX         200.0f
#define APP_SPEED_KI_MAX         2000.0f
#define APP_TEST_STEP_MS         3000U

// 4. 位置环（任务 5）
#define APP_POSITION_KP          1.8f
#define APP_POSITION_TOL_DEG     5.0f
#define APP_POSITION_HOLD_MS     2000U

// 5. 运动模式，对应 LinkScope 的 motion_mode
enum { MODE_STOP = 0, MODE_FORWARD, MODE_REVERSE, MODE_SPEED, MODE_TEST, MODE_POSITION, MODE_BENCH };

// 6. 故障编号，对应 LinkScope 的 motion_fault
enum { FAULT_NONE = 0, FAULT_FEEDBACK, FAULT_OVERSPEED, FAULT_CAN, FAULT_NOT_STILL, FAULT_POSITION };

// 7. LinkScope 变量
extern volatile float   target_speed_rpm;    // 当前速度目标，输出轴 rpm
extern volatile float   output_speed_rpm;    // 实际输出轴 rpm
extern volatile float   target_angle_deg;    // 当前位置目标
extern volatile float   output_angle_deg;    // 实际连续角度
extern volatile uint8_t motion_mode;
extern volatile uint8_t motion_fault;
extern volatile uint8_t position_valid;
extern volatile float   speed_kp;            // 可在线写
extern volatile float   speed_ki;            // 可在线写
extern volatile float   speed_kp_active;
extern volatile float   speed_ki_active;
extern volatile uint8_t gain_rejected;
extern volatile float   cmd_target_speed_rpm; // 写非零进速度环，写 0 停止

// 8. 接口
void App_Init(void);
void App_Loop(void);

// 9. 运行模式：0 = 验收三角波，1 = 考核 1235
#define APP_RUN_MODE_BENCH   0U
#define APP_RUN_MODE_EXAM    1U
#define APP_BENCH_START      500
#define APP_BENCH_PEAK       1000
#define APP_BENCH_LEG_MS     1000U

extern volatile uint8_t run_mode;        // LinkScope 可写
extern volatile uint8_t bench_enable;    // 1 = 三角波运行中
extern volatile int16_t app_current;     // 本周期电流指令
extern volatile int16_t motor_speed_rpm;   // 库滤波后的转子转速
extern volatile uint8_t dji_motor_online;  // 库判定的在线状态


#endif