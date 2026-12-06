//
// Created by 15988 on 2026/12/4.
//

#ifndef __APP_H__
#define __APP_H__

#include <stdint.h>

// 1. 控制与保护参数
#define APP_CONTROL_PERIOD_MS    1U      // 控制周期，ms
#define APP_KEY_DEBOUNCE_MS      20U     // 按键消抖时间，ms
#define APP_KEY_LONG_PRESS_MS    1500U   // 长按判定时间，ms
#define APP_FEEDBACK_GAP_MS      20U     // 断帧超过该值判定位置失效，ms
#define APP_READY_STABLE_MS      50U     // 反馈稳定该时间后才允许启动，ms
#define APP_FAULT_CLEAR_MS       200U    // 故障恢复保持时间，ms
#define APP_FAULT_CLEAR_RPM      100     // 故障恢复转速门限，rpm（转子）

// 2. 开环控制（题 2）
#define APP_OPEN_LOOP_CURRENT    800     // 开环电流指令，C620 刻度（约 1 A）
#define APP_OPEN_LOOP_MS         1000U   // 单次驱动最长时间，ms
#define APP_STANDSTILL_RPM       60      // 换向前停稳门限，rpm（转子）
#define APP_REVERSE_TIMEOUT_MS   2000U   // 等停稳超时，ms

// 3. 速度环（题 3）
#define APP_MAX_OUTPUT_RPM       120.0f  // 输出轴转速上限，rpm
#define APP_SPEED_KP_DEFAULT     55.0f   // 速度环 Kp 默认值
#define APP_SPEED_KI_DEFAULT     300.0f  // 速度环 Ki 默认值
#define APP_SPEED_KP_MAX         200.0f  // 速度环 Kp 上限
#define APP_SPEED_KI_MAX         2000.0f // 速度环 Ki 上限
#define APP_TEST_STEP_MS         3000U   // TEST 每段保持时间，ms

// 4. 位置环（题 5）
#define APP_POSITION_KP          1.8f    // 位置环 Kp，输出为速度目标，rpm/°
#define APP_POSITION_TOL_DEG     5.0f    // 位置到位判定误差，°
#define APP_POSITION_HOLD_MS     2000U   // 位置保持时间，ms

// 5. 运行模式与验收三角波
#define APP_RUN_MODE_BENCH       0U      // 验收模式
#define APP_RUN_MODE_EXAM        1U      // 考核模式（1235）
#define APP_BENCH_START          500     // 三角波起点，C620 刻度
#define APP_BENCH_PEAK           1000    // 三角波峰值，C620 刻度
#define APP_BENCH_LEG_MS         1000U   // 三角波单边时间，ms

// 6. 运动模式，对应 LinkScope 的 motion_mode
enum { MODE_STOP = 0, MODE_FORWARD, MODE_REVERSE, MODE_SPEED, MODE_TEST, MODE_POSITION, MODE_BENCH };

// 7. 故障编号，对应 LinkScope 的 motion_fault
enum { FAULT_NONE = 0, FAULT_FEEDBACK, FAULT_OVERSPEED, FAULT_CAN, FAULT_NOT_STILL, FAULT_POSITION };

// 8. LinkScope 变量
extern volatile float   target_speed_rpm;      // 速度目标，输出轴 rpm
extern volatile float   output_speed_rpm;      // 实际转速，输出轴 rpm
extern volatile float   target_angle_deg;      // 位置目标，°
extern volatile float   output_angle_deg;      // 实际连续角度，°
extern volatile uint8_t motion_mode;           // 当前运动模式，见第 6 节
extern volatile uint8_t motion_fault;          // 当前故障，见第 7 节
extern volatile uint8_t position_valid;        // 1 表示多圈角度有效
extern volatile float   speed_kp;              // 速度环 Kp，LinkScope 可写
extern volatile float   speed_ki;              // 速度环 Ki，LinkScope 可写
extern volatile float   speed_kp_active;       // 实际生效的 Kp
extern volatile float   speed_ki_active;       // 实际生效的 Ki
extern volatile uint8_t gain_rejected;         // 1 表示上一次写入越界被拒
extern volatile float   cmd_target_speed_rpm;  // 速度指令，输出轴 rpm；非 0 进速度环，0 停止
extern volatile uint8_t run_mode;              // 运行模式，LinkScope 可写
extern volatile uint8_t bench_enable;          // 1 表示三角波运行中，LinkScope 可写
extern volatile int16_t app_current;           // 本拍电流指令，C620 刻度
extern volatile int16_t motor_speed_rpm;       // 库实例滤波后的转子转速，rpm
extern volatile uint8_t dji_motor_online;      // 库判定的在线状态，1 在线

// 9. 接口
void App_Init(void);
void App_Loop(void);

#endif
