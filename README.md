# RoboMaster 电机测试项目

## 已适配的电机库

- DJI 电机库

## 该分支对应的开发板

- C 板


# RoboMaster 电机测试（C 板）

基于 RoboMaster C 型开发板（STM32F407IGH6）的单电机测试工程，控制 CAN1 上 ID 为 1 的
C620 电调 / M3508 电机。<br>
因为我之前做了一些高年级考试题里的东西，所以我全部丢进去了。<br>
同一份固件包含两种互斥模式：验收用三角波、考核用 1235 题状态机。


## 我做了什么

- **移植 dji_motor 驱动（这步基本是ai在干，我不太清楚）**：把 HNU 框架里依赖 RT-Thread 的 `dji_motor.c/h` 改成裸机 HAL 版，
  保留 `dji_motor_register` / `dji_motot_rx_callback` / `dji_motor_control` 与 `measure` 结构，
  去掉设备对象、软件定时器、动态内存和超电/功率限制分支。
- **CAN 收发**：CAN1 固定 1 Mbps，中断收 `0x201`，按 ID 1 的槽位发 `0x200`，电流限幅 ±16384。
- **两种模式**：`run_mode = 0` 验收三角波；`run_mode = 1` 考核 1235，切换时强制停机。
- **保护**：反馈超时 20 ms、转子超速 8000 rpm、换向未停稳 2 s 都会撤流并锁存故障，
  故障清除后不会自动重启。
- **观测**：所有关键量做成 `volatile` 全局标量，LinkScope 一屏可看。

## 现在能实现什么

**验收**

- 上电默认停止；
- 按一次 KEY：电流 500 → 1000 → 500 → 1000，单边 1 s，周期 2 s，只在正区间；
- 再按一次 KEY：电流归零、电机停；
- LinkScope 可看库实例的 `measure.speed_rpm`（镜像为 `motor_speed_rpm`）；
- 也可不按键，直接写 `bench_enable = 1` 启动。

**考核 1235**

| 题 | 能力 |
|---|---|
| 1 | 解析 0x201：编码器 0~8191、有符号转速、转矩电流、温度，四项可看 |
| 2 | 短按循环 正转 → 反转 → 停，固定 ±800、单次 ≤1 s、换向前确认停稳、RGB 指示 |
| 3 | 1 ms 速度 PI，TEST 序列 60 / 120 / −60 / 0 rpm 各 3 s，Kp/Ki 可在线改 |
| 5 | 多圈角度累计（初始零点 + 跨零），位置序列 90 / −180 / 720°，误差 ±5° 保持 2 s |

题 4（UART 指令）未实现（我不是特别会这个（在学了））：本工程用按键作为 TEST 与位置序列的入口。

## 操作

| 操作 | 结果 |
|---|---|
| 上电 | 红灯、电流 0、`motion_fault=0` |
| 短按 KEY（`run_mode=0`） | 绿灯、三角波，再按停 |
| 短按 KEY（`run_mode=1`） | 正转 → 反转 → 停 循环 |
| 长按 KEY 1.5 s（`run_mode=1`） | TEST 速度序列，跑完自动接位置序列 |
| 写 `cmd_target_speed_rpm = 80` | 进速度闭环，写 0 停 |

## LinkScope 主要变量

`run_mode`、`bench_enable`、`cmd_target_speed_rpm`、`speed_kp`、`speed_ki`（可写）；
`app_current`、`motor_speed_rpm`、`rotor_speed_rpm`、`rotor_encoder`、`torque_current`、
`motor_temperature_c`、`target_speed_rpm`、`output_speed_rpm`、`target_angle_deg`、
`output_angle_deg`、`motion_mode`、`motion_fault`、`dji_motor_online`、`can_isr_frames`。

## 已知限制

- TEST 跑完会自动接位置序列，单独演示题 3 时会多跑一段；
- 反馈掉帧且停稳后会自动重新定零，绝对角度基准会变；
- 速度环反馈用原始转速，曲线有毛刺；