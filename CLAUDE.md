# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目定位

2026 校赛主工程，目标芯片 **MSPM0G3507**（Cortex-M0+ @ 80 MHz, 128 KB Flash, 32 KB SRAM）。当前运行 FreeRTOS 11.1.0 + CMake + Ninja 构建。

## 构建命令

```sh
# SysConfig 重新生成（改动 .syscfg 后必须执行）
./scripts/dev/syscfg.sh

# 配置 + 编译
./scripts/dev/build.sh configure
./scripts/dev/build.sh build

# 导出 hex / bin
./scripts/dev/build.sh target hex
./scripts/dev/build.sh target bin

# DSLite 烧录（CCS 自带工具，需 XDS110 调试器）
/opt/ccstudio/ccs/ccs_base/DebugServer/bin/DSLite load \
    -c targetConfigs/MSPM0G3507.ccxml -f build/mspm0_school_2026.elf

# pyOCD 烧录（CMSIS-DAP 调试器）
pyocd flash -t mspm0g3507 build/mspm0_school_2026.elf

# J-Link 烧录（保留备用）
/usr/bin/JLinkExe -CommanderScript .vscode/jlink-flash.jlink

# 串口（CMSIS-DAP VCOM 为 /dev/ttyACM0）
picocom -b 115200 /dev/ttyACM0
```

VS Code 中上述命令已配置为 `.vscode/tasks.json` 中的 task（`doctor`, `syscfg`, `configure`, `build`, `hex`, `bin`, `flash`, `flash-elf`, `flash-jlink`, `serial`, `debug-server`, `imu-monitor`），`Ctrl+Shift+P → Run Task` 即可。

当前仓库的 VS Code task 统一走 `scripts/dev/*.sh`，默认按 Linux 远端执行维护。推荐方式是在 macOS 上通过 VS Code Remote SSH 打开 Linux 机器上的仓库，让编译、烧录、调试、串口都在 Linux 端完成。

调试：`CMSIS-DAP Debug (pyOCD)` 会先执行 `debug-prepare`，它会自动 `build` 并启动或复用 Linux 远端上的 pyOCD GDB server。状态文件和日志位于 `build/.dev/pyocd-gdbserver.{pid,log}`。

产物：`build/mspm0_school_2026.{elf,hex,bin}`, `build/memory.map`, `build/compile_commands.json`

## 工具链路径

| 组件 | 路径 |
|------|------|
| arm-none-eabi-gcc | `/usr/bin/arm-none-eabi-gcc`（14.2.0） |
| MSPM0 SDK | 自动探测 `~/ti/mspm0_sdk_2_10_00_04/...`，可用 `MSPM0_SDK_ROOT` 覆盖 |
| SysConfig CLI | 自动探测 CCS 安装，可用 `SYSCFG_CLI` 覆盖 |
| DSLite | 自动探测 CCS 安装，可用 `DS_LITE_BIN` 覆盖 |
| pyOCD | `pyocd`（CMSIS-DAP） |
| OpenOCD | `/usr/bin/openocd`（CMSIS-DAP debug server） |
| J-Link | `/usr/bin/JLinkExe` + `/usr/bin/JLinkGDBServer`（保留） |

## 架构：分层 + 任务

### 分层结构（从下到上）

1. **Drivers/Hal/** — 硬件薄封装（`motor_hal`, `encoder_hal`），直接操作寄存器/PWM
2. **Drivers/Devices/** — 设备对象层（`motor_drv`, `encoder_drv`, `imu_drv`, `line_sensor`），封装 ISR 和状态
3. **Control/** — 控制算法（`pid`, `wheel` 单轮速度环, `chassis` 差速解算, `yaw_controller` 航向保持, `line_controller` 线位置 PID）
4. **Sources/** — 应用层（`app_state` 全局状态, `chassis_system` 控制装配, `bt_uart` 蓝牙串口, `uart_rx`, `uart_printf`）
5. **Sources/tasks/** — 5 个 FreeRTOS 任务，每个周期读取 app_state 写反馈/读命令；OLED 显示任务源码保留但当前不编译、不启动

### 当前任务表

| 任务 | 优先级 | 栈 words | 周期 | 职责 |
|------|--------|----------|------|------|
| `sensor_task` | 6 | 512 | 10 ms | 刷新编码器/IMU/循迹，组装 `chassis_feedback_t`，写入 app_state |
| `control_task` | 5 | 512 | 10 ms | 根据 mode 执行 `Twist(v,w)` 或 `WHEEL_TEST` 控制，输出电机 duty，写入 debug 状态 |
| `main_task` | 3 | 512 | 10 ms | 赛题状态机（Q1–Q4），执行相位动作（ALIGN/GAP/ARC/STOP），**只写命令不碰电机** |
| `test_task` | 2 | 512 | 50 ms | Key 切换题目/启动停止，UART0 串口命令解析，在线改 PID，状态打印 |

`sensor_task` 和 `control_task` 之间通过 `app_state` 的中介结构（`chassis_feedback_t`, `chassis_command_t`, `chassis_debug_t`）解耦，而非直接共享指针。

### 控制链数据流

```
sensor_task → app_state.feedback  → control_task → app_state.debug
main_task   → app_state.command   → control_task (消费 command)
main_task   → app_state.challenge → test_task (串口/按键读取)
```

### 中断绑定

- `GROUP1_IRQHandler → Encoder_OnEdgeIRQ()` — 编码器 GPIO 边沿计数
- `TIMA1_IRQHandler → Encoder_OnSampleTick()` — 编码器周期采样计时
- `UART0_IRQHandler → uart_rx_irq_handler()` — 有线串口接收（115200）
- SysTick 由 FreeRTOS 独占，**应用代码不得定义 SysTick_Handler**

## 引脚分配

### 电机与编码器

| 物理侧 | 软件标识 | PWM | IN1 | IN2 | 编码器 A | 编码器 B |
|--------|----------|-----|-----|-----|----------|----------|
| 左轮 | s_left_* | PA8 | PB2 | PB3 | PA0 | PA1 |
| 右轮 | s_right_* | PA9 | PB8 | PB9 | PB20 | PB24 |

TB6612 `STBY` 接 PB6，`MotorHal_Init()` 会拉高使能。

注意：软件侧 `s_left_*` 映射到物理**左**轮，`s_right_*` 映射到物理**右**轮（`Sources/chassis_system.c` 中 HAL ID 直接对应）。

电机 HAL 已对称化：前进=IN1高/IN2低，后退=IN1低/IN2高，停车=IN1低/IN2低。

### 串口

| 串口 | TX | RX | 波特率 | 用途 |
|------|----|----|--------|------|
| UART0 | PA10 | PA11 | 115200 | 有线调试 |
| UART1/UART2 | — | — | — | 未启用；PA8/PA9 用于电机 PWM，PB15/PB16 保留 |

### 其他

| 功能 | 引脚 | 说明 |
|------|------|------|
| I2C MPU6050 | PA16 (SDA), PA17 (SCL) | I2C1；OLED 当前关闭 |
| MPU6050 INT | PA15 | 预留输入 |
| 循迹 OUT1..OUT7 | PA27, PA26, PA25, PA24, PA7, PB18, PB19 | 7 路 |
| Key MODE / START_STOP | PA21, PA22 | PA21 切换 Q1-Q4，PA22 启动/停止 |
| LED, BEEP | PA14, PB7 | 声光指示 |
| 超声波 TRIG/ECHO | PA12, PA13 | 预留 |

## 串口

当前只启用 UART0（PA10/PA11, 115200）。旧 `bt_uart` API 保留为空实现，避免占用 PA8/PA9；旧 WIT UART 驱动也保留为空兼容层，实际 IMU 使用 I2C MPU6050 DMP。

## 综合上位机 Dashboard

```sh
python3 tools/vehicle_dashboard.py /dev/ttyACM1 115200
# 如需连接后自动进入 IMU 独占详细流：追加 --auto-imu

# VS Code: Run Task → vehicle-dashboard（弹出串口/波特率选择器）
```

Dashboard 解析 `mode=...` 状态行和 `imu:` 详细行。常规状态行已包含 IMU 摘要，默认连接时只监听串口，不主动切换 IMU 独占模式。当前界面包含：

- 串口连接、原始命令发送、`stop` / `showpid` / `uartstat` / `imu,50` / `lineraw`
- 左右轮目标速度、实测速度、duty、计数、速度历史曲线
- IMU ready/stable、yaw、gyro Z、指南针、yaw/gz 历史曲线
- 7 路循迹位图、`bits/det/pos`
- 原始串口日志和最新状态明细

## IMU 调试工具链

### Python GUI 实时监视器

```sh
python3 tools/imu_monitor.py /dev/ttyACM0 115200

# VS Code: Run Task → imu-monitor（弹出串口/波特率选择器）
```

启动后自动向小车发送 `imu` 命令切换到 IMU 独占模式，关闭窗口时切回正常模式。

界面布局：Yaw 时间曲线 + 指南针 + Gyro Z 曲线 + Gyro X/Y 曲线 + Accel XYZ 曲线 + 实时数值面板（yaw、gz、sign、sens 等）。

### 串口调试命令

| 命令 | 说明 |
|------|------|
| `imu` | 切换 IMU 独占显示模式（开启后串口只输出 `imu:` 行） |
| `imuz,-1` | 反转陀螺 Z 轴方向 |
| `imuz,1` | 恢复默认方向 |
| `imus,8.2` | 设置陀螺灵敏度 |
| `imus,0` | 恢复自动检测灵敏度 |

### 校准流程

1. 烧录后小车静止，等待 IMU 初始化（`imu=(1,1)`）
2. `imu` 进入独占模式，观察 `yaw` 和 `yaw_dmp`
3. 如果方向反了（顺时针转 yaw 减小）→ `imuz,-1`
4. 转 90° 看 yaw 变化量，如果不准 → `imus,<值>` 微调
5. 校准值固化到 `Sources/tasks/sensor_task.c` 的 `k_main_imu_cfg`

## 循迹传感器配置

`Drivers/LineTracker/linetracker.h`:

| 宏 | 默认值 | 说明 |
|----|--------|------|
| `LINE_SENSOR_REVERSE_ORDER` | 已定义 | 反转传感器排列顺序（硬件排线反接时使用） |
| `LINE_SENSOR_BLACK_HIGH_DEFAULT` | 1 | 黑线=高电平(1)，背景=低电平(0) |

传感器权重通过 `SENSOR_WEIGHT_0` ~ `SENSOR_WEIGHT_6` 宏定义，`LINE_SENSOR_REVERSE_ORDER` 时权重镜像（-30..+30 变为 +30..-30）。引脚映射在 `linetracker.c` 的 `line_copy_default_mapping()` 中同样受此宏控制。

## 赛题状态机关键结构

`main_task.c` 采用「动作原语 + 相位表」架构，不是每题独立写控制代码。

**4 种动作原语：**
- `ALIGN_START` — 起跑前静止确认
- `GAP_TRAVERSE` — 无线段穿越（IMU 航向 + 编码器差 + 速度差修正）
- `ARC_TRACK` — 半圆弧循迹（纯循迹闭环，前/中/后段分区参数）
- `STOP_AND_SIGNAL` — 停车 + 事件发射

**Q1-Q4 题目路径**通过相位枚举串联这些动作原语。每个弧线有独立参数 profile（`k_arc_profile_bc`, `k_arc_profile_cb`, `k_arc_profile_da`），`BC` 与 `CB` 已分开配置。

## 当前模式系统

`app_mode_t` 控制 control_task 的行为：

| 模式 | 含义 | 控制方式 |
|------|------|----------|
| `APP_MODE_STOP` | 停车 | 电机 stop |
| `APP_MODE_TWIST_OPEN` | 开环速度 | 直接给底盘 v, w |
| `APP_MODE_WHEEL_TEST` | 开环占空比 | 直接给左右电机 duty |
| `APP_MODE_WHEEL_SPEED_TEST` | 闭环速度 | 左右轮独立速度闭环 |
| `APP_MODE_MAIN` | 赛题 | 状态机接管所有控制 |

通过 `test_task` 的 Key1/Key2 和串口命令切换。

### 串口调试命令

| 命令 | 示例 | 说明 |
|------|------|------|
| `l%,r%` | `20,20` | 开环占空比 0–100%（WHEEL_TEST） |
| `spd,l,r` | `spd,0.3,0.3` | 左右轮闭环速度 m/s |
| `twist,v,w` | `twist,0.3,0` | 差速底盘 v(m/s), w(rad/s) |
| `straight[,dist[,v]]` | `straight,1.0,0.35` | 无循迹直线测试，编码器距离 + IMU 航向保持 |
| `line[,v[,dist]]` | `line,0.18,1.2` | 7 路循迹测试，`dist=0` 时持续运行直到 `stop` |
| `stop` | — | 停车 |
| `q1` … `q4` | — | 选择题号 |
| `run` / `main` | — | 启动赛题 |
| `help` | — | 打印帮助 |
| `showpid` | — | 打印 PID 参数 |
| `pidl,kp,ki,kd,ff` | `pidl,0.2,1.7,0,0.8` | 修改左轮 PID |
| `pidr,kp,ki,kd,ff` | `pidr,0.2,1.7,0,0.8` | 修改右轮 PID |
| `imu` | — | 切换 IMU 独占显示模式 |
| `imuz,<sign>` | `imuz,-1` | 设置陀螺 Z 轴方向（+1 或 -1） |
| `imus,<sens>` | `imus,8.2` | 覆写陀螺灵敏度（0=自动检测） |

串口输出格式：`duty=(左,右) meas=(左,右) count=(左,右)`。

常规 `mode=...` 状态输出包含 IMU 摘要：`imu=(ready,stable) yaw=... gz=... up=...`。
IMU 独占模式（`imu` 命令）输出详细 IMU 数据：`yaw`, `yaw_dmp`, `gz_raw`, `gz_bias`, `sens` 等。

## 关键参数位置

- **轮子 PID**: `Sources/chassis_system.c` — 左右轮各自 kp/ki/kd/ff
- **航向 PID**: `Sources/chassis_system.c` — yaw_pid_cfg（kp=0.02, kd=0.0005, out=[-6,6]）
- **线位置 PID**: `Sources/chassis_system.c` — line_pid_cfg（kp=0.067, kd=0.0004, out=[-2.6,2.6]）
- **底盘几何**: `Sources/tasks/main_task.c` — 轮半径 0.0325m, 轮距 0.14m, 编码器 1456 ppr（均为**默认值，未实测标定**）
- **弧线 profile**: `Sources/tasks/main_task.c` — k_arc_profile_bc/cb/da
- **IMU 配置**: `Sources/tasks/sensor_task.c` — `k_main_imu_cfg`（warmup 1200ms, stable_hold 300ms, gyro_z_sign=1, gyro_sens_override=8.2）
- **IMU 方向矩阵**: `Drivers/MPU6050/mpu6050.c` — `gyro_orientation`（z 轴已反转为 -1，匹配实际芯片安装方向）
- **IMU 校准**: DMP 输出的校准陀螺灵敏度约 8.2 LSB/dps（非理论 16.4），`gyro_sens_override` 已固化；运行时可用 `imus` 微调
- **电机方向**: `Sources/chassis_system.c` — `motor_cfg_t.direction_sign` 和 `encoder_cfg_t.direction_sign`（正转前进为正显示）
- **电机/编码器 HAL ID 映射**: `Sources/chassis_system.c` — 左/右软件对象对应物理 HAL ID

## 已知约束与风险

1. **FreeRTOS + M0+ 中断优先级**：Cortex-M0+ 只有 2 位优先级（0-3，数字越大优先级越低）。FreeRTOS CM0 端口要求 PendSV/SysTick 在最低优先级（3）。任何调用 `...FromISR()` 的外设 ISR 优先级不得高于此值。
2. **SRAM 紧张**：32 KB SRAM 运行 5 个当前任务 + MPU6050 DMP，总 heap 16 KB，需注意栈溢出检查（`configCHECK_FOR_STACK_OVERFLOW = 2`）。OLED 当前不编译、不占运行时 buffer。
3. **底盘几何未标定**：轮半径、轮距均为理论值。轮距不准会使 `Twist(v,w)` 实际转向量与期望不一致。无线段里程判断也会偏。
4. **IMU 已校准**：gyro_orientation z 轴和灵敏度已针对实际安装方向修正（`gyro_sens_override=8.2`）。yaw 方向正确、比例准确。IMU 需水平固定安装，倾斜角过大会降低 gyro_z 有效灵敏度。
5. **小车上 SysConfig 外设仅通过 CCS Theia 图形编辑**，不要手动改生成文件（`ti_msp_dl_config.*`、`device_linker.lds`、`device.opt`）。
6. **单串口**：当前仅 UART0（PA10/PA11）用于调试命令和 web 面板。不要重新占用 PA8/PA9 或 PB15/PB16。

## 文件组织约定

- **活跃主线代码**在 `Sources/`, `Control/`, `Drivers/Hal/`, `Drivers/Devices/`
- **已脱主线旧模块**在 `archive/legacy/`（旧驱动、旧任务、motion-v2 等），**不参与构建**
- `Drivers/LineTracker/` 仍保留在主目录，因为 `line_sensor` 设备层还在间接复用
- `Drivers/MPU6050/` 为当前 I2C IMU 驱动；`Drivers/OLED_Hardware_I2C/` 源码保留备用但当前不参与构建
- `tools/` — PC 端辅助工具（`imu_monitor.py` 等），不参与固件构建
- `docs/CONTROL_CODE_SUMMARY.md` 是控制代码的详细架构文档，修改控制链时应先参考
- SDK 源码通过 `mspm0g350x_base.cmake` 的 glob 引入，不需手工列出
- `docs/` 是 Obsidian vault，存放所有项目文档、笔记和历史记录

## 修改 SysConfig 后的工作流

1. 在 CCS Theia 中修改 `SysConfig/mspm0-school-2026.syscfg`
2. Save → CCS Theia 自动重新生成代码
3. 回到 VS Code 运行 `syscfg` task（或终端执行 `./scripts/dev/syscfg.sh`）
4. 运行 `configure` → `build`
