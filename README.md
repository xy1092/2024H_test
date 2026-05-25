# mspm0-school-2026

2026 校赛主工程，当前主线固定为 `MSPM0G3507 + FreeRTOS + chassis refactor + MPU6050 + UART0`。

这个目录直接从 `mspm0-car-2026` 收敛而来，但已经变成独立工程：

- 默认运行主线已切到 `sensor / control / mode_debug` 三任务
- 当前主链走 `Drivers/Hal + Drivers/Devices + Control + Sources/tasks`
- 已脱主线的旧驱动与旧任务已移动到 `archive/legacy/`
- `Drivers/LineTracker` 暂时仍保留在主目录，因为新的 `line_sensor` 设备层还在直接复用它
- CCS Theia 只负责 `.syscfg` 图形编辑，日常工作流转到 VS Code

## 构建环境

| 组件 | 版本 / 路径 |
| ---- | ---- |
| arm-none-eabi-gcc | 14.2.0（`/usr/bin`） |
| CMake | ≥ 3.30（Ninja 生成器） |
| MSPM0 SDK | 自动探测 `~/ti/mspm0_sdk_2_10_00_04/...`，可用 `MSPM0_SDK_ROOT` 覆盖 |
| SysConfig CLI | 自动探测 CCS 安装，可用 `SYSCFG_CLI` 覆盖 |
| DSLite | 自动探测 CCS 安装，可用 `DS_LITE_BIN` 覆盖 |

## 构建 / 产物

```sh
# 1. 改动 SysConfig 后重新生成 ti_msp_dl_config.* + linker
./scripts/dev/syscfg.sh

# 2. 配置 + 编译
./scripts/dev/build.sh configure
./scripts/dev/build.sh build

# 3. 导出 hex / bin
./scripts/dev/build.sh target hex
./scripts/dev/build.sh target bin
```

产物：

- `build/mspm0_school_2026.elf`
- `build/mspm0_school_2026.hex`
- `build/mspm0_school_2026.bin`
- `build/compile_commands.json`
- `build/memory.map`

## 任务架构

| 任务 | 优先级 | 栈 words | 周期 | 说明 |
| ---- | ---- | ---- | ---- | ---- |
| `sensor_task` | 6 | 512 | 10 ms | 刷新编码器 / IMU / 循迹设备，组装 `chassis_feedback_t` |
| `control_task` | 5 | 512 | 10 ms | 执行 `Twist(v,w)` 或 `WHEEL_TEST` 控制，输出电机命令 |
| `mode_debug_task` | 2 | 512 | 20 ms | 处理串口命令，维护模式并输出调试 CSV |

共享状态统一集中在 `Sources/app_state.[ch]`。

## 当前控制主线

- 设备层：`motor_drv` / `encoder_drv` / `imu_drv` / `line_sensor`
- 控制层：`pid` / `wheel` / `chassis` / `yaw_controller` / `line_controller`
- 编码器 GPIO 中断：`GROUP1_IRQHandler -> Encoder_OnEdgeIRQ()`
- 编码器计时中断：`TIMA1_IRQHandler -> Encoder_OnSampleTick()`
- 当前调试模式以 `WHEEL_TEST` 和 `Twist(v,w)` 为主

## SysConfig 范围

当前 `.syscfg` 按本车接线保留：

- `PWM_MOTOR`
- `TIMER_CALC`
- `GPIO_ENCODER_A`
- `GPIO_ENCODER_B`
- `I2C_MPU6050`
- `UART0`
- 循迹相关 GPIO
- LED / Key GPIO
- 预留 GPIO（MPU_INT / US_TRIG / US_ECHO）

## 本车引脚

| 功能 | 引脚 |
| ---- | ---- |
| 左电机 PWM / AIN1 / AIN2 | PA8 / PB2 / PB3 |
| 右电机 PWM / BIN1 / BIN2 | PA9 / PB8 / PB9 |
| TB6612 STBY | PB6 |
| 左编码器 A/B | PA0 / PA1 |
| 右编码器 A/B | PB20 / PB24 |
| 循迹 OUT1..OUT7 | PA27, PA26, PA25, PA24, PA7, PB18, PB19 |
| I2C MPU6050 | SDA PA16, SCL PA17 |
| MPU6050 INT | PA15 |
| 按键 MODE / START_STOP | PA21 / PA22 |
| LED / 蜂鸣器 | PA18 / PB7 |
| UART0 调试 TX/RX | PA10 / PA11 |
| 超声波 TRIG/ECHO | PA12 / PA13 |

PA8/PA9 已用于电机 PWM，PB14/PB15/PB16/PB17 保留给 SPI Flash，不再启用原来的 UART1/UART2。

## VS Code

已补齐：

- `.vscode/tasks.json`
- `.vscode/extensions.json`
- `.vscode/launch.json`
- `.clangd`
- `.vscode/jlink-flash.jlink`

当前 VS Code 工作流默认按 **Linux 远端执行** 维护：

- 推荐方式：在 macOS 上用 VS Code + Remote SSH 打开这台 Linux 机器上的仓库
- `tasks.json` 里的任务默认都在 Linux 远端执行
- 不再把 macOS 本地作为编译 / 烧录 / 调试 / 串口的主支持环境
- 所有任务统一收口到 `scripts/dev/*.sh`

第一次接手环境时，先运行：

```sh
Run Task -> doctor
```

它会检查：

- `cmake` / `ninja` / `arm-none-eabi-gcc` / `arm-none-eabi-gdb`
- SysConfig CLI 与 MSPM0 SDK 路径
- `pyocd` / `JLinkExe` / `picocom` 等可选工具
- 常见串口设备是否在远端 Linux 上可见

串口相关任务支持 `auto` 选项，会优先尝试：

- `/dev/ttyACM0`
- `/dev/ttyACM1`
- `/dev/ttyUSB0`
- `/dev/ttyUSB1`

也可以通过环境变量覆盖：

```sh
export MSPM0_SERIAL_PORT=/dev/ttyACM1
```

推荐日常顺序：

1. 在 CCS Theia 修改 `SysConfig/mspm0-school-2026.syscfg`
2. 在 VS Code 运行 `doctor`
3. 运行 `syscfg`
4. 运行 `configure` / `build`
5. 运行 `hex` 或 `flash-elf`
6. 运行 `serial`

## J-Link

已补充一套 VS Code J-Link 工作流：

- 调试：`Run and Debug -> J-Link Debug`
- 附加：`Run and Debug -> J-Link Attach`
- 烧录：`Task -> flash-jlink`

默认参数：

- device: `MSPM0G3507`
- interface: `SWD`
- speed: `4000 kHz`
- executable: `build/mspm0_school_2026.elf`

## Remote SSH 调试

`CMSIS-DAP Debug (pyOCD)` 现在会先执行 `debug-prepare`：

1. `build`
2. 启动或复用 Linux 远端上的 `pyOCD gdbserver`

`pyOCD gdbserver` 的状态文件和日志放在：

- `build/.dev/pyocd-gdbserver.pid`
- `build/.dev/pyocd-gdbserver.log`

如果需要手动关闭，运行：

```sh
Run Task -> debug-server-kill
```
