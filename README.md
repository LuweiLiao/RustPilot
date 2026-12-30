# RustPilot

100% 纯 Rust、零 C 代码、无传统 RTOS 内核的跨平台全机型飞控工程。

- **架构规范**：[docs/rfc/RFC-0001-architecture.md](docs/rfc/RFC-0001-architecture.md)
- **底层调度**：ARM Cortex-M NVIC 硬件分级抢占（`TIM2` P0 时钟 + `DMA1_STREAM0` P1 DShot DMA + `TIM7` P2 1 kHz 硬实时环）+ Embassy 编译期无栈异步执行器（零动态堆分配 `heap = 0 B`）
- **外部生态兼容**：原生兼容 ArduPilot MAVLink v2（Mission Planner / QGC）、`AUTOPILOT_VERSION`、`POWER_STATUS`、`MAG_CAL_PROGRESS`/`REPORT`、`MISSION_*` v2 INT、`SET_MODE`、`DO_MOTOR_TEST`、`PREFLIGHT_CALIBRATION`、可写 MAVFTP、86 项 ArduPilot 标准参数与 `apm.pdef.xml`、13 类 DataFlash `.bin` 黑匣子、纯 `no_std` FAT32、DroneCAN、CRSF/ELRS、SBUS、u-blox UBX、MSP DisplayPort OSD、硬件 DMA DShot150/300/600
- **纯 Rust 脚本沙箱**：零堆分配 `#![no_std]` WebAssembly 1.0 MVP 燃料计费解释器（`RustPilotWasmVm<2048>`），支持 MAVFTP 上传 `/APM/SCRIPTS/MAIN.WASM` 免重启热加载与异常自动回退
- **目标硬件**：`STM32H743/H753`（首块参考实板 **CUAV X7+ Rev V @ 480 MHz** 全链路实测通过）、`NXP i.MX RT1062` / 双核 `i.MX RT1176`、`GD32H757`、`Linux/PC SITL`
- **全机型支持**：多旋翼（QuadX / HexaX / OctoX）、倾转三旋翼、固定翼（L1 + TECS）、VTOL（QuadPlane / Tiltrotor 过渡）、直升机（120° CCPM）、无人车 / 无人船（差速 / 阿克曼）、6-DOF 水下机器人、天线跟踪器

## CUAV X7+ 真机首飞闭环基准（v0.4 实板已验证）

| 指标 | 实测值 |
| :--- | :--- |
| 1 kHz 硬实时主环抖动 | **`1 μs`**（P2 `TIM7` `InterruptExecutor`，400 Hz PWM 模式峰值 `714 μs`，`DShot300` DMA 模式峰值 `780 μs`） |
| 传感器融合与在线标定 | 3× IMU（`ICM-42688-P` + 2× `ICM-20689` `3/3` TMR 投票）+ 64 点 FFT 动态谐波陷波 + 15 态 Joseph ESKF + 双 `MS5611` + 板载 `SPI2 RM3100 (0x22)`；支持静止陀螺零偏、6 面/水平加计与 3D 磁罗盘 Kasa/LM 标定并经 FRAM 掉电持久化（水平倾角收敛至 `≤ 0.01°`） |
| 电源监测、安全与蜂鸣器 | `ADC1` 5 路电源监测（`PA0/PA1` 电池电压电流、`PC5` 5V 轨、`PC1` 3.3V 轨、`PB1` 舵机轨 → `POWER_STATUS` + `SYS_STATUS`）+ 硬件安全开关（`PE10`/`PE12`）+ `TIM15_CH1` (`PE5`) ArduPilot 旋律蜂鸣器 |
| 电机测试与硬件 DShot DMA | `DO_MOTOR_TEST (209)` 受 `!armed && !safety_engaged` 严格门禁保护并自动超时停转；`MOT_PWM_TYPE=4/5/6` 启用 `TIM5 + DMA1_CH0` 4 路同步 DShot150/300/600（实测 `DShot300` 1 kHz `jit = 1 μs`） |
| 86 项标准参数 + FRAM | `86/86` ArduPilot 参数全量读写，`INS_GYROFFS_*` / `INS_ACCOFFS_*` / `MOT_PWM_TYPE` 经 32 KB SPI2 FRAM A/B CRC32 跨硬件重启持久化通过 |
| 可写 MAVFTP 与 Wasm 热重载 | 支持 `CreateFile`/`WriteFile`/`RemoveFile`/`CalcFileCRC32`；MAVFTP 上传 `/APM/SCRIPTS/MAIN.WASM` 后 `RustPilotWasmVm<2048>` **免重启实时切换**新脚本，删除或校验失败自动回退安全默认脚本 |
| 机载总线与黑匣子回放 | `UART8` CRSF/SBUS、`USART1` UBX GPS、`FDCAN1` 1 Mbps DroneCAN、`USART6` MSP DisplayPort OSD；纯 `no_std` FAT32 + 13 类 DataFlash `.bin`（MAVFTP `336 KB/s`） |
| 固件体量（保留原厂 128 KB BL） | **Flash `381.1 KiB / 1,920 KiB`（19.8%）**，**静态 RAM `94.5 KiB / 512 KiB`（18.5%）**，`heap = 0 B` |
| 自动化测试与静态检查 | **156 passed / 0 failed**，`cargo clippy --workspace --all-targets -- -D warnings` 0 警告 |

## 快速构建与验证

### 1. 主机测试、板级校验与 SITL 仿真

```bash
# 安装 ARM Cortex-M7 硬浮点编译目标
rustup target add thumbv7em-none-eabihf

# 运行全工作空间单元测试（156 项）与 Clippy 静态检查
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings

# 校验全平台 board.toml 并导出 86 项 ArduPilot 参数元数据 apm.pdef.xml
cargo run --bin board-gen -- boards
cargo run --bin param-meta-gen -- --out target/apm.pdef.xml

# 运行确定性锁步 SITL（输出 ArduPilot DataFlash .bin）
cargo run --bin rustpilot-sitl -- --steps 4000 --log target/sitl.bin

# 启动实时 MAVLink v2 UDP SITL（Mission Planner / QGC 连接 UDP 14550）
cargo run --bin rustpilot-sitl -- --udp 0.0.0.0:14550 --realtime

# 使用真实 ArduPilot DataFlash .bin 日志评估 ESKF 精度
cargo run --release --bin replay-bench -- path/to/flight.bin
```

### 2. 编译与刷写 CUAV X7+（STM32H743）

```bash
cd boards/cuav-x7plus
cargo build --release

# 通过 CMSIS-DAP SWD 刷写（App 链接于 0x08020000，保留原厂 128 KB Bootloader）
openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg \
  -c "adapter speed 2000" \
  -c "program target/thumbv7em-none-eabihf/release/rustpilot-cuav-x7plus verify reset exit"
```

如需从 Windows 同步到任意 Linux 构建机/测试台执行，可使用通用脚本 `scripts/remote-run.ps1 -RemoteHost <ssh-host> -Mode verify|build-x7|flash-x7`。

## 开源许可

本项目采用双许可：[MIT](LICENSE-MIT) OR Apache-2.0。
