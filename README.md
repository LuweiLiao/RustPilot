# RustPilot

100% 纯 Rust、零 C 代码、无传统 RTOS 内核的跨平台全机型飞控工程。

- **架构规范**：[docs/rfc/RFC-0001-architecture.md](docs/rfc/RFC-0001-architecture.md)
- **双速率硬抢占调度**：ARM Cortex-M NVIC 硬件多级抢占（`P0` `TIM2`+DMA、`P1` `TIM7` **4 kHz 姿态/角速率内环**、`P2` `TIM6_DAC` **500 Hz 稀疏对称 Joseph ESKF + 导航环**）+ Embassy 编译期无栈异步执行器（零动态堆分配 `heap = 0 B`）
- **外部生态兼容**：原生兼容 ArduPilot MAVLink v2（Mission Planner / QGC）、`AUTOPILOT_VERSION`、`POWER_STATUS`、`MAG_CAL_PROGRESS`/`REPORT`、`MISSION_*` v2 INT、`SET_MODE`、`DO_MOTOR_TEST`、`PREFLIGHT_CALIBRATION`、可写 MAVFTP、86 项 ArduPilot 标准参数与 `apm.pdef.xml`、13 类 DataFlash `.bin` 黑匣子、纯 `no_std` FAT32、DroneCAN、CRSF/ELRS、SBUS、u-blox UBX、MSP DisplayPort OSD、硬件 DMA DShot150/300/600
- **纯 Rust 脚本沙箱**：零堆分配 `#![no_std]` WebAssembly 1.0 MVP 燃料计费解释器（`RustPilotWasmVm<2048>`），支持 MAVFTP 上传 `/APM/SCRIPTS/MAIN.WASM` 免重启热加载与异常自动回退
- **目标硬件**：`STM32H743/H753`（首块参考实板 **CUAV X7+ Rev V @ 480 MHz** 全链路实测通过）、`NXP i.MX RT1062` / 双核 `i.MX RT1176`、`GD32H757`、`Linux/PC SITL`
- **全机型支持**：多旋翼（QuadX / HexaX / OctoX）、倾转三旋翼、固定翼（L1 + TECS）、VTOL（QuadPlane / Tiltrotor 过渡）、直升机（120° CCPM）、无人车 / 无人船（差速 / 阿克曼）、6-DOF 水下机器人、天线跟踪器

## CUAV X7+ 双速率超 1 kHz 实机基准（v0.5 实板已验证）

| 指标 | 实测值 |
| :--- | :--- |
| **`P1` 4 kHz 硬实时控制环 (`TIM7`)** | 精确 **4,000 Hz**（`250 μs` 周期），**抖动 `1–2 μs`**；`DTCM (0x2000_0000)` 热路径纯 CPU 耗时 **`21 μs`（仅 8.4% CPU）**；含三总线并行 SPI DMA + `DShot600` 总壁钟 `109 μs / 250 μs` |
| **`P2` 500 Hz 稀疏 ESKF 环 (`TIM6_DAC`)** | 精确 **500 Hz**（`2,000 μs` 周期），稀疏对称 15 态 Joseph ESKF + 50 Hz 气压/罗盘 + 64 点 FFT 驻留 `DTCM`，被 `P1` 实时抢占 4 次后最坏单拍峰值 **`1,021–1,115 μs / 2,000 μs`**，零丢拍 |
| **三总线并行硬件 SPI DMA** | `SPI4` (`ICM-42688-P` 4 kHz @ 15 MHz, `DMA1_CH1/2`) + `SPI1` (`ICM-20689#1` 8 kHz 陀螺, `DMA1_CH3/4`) + `SPI6` (`ICM-20689#2` 8 kHz 陀螺, `BDMA_CH0/1` 专用 `SRAM4 0x3800_0000`) 三路并行 `join3`（`3/3` TMR 健康） |
| **硬件 `DShot600` DMA 与电机测试** | `MOT_PWM_TYPE=6` 启用 `TIM5 + DMA1_CH0` 4 路同步 **DShot600（`30 μs` 突发）**，4 kHz 下稳定运行且 `DO_MOTOR_TEST (209)` 受 `!armed && !safety_engaged` 严格门禁保护 |
| **在线标定、磁罗盘与 86 项 FRAM 参数** | 板载 `SPI2 RM3100 (0x22)` 50 Hz 实时融合；静止陀螺零偏 + 6 面/水平加计 + 3D 磁罗盘 Kasa/LM 标定经 32 KB FRAM A/B CRC32 掉电持久化（水平角收敛 `≤ 0.01°`） |
| **电源监测、安全开关与蜂鸣器** | `ADC1` 5 路电源监测（`PA0/PA1/PC5/PC1/PB1` → `POWER_STATUS` + `SYS_STATUS`）+ `PE10`/`PE12` 物理安全开关 + `TIM15_CH1` (`PE5`) ArduPilot 旋律蜂鸣器 |
| **并发 MAVFTP 与 Wasm 热重载** | 4 kHz `DShot600` + 500 Hz ESKF 满载下 MAVFTP 下载 `.bin` 达 **`343.5 KB/s`** 且 `p1_jit = 1 μs`；上传 `/APM/SCRIPTS/MAIN.WASM` 免重启热加载，异常自动回退 |
| **存储与内存占用（保留 128 KB BL）** | **Flash `396.3 KiB / 1,920 KiB`**，**AXI SRAM `90.5 KiB / 512 KiB`**，**`DTCM` `8.1 KiB / 128 KiB`**，**`SRAM4` `32 B / 64 KiB`**，`heap = 0 B` |
| **自动化测试与静态检查** | **156 passed / 0 failed**，`cargo clippy --workspace --all-targets -- -D warnings` 0 警告 |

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
