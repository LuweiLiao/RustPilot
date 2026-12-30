# RustPilot

100% 纯 Rust、零 C 代码、无传统 RTOS 内核的跨平台全机型飞控工程。

- **架构规范**：[docs/rfc/RFC-0001-architecture.md](docs/rfc/RFC-0001-architecture.md)
- **双速率硬抢占调度**：ARM Cortex-M NVIC 硬件多级抢占（`P0` `TIM2`+DMA、`P1` `TIM7` **4 kHz 姿态/角速率内环**、`P2` `TIM6_DAC` **500 Hz 稀疏对称 Joseph ESKF + 导航环**）+ Embassy 编译期无栈异步执行器（零动态堆分配 `heap = 0 B`）
- **外部生态兼容**：原生兼容 ArduPilot MAVLink v2（Mission Planner / QGC）、`AUTOPILOT_VERSION`、`POWER_STATUS`、`MAG_CAL_PROGRESS`/`REPORT`、`MISSION_*` v2 INT、`SET_MODE`、`DO_MOTOR_TEST`、`PREFLIGHT_CALIBRATION`、可写 MAVFTP、86 项 ArduPilot 标准参数与 `apm.pdef.xml`、13 类 DataFlash `.bin` 黑匣子、纯 `no_std` FAT32、DroneCAN、CRSF/ELRS、SBUS、u-blox UBX、MSP DisplayPort OSD、硬件 DMA DShot150/300/600
- **纯 Rust 脚本沙箱**：零堆分配 `#![no_std]` WebAssembly 1.0 MVP 燃料计费解释器（`RustPilotWasmVm<2048>`），支持 MAVFTP 上传 `/APM/SCRIPTS/MAIN.WASM` 免重启热加载与异常自动回退
- **目标硬件**：`STM32H743/H753`（首块参考实板 **CUAV X7+ Rev V @ 480 MHz** 全链路实测通过）、`NXP i.MX RT1062` / 双核 `i.MX RT1176`、`GD32H757`、`Linux/PC SITL`
- **全机型支持**：多旋翼（QuadX / HexaX / OctoX）、倾转三旋翼、固定翼（L1 + TECS）、VTOL（QuadPlane / Tiltrotor 过渡）、直升机（120° CCPM）、无人车 / 无人船（差速 / 阿克曼）、6-DOF 水下机器人、天线跟踪器

## CUAV X7+ 实飞预备版（v0.6 Pre-Flight RC1 实板全链路已验证）

| 指标 | 实测值 |
| :--- | :--- |
| **`P1` 4 kHz 硬实时控制环 (`TIM7`)** | 精确 **4,000 Hz**（`250 μs` 周期），**抖动 `1–2 μs`**；`DTCM (0x2000_0000)` 热路径纯 CPU 耗时 **`21–22 μs`（8.8% CPU）**；含三总线并行 SPI DMA + 4 kHz D 项 20 Hz 一阶低通 + `MOT_SPIN_ARM/MIN` 地面怠速保护 + `DShot600` 总壁钟 `112–113 μs / 250 μs` |
| **`P2` 500 Hz 稀疏 ESKF 环 (`TIM6_DAC`)** | 精确 **500 Hz**（`2,000 μs` 周期），稀疏对称 15 态 Joseph ESKF + 50 Hz 气压/罗盘 + 64 点 FFT 驻留 `DTCM`，被 `P1` 实时抢占 4 次后单拍峰值 **`1,205–1,211 μs / 2,000 μs`**，零丢拍 |
| **真机 `SDMMC1` 4-bit 异步 FAT32 黑匣子** | 纯 `no_std` 异步 FAT32（`FSInfo` O(1) 簇分配，绝不写裸 LBA 2048，非 FAT32 自动零写入降级 `RamOnly`）；实板挂载 8 GB microSD 卡自动创建并顺序递增 `/APM/LOGS/00000001.BIN` → `00000002.BIN`，50 Hz 持续刷盘 **`0` 写错**且 `P1` 抖动保持 **`1–2 μs`** |
| **零中断硬件 DMA `PB4` SBUS + `UART8` RCIN** | 严格对齐 `CUAV-X7/hwdef.dat`：`PB4 (TIM3_CH1)` → `DMAMUX1` → `DMA2_Stream0` 循环捕获 100 kbps 8E2 SoftSerial SBUS（**每边沿 0 次 CPU 中断**，正反相通用）+ `UART8` (`PE0/PE1`) 硬件 `RXINV` 自适应 SBUS/CRSF；实板锁存 16 通道（`rssi=100`），支持低油门偏航 1.5 s 摇杆解锁/上锁与 CH5 三段模式切换 |
| **三总线并行硬件 SPI DMA & 磁罗盘/标定** | `SPI4` (`ICM-42688-P` 4 kHz @ 15 MHz) + `SPI1` (`ICM-20689#1` 8 kHz 陀螺) + `SPI6` (`ICM-20689#2` 8 kHz 陀螺, `BDMA/SRAM4`) 三路并行 `join3`；板载 `SPI2 RM3100 (0x22)` 50 Hz 融合；陀螺/6 面加计/3D 罗盘标定经 32 KB FRAM A/B CRC32 持久化（86 项标准参数） |
| **数传、电源、安全开关与 `DShot600`** | `USART2` (`PD5/PD6`, 57.6 kbps) TELEM1 双向 MAVLink v2 + 双 USB CDC；`ADC1` 5 路电源监测（`POWER_STATUS`）+ `PE10/PE12` 安全开关 + `PE5` 蜂鸣器；`TIM5 + DMA1_CH0` 4 路同步 `DShot600` + `DO_MOTOR_TEST (209)` 安全门禁 |
| **并发 MAVFTP 与 Wasm 热重载** | 4 kHz `DShot600` + 500 Hz ESKF 满载下 MAVFTP 下载 `.bin` 达 **`343.5 KB/s`**（`p1_jit = 1 μs`）；支持 MAVFTP 上传或 SD 卡 `/APM/SCRIPTS/MAIN.WSM` 启动加载至 `RustPilotWasmVm<2048>` |
| **存储与内存占用（保留 128 KB BL）** | **Flash `429.1 KiB / 1,920 KiB`**，**AXI SRAM `104.3 KiB / 512 KiB`**，**`DTCM` `8.1 KiB / 128 KiB`**，**`SRAM4` `32 B / 64 KiB`**，`heap = 0 B` |
| **自动化测试与静态检查** | **160 passed / 0 failed**，`cargo clippy --workspace --all-targets -- -D warnings` 0 警告 |

## 快速构建与验证

### 1. 主机测试、板级校验与 SITL 仿真

```bash
# 安装 ARM Cortex-M7 硬浮点编译目标
rustup target add thumbv7em-none-eabihf

# 运行全工作空间单元测试（160 项）与 Clippy 静态检查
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
