# RustPilot

100% 纯 Rust、零 C 代码、无传统 RTOS 内核的跨平台全机型飞控工程。

- **架构规范**：[docs/rfc/RFC-0001-architecture.md](docs/rfc/RFC-0001-architecture.md)
- **底层调度**：ARM Cortex-M NVIC 硬件分级抢占（`TIM7` P2 1 kHz 硬实时环）+ Embassy 编译期无栈异步执行器（零动态堆分配 `heap = 0 B`）
- **外部生态兼容**：原生兼容 ArduPilot MAVLink v2（Mission Planner / QGC）、`AUTOPILOT_VERSION`、`MISSION_*` v2 INT、`SET_MODE`、MAVFTP、64 项 ArduPilot 标准参数与 `apm.pdef.xml`、13 类 DataFlash `.bin` 黑匣子、DroneCAN、CRSF/ELRS、SBUS、u-blox UBX、MSP DisplayPort OSD、DShot/双向 DShot
- **纯 Rust 脚本沙箱**：零堆分配 `#![no_std]` WebAssembly 1.0 MVP 燃料计费解释器（`RustPilotWasmVm`），指令级防死循环 + 线性内存硬边界隔离
- **目标硬件**：`STM32H743/H753`（首块参考实板 **CUAV X7+ Rev V @ 480 MHz** 全链路实测通过）、`NXP i.MX RT1062` / 双核 `i.MX RT1176`、`GD32H757`、`Linux/PC SITL`
- **全机型支持**：多旋翼（QuadX / HexaX / OctoX）、倾转三旋翼、固定翼（L1 + TECS）、VTOL（QuadPlane / Tiltrotor 过渡）、直升机（120° CCPM）、无人车 / 无人船（差速 / 阿克曼）、6-DOF 水下机器人、天线跟踪器

## CUAV X7+ 全功能实机基准（v0.3 已验证）

| 指标 | 实测值 |
| :--- | :--- |
| 1 kHz 硬实时主环抖动 | **`1 μs`**（P2 `TIM7` `InterruptExecutor`，ESKF / 64 点 FFT / 谐波陷波三相位错峰） |
| 传感器融合与陷波 | 3× IMU（`ICM-42688-P` + 2× `ICM-20689` `3/3` TMR 健康投票）+ 64 点 FFT 动态谐波陷波 + 15 态 Joseph ESKF + 双 `MS5611` + `RM3100`/`I2C3` |
| 地面站全套协议 | 12 类 MAVLink v2 遥测 + `AUTOPILOT_VERSION` + `SET_MODE` + `MISSION_*` v2 INT 航点上传/回读/清空 |
| 64 项标准参数 + FRAM | `64/64` 参数全量读写，`WPNAV_SPEED` / `RTL_ALT` 经 32 KB SPI2 FRAM A/B CRC32 跨硬件重启持久化通过 |
| 纯 Rust Wasm 脚本沙箱 | `RustPilotWasmVm<2048>` 实板 20 Hz 持续运行真实 `.wasm` 字节码（`12 fuel/step`，0 故障，0 堆分配） |
| 机载总线外设 | `UART8` CRSF/SBUS 遥控、`USART1` u-blox UBX GPS、`FDCAN1` 1 Mbps DroneCAN 节点、`USART6` MSP DisplayPort OSD |
| MAVFTP 黑匣子与回放 | `/LOGS/00000001.BIN`（32.7 KB，13 类 DataFlash `FMT`）**`335.7–336.8 KB/s`**，`CalcFileCRC32` 比特一致，`replay-bench` 姿态偏差 `≤ 0.01°` |
| 固件体量（保留原厂 128 KB BL） | **Flash `307.9 KB / 1,920 KB`（16.0%）**，**静态 RAM `78.1 KB / 512 KB`（15.3%）**，`heap = 0 B` |
| 自动化测试与静态检查 | **138 passed / 0 failed**，`cargo clippy --workspace --all-targets -- -D warnings` 0 警告 |

## 快速构建与验证

### 1. 主机测试、板级校验与 SITL 仿真

```bash
# 安装 ARM Cortex-M7 硬浮点编译目标
rustup target add thumbv7em-none-eabihf

# 运行全工作空间单元测试（138 项）与 Clippy 静态检查
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings

# 校验全平台 board.toml 并导出 64 项 ArduPilot 参数元数据 apm.pdef.xml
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
