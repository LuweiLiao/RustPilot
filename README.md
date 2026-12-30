# RustPilot

100% 纯 Rust、零 C 代码、无传统 RTOS 内核的跨平台全机型飞控工程。

- **架构规范**：[docs/rfc/RFC-0001-architecture.md](docs/rfc/RFC-0001-architecture.md)
- **底层调度**：ARM Cortex-M NVIC 硬件分级抢占（`TIM7` P2 1 kHz 硬实时环）+ Embassy 编译期无栈异步执行器（零动态堆分配）
- **外部生态兼容**：原生兼容 ArduPilot MAVLink v2（Mission Planner / QGC）、MAVFTP、ArduPilot 参数命名与 `apm.pdef.xml`、DataFlash `.bin` 黑匣子、DroneCAN、CRSF/SBUS、u-blox UBX、MSP DisplayPort OSD
- **目标硬件**：`STM32H743/H753`（首块参考实板 **CUAV X7+ Rev V @ 480 MHz** 已验证）、`NXP i.MX RT1062` / 双核 `i.MX RT1176`、`GD32H757`、`Linux/PC SITL`
- **全机型支持**：多旋翼（QuadX / HexaX / OctoX）、倾转三旋翼、固定翼、VTOL（QuadPlane / Tiltrotor）、直升机、无人车 / 无人船、水下机器人、天线跟踪器

## CUAV X7+ 实机基准（v0.2 已验证）

| 指标 | 实测值 |
| :--- | :--- |
| 1 kHz 硬实时环抖动 | **`0 μs`**（P2 `TIM7` `InterruptExecutor`） |
| 三冗余 IMU + 15 态 ESKF | `ICM-42688-P` + 2× `ICM-20689`（`3/3` TMR 健康投票）+ 双 `MS5611` |
| 32 KB SPI2 FRAM 持久化 | A/B 双槽 CRC32，跨 `SCB::sys_reset()` 真机重启验证通过 |
| MAVFTP 黑匣子回传 | `/LOGS/00000001.BIN`（32.7 KB）**`316.3 KB/s`**，`CalcFileCRC32` 比特一致 |
| 固件体量（保留原厂 128 KB BL） | Flash `197.1 KB / 1,920 KB`（10.3%），静态 RAM `55.4 KB / 512 KB`（10.8%），`heap = 0 B` |

## 快速构建与验证

### 1. 主机测试、板级校验与 SITL 仿真

```bash
# 安装 ARM Cortex-M7 硬浮点编译目标
rustup target add thumbv7em-none-eabihf

# 运行全工作空间单元测试与 Clippy 静态检查
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings

# 校验全平台 board.toml 并导出 ArduPilot 参数元数据 apm.pdef.xml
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
