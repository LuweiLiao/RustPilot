# RustPilot

100% 纯 Rust、零 C 代码、无传统 RTOS 内核的跨平台全机型飞控工程。

- **架构规范**：[docs/rfc/RFC-0001-architecture.md](docs/rfc/RFC-0001-architecture.md)
- **双速率硬抢占调度**：ARM Cortex-M NVIC 硬件多级抢占（`P0` `TIM2`+DMA、`P1` `TIM7` **4 kHz 姿态/角速率内环**、`P2` `TIM6_DAC` **500 Hz 稀疏对称 Joseph ESKF + 导航环**）+ Embassy 编译期无栈异步执行器（零动态堆分配 `heap = 0 B`）
- **外部生态兼容**：原生兼容 ArduPilot MAVLink v2（**38 种**标准消息全对齐 Mission Planner / QGC）+ MAVLink v1 (`0xFE`) 入站兼容；支持 **248 项** ArduPilot 标准参数（含 24-bit 传感器 `DEVID`/`HWID`、`AP_HW_CUAV_X7_PRO=1010`、`RC1..8` 标定与 `RCMAP_*`、`SERVO1..8` 输出表、`FLTMODE_CH`/`FLTMODE1..6` 六段模式、罗盘完整卡片、失控保护、扩展调参与串口配置）与 `apm.pdef.xml`；支持六面加计 `42429` 双向握手、`MAG_CAL_PROGRESS`/`REPORT`、`SENSOR_OFFSETS`、`GPS_GLOBAL_ORIGIN`、`ATTITUDE_TARGET`、`TIMESYNC`、经典 `LOG_REQUEST_LIST/DATA` 日志下载、`MISSION`/`FENCE`/`RALLY` 零超时握手、可写 MAVFTP、13 类 DataFlash `.bin`、纯 `no_std` FAT32、DroneCAN、CRSF/ELRS、SBUS、u-blox UBX、MSP DisplayPort OSD、硬件 DMA DShot150/300/600
- **纯 Rust 脚本沙箱**：零堆分配 `#![no_std]` WebAssembly 1.0 MVP 燃料计费解释器（`RustPilotWasmVm<2048>`），支持 MAVFTP 上传 `/APM/SCRIPTS/MAIN.WASM` 免重启热加载与异常自动回退
- **目标硬件**：`STM32H743/H753`（首块参考实板 **CUAV X7+ Rev V @ 480 MHz** 全链路实测通过）、`NXP i.MX RT1062` / 双核 `i.MX RT1176`、`GD32H757`、`Linux/PC SITL`
- **全机型支持**：多旋翼（QuadX / HexaX / OctoX）、倾转三旋翼、固定翼（L1 + TECS）、VTOL（QuadPlane / Tiltrotor 过渡）、直升机（120° CCPM）、无人车 / 无人船（差速 / 阿克曼）、6-DOF 水下机器人、天线跟踪器

## CUAV X7+ 实机已验证状态（v0.8 Mission Planner 全页面体验对齐）

| 指标 | 实测值 |
| :--- | :--- |
| **ArduPilot MAVLink v2/v1 全量协议对齐** | 真机实测输出 **38 种** ArduPilot 标准 MAVLink 消息（**0 CRC 错误**），完整覆盖 `HEARTBEAT`（`base_mode=0x59`/`MAV_STATE_CALIBRATING`）、`SENSOR_OFFSETS (150)`、`GPS_GLOBAL_ORIGIN (49)`/`SET_GPS_GLOBAL_ORIGIN (48)`、`ATTITUDE_TARGET (83)`、`TIMESYNC (111)`、经典 `LOG_REQUEST_LIST/ENTRY/DATA/ERASE/END (117..122)` 流式日志下载（真机拉取 `.bin` 首魔数 `0xA3 0x95 0x80`）、`SYSTEM_TIME`/`RAW_IMU`/`SCALED_IMU2/3`/`SCALED_PRESSURE2`/`BATTERY_STATUS`/`MEMINFO`/`HWSTATUS`/`AHRS`/`AHRS2`/`VIBRATION`/`HOME_POSITION`/`PROTOCOL_VERSION` 及 MAVLink v1 (`0xFE`) 入站 |
| **Mission Planner 全页面参数与 24-bit HWID（248 项）** | 实板全表返回 **248 / 248** 参数并落盘 32 KiB FRAM（`STAT_BOOTCNT` 跨重启递增已验证）：涵盖 24-bit 传感器 HWID（`BRD_TYPE=1010`、`ICM42688P`、`2×ICM20689`、`RM3100 SPI2`、`2×MS5611`）、`RC1..RC8_MIN/TRIM/MAX/REVERSED` + `RCMAP_*`（已实机联动遥控归一化）、`SERVO1..8_FUNCTION/MIN/TRIM/MAX/REVERSED`（支持 `DO_SET_SERVO (183)` 测试 AUX 通道）、`FLTMODE_CH`/`FLTMODE1..6`（已实机联动 ArduPilot 6 段 PWM 切换）、罗盘全卡片、失控保护、扩展调参与 `SERIAL0..5`/`OSD_TYPE`；支持 `MAV_CMD_PREFLIGHT_STORAGE (245)` 保存/恢复出厂默认 |
| **六面校准双向握手、围栏握手与 `STATUSTEXT` 横幅** | 启动 6 面加计校准时飞控主动下发 `COMMAND_LONG(42429, p1=1..6)` 并接收 MP 回传 `COMMAND_ACK(42429)` 自动推进至下一面；`MISSION_REQUEST_LIST` 严格区分 `Mission(0)`/`Fence(1)`/`Rally(2)` 零超时；连接与 `DO_SEND_BANNER (42428)` 下发 8 行完整硬件横幅 + `EKF3`/`RC`/`PreArm:` 实时提示 |
| **`P1` 4 kHz 硬实时控制环 (`TIM7`)** | 精确 **4,000 Hz**（`250 μs` 周期），**抖动 `1–2 μs`**；`DTCM (0x2000_0000)` 热路径纯 CPU 耗时 **`21–22 μs`（8.8% CPU）**；含三总线并行 SPI DMA + 4 kHz D 项低通（`ATC_RAT_RLL_FLTD`）+ `MOT_SPIN_ARM/MIN` 地面怠速保护 + `DShot600` 总壁钟 `113–115 μs / 250 μs` |
| **`P2` 500 Hz 稀疏 ESKF 环 (`TIM6_DAC`)** | 精确 **500 Hz**（`2,000 μs` 周期），稀疏对称 15 态 Joseph ESKF + 50 Hz 气压/罗盘 + 64 点 FFT 驻留 `DTCM`，被 `P1` 实时抢占 4 次后单拍峰值 **`1,108–1,111 μs / 2,000 μs`**，零丢拍 |
| **真机 `SDMMC1` 4-bit 异步 FAT32 黑匣子** | 纯 `no_std` 异步 FAT32（`FSInfo` O(1) 簇分配，绝不写裸 LBA 2048，非 FAT32 自动零写入降级 `RamOnly`）；实板挂载 8 GB microSD 卡顺序递增至 `/APM/LOGS/00000006.BIN`，50 Hz 持续刷盘 **`0` 写错**且 `P1` 抖动保持 **`1–2 μs`** |
| **零中断硬件 DMA `PB4` SBUS + `UART8` RCIN** | `PB4 (TIM3_CH1)` → `DMAMUX1` → `DMA2_Stream0` 循环捕获 100 kbps 8E2 SoftSerial SBUS（每边沿 0 次 CPU 中断，正反相通用）+ `UART8` 硬件 `RXINV` 自适应 SBUS/CRSF；实时应用 `RC1..8` 标定端点、`FS_THR_VALUE` 与 6 段 `FLTMODE1..6` |
| **存储与内存占用（保留 128 KB BL）** | **Flash `484.1 KiB / 1,920 KiB`**（`.text 441.5K + .rodata 34.9K + .data 7.0K`），**AXI SRAM `126.9 KiB / 512 KiB`**，**`DTCM` `8.1 KiB / 128 KiB`**，**`SRAM4` `32 B / 64 KiB`**，`heap = 0 B` |
| **自动化测试与静态检查** | **167 passed / 0 failed**，`cargo clippy --workspace --all-targets -- -D warnings` 与 `boards/cuav-x7plus`（默认真机 & `--features renode-sim`）均 **0 警告** |

## 双轨仿真体系（v0.9 ArduPilot 同款 SITL + Renode STM32H743 虚拟 MCU 联合仿真）

| 轨道 | 架构与实测指标 |
| :--- | :--- |
| **Track A：原生 ArduPilot 同款 SITL（`crates/rp-sim`）** | 直接复用与真机一致的 `EskfCore` + `FlightModeManager` + `CascadedPidController` + `DynamicAllocator` + `BlackboxStore`；默认监听 **TCP `5760`**（Mission Planner 直接选 TCP → `127.0.0.1:5760`）并可选同时监听 **UDP `14550`**；内置完整 **ArduPilot `SIM_JSON` 物理协议（UDP `9002`，40B 小端 PWM `magic=18458` ↔ JSON 刚体状态）**，既可一键对接 **Gazebo (`ardupilot_gazebo`) / Simulink**，也自带零依赖 `--physics-server`；实测 **39 种** MAVLink v2 消息（`0` CRC 错误）、**248/248** 参数、`GUIDED` 起飞精确爬升 `15.00 m`、`AUTO` 航点巡航、`RTL` 与 DataFlash `A39580` 下载全部通过 |
| **Track B：Renode STM32H743 虚拟 MCU 联合仿真（`sim/renode/`）** | 在 **Renode v1.16.0** 中直接运行真实编译的 **`thumbv7em-none-eabihf` ARM Cortex-M7 ELF**（`boards/cuav-x7plus --features renode-sim`，共享 `memory.x` 与 `0x08020000` 向量表，保留 `TIM7` `P1` 抢占 `TIM6_DAC` `P2` NVIC 硬件架构）；虚拟硬件桥 `RustPilotSilBridge.cs` 在真实 STM32H7 外设寄存器层模拟 **`SPI4` (`ICM-42688-P 0x47` + `MS5611 CRC4`)**、读取 **`TIM5 CCR1..4`** 硬件 PWM 脉宽发往 UDP `9002` 6-DOF 物理服务、通过 **`USART1`** 注入真实 10 Hz 二进制 `UBX-NAV-PVT`、并将 **`USART2` (TELEM1)** 裸二进制桥接至主机 **TCP `5760`**；实测真实 ARM 固件零 CRC 错误拉取 248 参数（实探 `INS_ACC_ID=3407906` / `BARO1_DEVID=721186`）、3D GPS 14 星锁定、解锁给油门后 `TIM5` PWM 驱动外部 6-DOF 物理服务完成闭环爬升 |

## 快速构建与验证

### 1. 主机测试、板级校验与 ArduPilot 同款 SITL 仿真

```bash
# 安装 ARM Cortex-M7 硬浮点编译目标
rustup target add thumbv7em-none-eabihf

# 运行全工作空间单元测试（167 项）与 Clippy 静态检查
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings

# 校验全平台 board.toml 并导出 248 项 ArduPilot 参数元数据 apm.pdef.xml
cargo run --bin board-gen -- boards
cargo run --bin param-meta-gen -- --out target/apm.pdef.xml

# 启动 ArduPilot 同款实时 SITL（Mission Planner 直接连接 TCP 127.0.0.1:5760，同时开放 UDP 14550）
cargo run --release --bin rustpilot-sitl -- --tcp 0.0.0.0:5760 --udp 0.0.0.0:14550

# 对接外部 ArduPilot JSON 物理引擎（Gazebo ardupilot_gazebo / Simulink / 自带独立 6-DOF 物理服务）
cargo run --release --bin rustpilot-sitl -- --physics-server 127.0.0.1:9002
cargo run --release --bin rustpilot-sitl -- --tcp 0.0.0.0:5760 --model json:127.0.0.1:9002

# 离线千倍速确定性回归并导出 ArduPilot DataFlash .bin 日志
cargo run --release --bin rustpilot-sitl -- --steps 4000 --speedup 0 --auto-arm --log target/sitl.bin

# 使用真实 ArduPilot DataFlash .bin 日志评估 ESKF 精度
cargo run --release --bin replay-bench -- path/to/flight.bin
```

### 2. Renode STM32H743 虚拟 MCU 联合仿真（运行真实 ARM Cortex-M7 固件 ELF）

```bash
# 1) 编译带 renode-sim 特性的真实 STM32H743 ARM Cortex-M7 ELF（不改动默认真机固件行为）
cd boards/cuav-x7plus
cargo build --release --features renode-sim
cd ../..

# 2) 终端 1：启动 6-DOF 物理服务（或直接启动 Gazebo ardupilot_gazebo 监听 UDP 9002）
cargo run --release --bin rustpilot-sitl -- --physics-server 127.0.0.1:9002

# 3) 终端 2：启动 Renode STM32H743 虚拟飞控（将 STM32H7 USART2 桥接至主机 TCP 5760）
renode --disable-xwt sim/renode/cuav_x7plus_cosim.resc

# 4) 打开 Mission Planner / QGroundControl 选择 TCP -> 127.0.0.1:5760 即可操控虚拟 STM32H743 飞控
```

### 3. 编译与刷写 CUAV X7+（STM32H743 真机）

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
