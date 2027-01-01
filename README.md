# RustPilot

用 Rust 编写的飞控工程：固件是 `no_std` Rust，不带传统 RTOS 内核，用 ARM Cortex-M NVIC 抢占加 Embassy 异步执行器做调度。参考硬件是 CUAV X7+（STM32H743）。

> [!CAUTION]
> **实飞验证为 0 小时。不要装桨飞行。**
> Wave 8–10 改动了估计器、控制权仲裁、失控保护和执行器反馈，之后的固件还没有做过任何实板验证。装桨前必须用当前固件完整做一遍无桨台架。
>
> 门禁清单和尚存缺口见 [CUAV X7+ 四旋翼上飞准备](docs/cuav-x7plus-quad-flight-readiness.md)。

## 成熟度矩阵

五级由低到高。✅ 表示有证据；◐ 表示只覆盖了一部分；历史表示证据来自 Wave 8–10 之前的固件，当前固件要重做；— 表示没有。

- **L1 编译通过 (Compiled)**：能为目标平台构建。
- **L2 单元与集成测试 (Unit/Integration)**：主机上有自动化测试。
- **L3 故障注入闭环 SITL (Fault-Injected SITL)**：在仿真对象上注入故障并闭环断言。
- **L4 台架/联合仿真验证 (Bench / Renode Co-Sim)**：在实板或 Renode 虚拟 MCU 上验证过。
- **L5 实飞验证 (Flight-Proven)**：有真实飞行记录。

| 子系统 | L1 | L2 | L3 | L4 | L5 | 当前固件里的状态 |
| :--- | :-: | :-: | :-: | :-: | :-: | :--- |
| 24 态延迟融合 EKF3、`MultiLaneEskf3<3>` | ✅ | ✅ | ✅ | — | — | 经 `EkfLanes` 接入 `SlowLoopKernel` |
| `ControlAuthorityArbiter` 控制权仲裁 | ✅ | ✅ | ◐ | — | — | X7+ 的模式和 Guided 目标按来源仲裁；场景不经过 `rp-runtime` |
| `MatrixAllocator` 电机失效重构 | ✅ | ✅ | ✅ | — | — | 场景直接置健康掩码；固件没有上报电机健康，不会触发 |
| DShot eRPM 反馈、eRPM 谐波陷波 | ✅ | ✅ | — | — | — | 内核接口就绪；板级没有调用 `update_actuator_feedback` |
| DShot600 输出、SBUS/CRSF、UBX | ✅ | ✅ | — | 历史 | — | X7+ 已接线 |
| 核心参数 FRAM 持久化（`RPP1`） | ✅ | ✅ | — | 历史 | — | X7+ 使用的格式 |
| `RPP2` 追加日志（`V2Journal`） | ✅ | ✅ | — | — | — | 仅库，固件未启用 |
| MAVLink v2 签名（`MavlinkSigner`） | ✅ | ✅ | — | — | — | X7+ 入站门禁已接线，默认关闭 |
| `SerialPortManager`、`ServoFunctionMap` | ✅ | ✅ | — | — | — | 仅库，固件未启用 |
| SD 卡 FAT32 黑匣子写入 | ✅ | ✅ | — | 历史 | — | X7+ 已接线 |
| `ISBH`/`ISBD`/`RPKI`/`RPKO`、SD 日志读取 | ✅ | ✅ | — | — | — | 固件不写这些记录；日志下载读 RAM 缓冲 |
| EKF3 确定性回放（`replay-bench --eskf3`） | ✅ | ✅ | — | — | — | 主机工具；还没有真机日志可回放 |
| `board.toml` 校验与代码生成 | ✅ | ✅ | — | — | — | 两块 STM32H7 板的 `build.rs` 在用 |
| CUAV X7+ 整机固件 | ✅ | — | — | 历史 | — | 新固件需重做无桨台架 |
| Pixhawk 6X 固件 | ✅ | — | — | — | — | 只有串口遥测和看门狗，不驱动传感器与输出 |

**L5 实飞验证 = 0 小时，当前处于装桨前门禁阶段。**

仿真层次的说明：

- 六个故障注入场景是简化对象上的回归测试，各自直接调用被测模块，没有跑整套 `rp-runtime` 内核。
- 交互式 `rustpilot-sitl` 使用 15 态 `EskfCore` 和自己的装配，与固件的 EKF3 路径不同。它的结果不能当作固件证据。
- `◐`、`✅` 只说明对应层级有证据。控制权仲裁、GNSS 位置门和签名门禁的板级接线只有 `rp-runtime` 侧的单元测试，`boards/` 里的代码没有主机测试。
- 历史台架与 Renode 记录见 [ArduPilot 对齐清单](docs/ardupilot-parity-v1.1.md)。

## 架构

`tools/arch-guard` 强制六层依赖 DAG，一个 crate 只能依赖更低层或同层：

| 层 | 内容 |
| :-: | :--- |
| L0 | `rp-math` |
| L1 | `rp-bus`、`rp-pal`、`rp-params`、`rp-vehicles`（叶子领域枚举） |
| L2 | `rp-drivers`、`rp-estimator`、`rp-control`、`rp-protocols` |
| L3 | `rp-flight-core` |
| L4 | `rp-ap-compat`、`rp-logger`、`rp-scripting`、`rp-runtime` |
| L5 | `rp-sim`、`hal/rp-hal-*`、`boards/*`、`tools/*` |

HAL 只允许依赖 L0–L1。当前还剩一条登记在案的例外：`rp-hal-stm32 -> rp-logger`（`sdlog.rs` 直接使用 `Fat32Volume`）。15 个 `crates/*` 全部 `#![forbid(unsafe_code)]`（HAL 和板级代码含 `unsafe`），仓库里每个 `.rs` 文件都不超过 600 行。

两个内核由固件共用：

- `FastLoopKernel`：IMU 表决、滤波、解锁状态机、姿态/角速率控制和控制分配。X7+ 上由 `TIM7` 以 4 kHz 运行。
- `SlowLoopKernel`：三通道 EKF3、飞行模式、失控保护和控制权仲裁。X7+ 上由 `TIM6_DAC` 以 500 Hz 运行。

控制权按 `EmergencyStop > HardwareSafety > Failsafe > PilotRc > GcsCommand > CompanionOffboard > WasmScript` 七级仲裁，租约最长 5 s，仲裁事件记入 32 条环形缓冲。

X7+ 的模式请求和 Guided 目标都经仲裁，来源分别是 RC 开关（`PilotRc`）、地面站（`GcsCommand`）、`SET_ATTITUDE_TARGET`（`CompanionOffboard`）和脚本（`WasmScript`）。一个后果要提前知道：**飞手开关停在手动类模式时，地面站切返航、降落等模式的指令会被拒绝。**

参数方面有一点要说清楚：`ExtendedParams` 里有 735 项扩展目录参数，是为了让 Mission Planner 的参数编号保持连续。它们能读写和掉电保存，但飞行算法不读取它们。

## 支持的硬件

| 板卡 | MCU | `board_id` | 状态 |
| :--- | :--- | :-: | :--- |
| `cuav-x7plus` | STM32H743 @ 480 MHz | 1010 | 完整接线的参考板 |
| `stm32-pixhawk6x` | STM32H753 @ 480 MHz | 53 | 启动固件，279 行 Rust |
| `gd32-h757-fc`、`imxrt-rt1062-fc`、`imxrt-rt1176-fc`、`sitl-generic` | — | — | 只有 `board.toml` 清单，没有固件工程 |

移植新板卡见 [板卡移植指南](docs/board-porting-guide.md)。

## 快速开始

CI 使用 Rust 1.95。

```bash
rustup target add thumbv7em-none-eabihf

cargo xtask check                 # arch-guard、board-gen、工作区 clippy 和测试
cargo xtask sitl --nocapture      # 故障注入场景
cargo xtask replay                # replay-bench 测试（含确定性回放）
cargo xtask fw --board all        # X7+（默认与 renode-sim）和 6X：clippy、release、预算检查

cargo xtask release-apj --board cuav-x7plus     --out target/release-artifacts/rustpilot-cuav-x7plus.apj
cargo xtask release-apj --board stm32-pixhawk6x --out target/release-artifacts/rustpilot-pixhawk6x.apj
```

`release-apj --skip-build` 复用 `cargo xtask fw` 刚生成的 ELF。回放自己的日志：

```bash
cargo xtask replay path/to/flight.bin --eskf3 --multi-lane --verify-determinism
```

`--expect-hash <sha256>` 用于和已知摘要比对。

### 交互式 SITL

```bash
# Mission Planner / QGC 连接 TCP 127.0.0.1:5760
cargo run --release --bin rustpilot-sitl -- --tcp 0.0.0.0:5760 --udp 0.0.0.0:14550

# 固定翼自动着陆场景
cargo run --release --bin rustpilot-sitl -- --scenario fixedwing-land
```

### Renode STM32H743 联合仿真

```bash
(cd boards/cuav-x7plus && cargo build --release --features renode-sim)
cargo run --release --bin rustpilot-sitl -- --physics-server 127.0.0.1:9002   # 终端 1
renode --disable-xwt sim/renode/cuav_x7plus_cosim.resc                        # 终端 2
```

### SWD 刷写（仅限无桨台架）

应用链接在 `0x08020000`，保留原厂 128 KiB Bootloader。

```bash
cd boards/cuav-x7plus && cargo build --release
openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg -c "adapter speed 2000" \
  -c "program target/thumbv7em-none-eabihf/release/rustpilot-cuav-x7plus verify reset exit"
```

Pixhawk 6X 的二进制名是 `rustpilot-pixhawk6x`。从 Windows 同步到远程 Linux 构建机可用 `scripts/remote-run.ps1`。

## 文档

- [RFC-0002 十年架构蓝图与实施进度总账](docs/rfc/RFC-0002-global-10yr-architecture.md)
- [RFC-0001 早期架构规范](docs/rfc/RFC-0001-architecture.md)（历史文档，部分内容与现状不符）
- [CUAV X7+ 四旋翼上飞准备](docs/cuav-x7plus-quad-flight-readiness.md)
- [ArduPilot 对齐清单](docs/ardupilot-parity-v1.1.md)
- [板卡移植指南](docs/board-porting-guide.md)
- [贡献指南](CONTRIBUTING.md) 与 [安全策略](SECURITY.md)

## 开源许可

双许可：[MIT](LICENSE-MIT) OR [Apache-2.0](LICENSE-APACHE)。
