# RustPilot ArduPilot 对齐清单

最后核对：2027-01-01，基线 `c7d0df9`。文件名里的 `v1.1` 是这份清单最初建立时的版本号。

状态分三档，避免把“有代码”读成“能用”：

- **固件已接线**：X7+ 固件会执行到。
- **仅库或仿真**：有实现和测试，固件不调用。
- **未实现**。

任何一档都不代表实飞验证过。实飞记录为 0 小时。

## 固件已接线

### 参数与地面站

- 252 项核心参数保存在 `CoreParams`，热路径直接读字段；`param-meta-gen` 为它们生成 `apm.pdef.xml`。
- `ExtendedParams` 另有 735 项 Mission Planner 目录参数，SITL 和 X7+ 的 USB/TELEM1 读写与核心参数连续编号，合计 987 项。**这 735 项只用于兼容参数编号，能读写和掉电保存，飞行算法不读取。**
- 核心和扩展参数分别用 FRAM A/B 日志保存（`RPP1`、`RPE1`）。

### 估计与控制

- 三通道 24 态 EKF3（`MultiLaneEskf3<3>`，每路 IMU 一条），气压、磁罗盘和 GNSS 按测量时刻做延迟融合。
- 控制分配按 `FRAME_CLASS` 和 `FRAME_TYPE` 选择机型并支持热更新。X7+ 的主线是 X 构型四旋翼。
- 参数按分组热更新；CPU 负载按 P1 实测上报。
- `ControlAuthorityArbiter`：模式请求和 Guided 目标按来源仲裁（RC、地面站、机载计算机、脚本），摇杆接管、失控保护和租约过期会丢弃外部目标。飞手开关停在手动类模式时，地面站的切模式指令被拒绝，这和 ArduPilot 不同。
- 位置类模式要求 GNSS 有效定位、局部 NED 原点和 1 s 内的新数据。
- MAVLink v2 签名门禁覆盖全部 v2 入站帧，默认关闭，没有 `SETUP_SIGNING` 和密钥持久化。

### 飞行模式与安全

- Circle、Drift、Sport、AutoTune、PosHold、Brake、Throw、GuidedNoGps、SmartRTL、FlowHold、Follow、ZigZag、SystemID、Autorotate、Turtle 有统一模式编号。SmartRTL 使用固定容量路径记录器。
- 分层失控仲裁覆盖急停、撞机、电池、EKF、地形、围栏、RC、地面站和 GPS。X7+ 目前不提供撞机、地面站失联和地形输入。GPS 失控只在需要位置的模式下触发。失控保护锁存到上锁为止，和 ArduPilot 不同；CAN 电池路径另有缺口，见 [上飞准备](cuav-x7plus-quad-flight-readiness.md) 第 2 节。
- 固定翼 Land 的 Approach、Flare、Rollout、Complete 阶段机。

### MAVLink 外部控制与外设消息

- `SET_ATTITUDE_TARGET`、`SET_POSITION_TARGET_LOCAL_NED`、`SET_POSITION_TARGET_GLOBAL_INT`、`COMMAND_INT`、`MISSION_REQUEST`、`MISSION_SET_CURRENT` 解码，含 v2 尾零截断处理。
- 兼容旧版 `MISSION_ITEM` / `MISSION_REQUEST` 浮点协议（SITL）。
- 任务上传上限 64 项；围栏和 Rally 的上传返回 `UNSUPPORTED`。
- `DISTANCE_SENSOR`、`OBSTACLE_DISTANCE`、`LANDING_TARGET`、`TERRAIN_DATA`、ADS-B 解码；`DO_DIGICAM_CONTROL`、`DO_MOUNT_CONTROL` 确认并维护相机触发序号。

### 日志与脚本

- SD 卡 FAT32 黑匣子写入。MAVLink 日志下载提供 RAM 缓冲内容。
- 受限 Wasm 脚本沙箱，带 Lua 常用风格 API 名称。

## 仅库或仿真

| 功能 | 实现 | 现状 |
| :--- | :--- | :--- |
| `RPP2` 名称哈希追加日志 | `rp_params::journal::V2Journal` | 固件仍用 `RPP1`。迁移、压缩和 ArduPilot FRAM 探测都只在库里，且有已知缺陷，接入前必须修 |
| `SERIALn_PROTOCOL` 串口管理 | `rp_protocols::serial_mgr::SerialPortManager` | X7+ 串口用途仍在 bringup 代码里固定 |
| `SERVOn_FUNCTION` 路由 | `rp_control::ServoFunctionMap` | 固件输出走分配器的固定映射；接入前要先修反向推进通道的缺陷 |
| 电机失效重构 | `MatrixAllocator`、`motor_health_from_erpm` | 内核支持；固件没有上报电机反馈 |
| 高速批量记录与回放记录 | `ISBH`/`ISBD`/`RPKI`/`RPKO` | 固件不写 |
| SD 日志列举与分块读取 | `Fat32Volume::list_log_files`、`read_file_chunk` | 固件没有调用 |
| 空速、测距、光流融合入口 | `SlowLoopKernel::feed_aux_sensors` | X7+ 没有调用 |
| 轮速编码器与打滑检测 | `rp-estimator` | 没有接入固件 |
| 固定翼、故障注入场景 | `rp-sim` | 仅主机 |

## 未实现

- VIO、双天线航向的融合。
- 地形数据下载和完整的 Dijkstra/BendyRuler 避障。
- OpenDroneID、绞盘等设备。
- DroneCAN 全量服务（动态节点分配、参数服务、全部标准数据类型）。
- 固定翼高保真气动 HIL、Soaring、AutoTune 真机流程、直升机 autorotation 和完整 CCPM 保护。
- Rover/Boat 的完整导航和船体动力学。
- ArduPilot Lua API 的逐项语义兼容。

## 历史验证记录（Wave 1–9 之前的固件）

下面的记录说明当时的版本做到过什么。它们不能当作当前固件的证据。

- v1.1.0 ARM ELF 在 Renode v1.16.0 上闭环：真实 STM32H743 ELF 经虚拟 SPI4、TIM5、USART1、USART2 和 UDP 9002 物理服务。
- MAVLink 测试读取到 983 项参数（248 核心 + 735 扩展）。解锁并 `NAV_TAKEOFF(10 m)`，PWM 从 1000 进入 1080，高度到 10.10 m，稳定在约 10.08 m。
- 提交 `2f2e473` 重跑同一闭环：稳定高度 10.08–10.14 m，姿态 0.0°，PWM 1490–1496 µs。
- 提交 `7ab3b66` 再次通过，Renode 读到 `EKF3 24-state P2 active`，GPS 3D/14 星，四元数范数 1.0。
- 固定翼联合仿真完成 `Approach -> Flare -> Rollout -> Complete`，16.22 s 接地，跑道端点误差约 22.8 m，接地空速约 0.24 m/s。2027-01-01 用 `rustpilot-sitl --scenario fixedwing-land` 复跑结果一致。
- 实板（CMSIS-DAP）：写入 `7ab3b66` 镜像并经 OpenOCD 校验。Bootloader 前 128 KiB 与备份一致，应用区 605792 字节逐字节一致，应用镜像 SHA-256 为 `68617a2d800ea9482b0e2975d75efc8a1d7b32c9ea644e56cec27fbfc849e509`。硬复位后枚举为 `1209:5740 Generic CUAV-X7Plus`。
- 实板 USB/MAVLink 读回：983 项参数、31 帧 `ATTITUDE_TARGET`（四元数范数 1.0）、`DO_DIGICAM_CONTROL` 返回 `ACCEPTED`，IMU、双气压计、磁罗盘、FRAM、EKF3 对齐和 `PreArm: RC not found` 状态文本。没有装桨，没有飞行。

## 当前主机验证

2027-01-01，Windows，基线 `c7d0df9`：

- `cargo fmt --all -- --check` 通过。
- `cargo xtask check` 通过：`arch-guard`、6 个 `board.toml`、clippy `-D warnings`、446 项测试。
- `cargo xtask sitl` 通过。
- `cargo xtask fw --board all` 通过：X7+ 默认固件 Flash 736 KiB / 1920 KiB，`renode-sim` 508 KiB，Pixhawk 6X 248 KiB。

这次没有运行 Renode，也没有接实板。
