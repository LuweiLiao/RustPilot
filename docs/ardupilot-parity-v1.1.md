# RustPilot v1.1 ArduPilot 对齐清单

本轮按照本地 ArduPilot 源码和 Mission Planner 参数元数据做了第一批功能扩展。这里区分已经写入 Rust 代码的功能、已经通过仿真验证的功能，以及还需要继续实现的功能。

## 本轮已经落地

### 参数和地面站

- 核心控制参数仍然保留在 `CoreParams`，热路径直接读结构体字段。
- 新增 735 项 Mission Planner 参数目录，`ExtendedParams` 使用固定数组保存参数值。
- SITL 和 CUAV X7+ 的 USB/TELEM1 参数读写都支持核心参数加扩展参数，参数编号连续。
- 核心参数继续使用原有 FRAM A/B 日志，扩展参数使用独立的紧凑 FRAM A/B 日志，记录索引和值，启动时恢复，参数修改后随保存信号落盘。

### 飞行模式和安全

- 增加 Circle、Drift、Sport、AutoTune、PosHold、Brake、Throw、GuidedNoGps、SmartRTL、FlowHold、Follow、ZigZag、SystemID、Autorotate、Turtle 的统一模式编号。
- SmartRTL 使用固定容量路径记录器，满载时丢弃最早轨迹点。
- Brake、Circle、Follow、Throw、SystemID 已有独立的无堆制导组件，并接入 `FlightModeManager`。
- 增加分层失控仲裁，支持遥控链路、地面站链路、GPS、EKF、地形、围栏、电池、碰撞和急停，带触发去抖与恢复滞回。
- 增加 `MultiLaneEskf`，每条 lane 独立运行 ESKF，并按健康度和新息比选择活动 lane。
- 增加固定容量 Terrain 网格、地形跟随、BendyRuler 风格避障、精确降落和降落伞部署状态机，并提供 `DISTANCE_SENSOR`、`OBSTACLE_DISTANCE`、`LANDING_TARGET`、`TERRAIN_DATA` 解码。
- 增加 ADS-B 交通目标跟踪、近距威胁等级判断和固定容量相机触发调度器。
- SITL 已接收 `MAV_CMD_DO_DIGICAM_CONTROL` 和 `MAV_CMD_DO_MOUNT_CONTROL`，返回标准确认并维护相机触发序号。
- CUAV X7+ 也已在 USB/TELEM1 命令处理器中接收这两个命令，`DO_DIGICAM_CONTROL` 会生成相机触发序号和状态事件。
- CUAV X7+ 也会把 ADS-B 交通目标消息送入 P2 交通威胁评估。
- 增加测距仪观测滤波和跳变拒绝，供高度和地形服务使用。
- 增加 Rover/Boat 轮速编码器转换、速度输出和 GNSS 打滑检测。
- 增加 `Eskf3Core` 24 状态扩展，包含风速 N/E、地磁地球场、机体磁场和地形高度状态，并提供 `MultiLaneEskf3`。
- X7+ P2 已直接使用 `Eskf3Core`。`EK3_ENABLE` 控制扩展状态开关，USB/诊断快照输出风速、地形高度和 active lane，24 状态对象驻留 DTCM，P2 仍保持 500 Hz 调度。
- 脚本沙箱新增 Lua 常用风格 API 名称，支持四元数、位置速度、空速、风速、测距、ADS-B 威胁、航点目标、姿态四元数、云台四元数和相机触发命令，仍受固定燃料和安全仲裁限制。
- 固定翼 Land 模式加入 Approach、Flare、Rollout、Complete 阶段机，按空速、跑道距离和高度切换 TECS 目标、拉平俯仰和油门。
- 新增 `rustpilot-sitl --scenario fixedwing-land` 联合仿真场景，使用同一套 `FlightModeManager` 固定翼 Land 控制器和确定性滑翔机物理模型闭环验证跑道接地。

### MAVLink 外部控制

- 新增 common.xml 中的 `SET_ATTITUDE_TARGET`、`SET_POSITION_TARGET_LOCAL_NED`、`SET_POSITION_TARGET_GLOBAL_INT`、`COMMAND_INT`、`MISSION_REQUEST`、`MISSION_SET_CURRENT` 解码。
- 兼容旧版 Mission Planner 的 `MISSION_ITEM` / `MISSION_REQUEST` 浮点协议，并在 SITL 中转换到统一的 `MISSION_ITEM_INT` 内部格式。
- `SET_ATTITUDE_TARGET` 直接进入四元数姿态目标，协议层和控制热路径都不经过欧拉角。
- SITL 已验证四元数姿态直控、局部 NED 位置直控、全球坐标位置直控和 `COMMAND_INT` 导航命令。
- CUAV X7+ USB/TELEM1 已把这些外部控制消息送入 P2 导航环，姿态消息直接写入四元数目标，不经过欧拉角。
- CUAV X7+ USB/TELEM1 已接收距离传感器、障碍物距离和精确降落目标，交给 P2 的避障和降落服务。

## 本轮联合仿真和真机验证记录

- `llw-pc` 上使用 RustPilot v1.1.0 ARM ELF 和 Renode v1.16.0 复跑 Track B，真实 STM32H743 ELF 通过虚拟 SPI4、TIM5、USART1、USART2 与 UDP 9002 物理服务闭环。
- Mission Planner 等价 MAVLink 测试读取到 **983 项参数**，其中 248 项核心参数和 735 项扩展目录参数均返回。随后发送 `COMMAND_LONG` 解锁和 `NAV_TAKEOFF(10 m)`，Renode 日志显示 PWM 从 `1000` 进入 `1080`，高度上升到 `10.10 m`，最终稳定在约 `10.08 m`。
- 最新提交 `2f2e473` 已重新完成同一套 ARM Release + Renode + UDP 9002 闭环，稳定高度为 `10.08..10.14 m`，姿态保持 `0.0°`，PWM 稳定在 `1490..1496 us`。
- 最新主线 `7ab3b66` 在同一套 ARM Release + Renode + UDP 9002 流程中再次通过。Renode 读到 `EKF3 24-state P2 active`，983 项参数、GPS 3D/14 星、四元数范数 1.0，解锁并起飞到 10 m 后稳定在 10 m 附近。
- 固定翼联合仿真完成四阶段闭环，`Approach -> Flare -> Rollout -> Complete`，16.22 s 接地，跑道端点误差约 22.8 m，接地空速约 0.24 m/s。
- 物理服务与 Renode 在整个测试窗口保持锁步，日志显示 `0` 姿态偏差、PWM 约 `1490..1496 us`，未出现 CRC 或通信断链。
- `llw-pc` 已检测到 CMSIS-DAP，SWD 写入 `7ab3b66` 带 ArduPilot 固件描述符的应用镜像并通过 OpenOCD 校验。读回的 2 MiB Flash 中，bootloader 前 128 KiB 与刷写前备份完全一致，应用区 605792 字节逐字节一致，应用镜像 SHA-256 为 `68617a2d800ea9482b0e2975d75efc8a1d7b32c9ea644e56cec27fbfc849e509`。硬复位后枚举为 `1209:5740 Generic CUAV-X7Plus`。
- 物理板 USB/MAVLink 读回收到 983 项参数、31 帧 `ATTITUDE_TARGET`（四元数范数 1.0）、`DO_DIGICAM_CONTROL` 的 `COMMAND_ACK=ACCEPTED`，以及 IMU、双气压计、磁罗盘、FRAM、EKF3 对齐和 `PreArm: RC not found` 状态文本。没有执行装桨或飞行试验。
- MAVLink v2 尾零截断已经在这些新消息的解码器中补齐，缺省尾字段会恢复为零。

## 验证结果

- 工作空间单测全部通过，共 204 项。
- 工作空间 `cargo clippy --workspace --all-targets -- -D warnings` 通过。
- CUAV X7+ 默认固件 `cargo check`、`cargo build --release` 通过。
- CUAV X7+ `renode-sim` 固件 `cargo check`、`cargo clippy -D warnings`、`cargo build --release --features renode-sim` 通过。
- SITL 新增 common MAVLink 外部控制测试，确认姿态四元数保持原值，局部 NED 目标保持米制坐标。

## 还没有达到完整 ArduPilot 功能覆盖的部分

这些项目不能因为参数名或 MAVLink 消息已经存在就算完成，仍需继续写入真实控制和设备逻辑。

- EKF3 24 状态已经接入 X7+ P2。光流、VIO、双天线航向、空速和完整观测亲和性还没有接入实机闭环。
- Terrain 数据下载、地形跟随、避障数据库和 BendyRuler/Dijkstra 避障。
- 相机触发、云台挂载、测距仪、ADSB、精确着陆等基础链路已经接入，OpenDroneID、绞盘和完整设备驱动仍未覆盖。
- DroneCAN 全量服务，包括节点动态分配、参数服务、GNSS/ESC/电池/执行器的全部标准数据类型。
- 固定翼自动着陆已经完成确定性联合仿真，固定翼高保真气动 HIL、Soaring、AutoTune 真机流程，直升机 autorotation 和完整 CCPM 保护逻辑仍未覆盖。
- Rover/Boat 的完整导航、航向控制、船体动力学和速度传感器融合。
- 真实硬件上的扩展参数掉电保存已经使用 FRAM A/B 紧凑日志接入，参数元数据仍需要继续分型和扩展。
- Lua 常用风格 API 已接入受限 Rust/Wasm 沙箱，尚未做到 ArduPilot Lua API 的逐项语义兼容。

因此，v1.1 是“功能继续向 ArduPilot 靠拢”的可验证代码增量，不把尚未实现的设备和控制功能写成已经完成。
