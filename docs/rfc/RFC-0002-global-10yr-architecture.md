# RustPilot 全球十年（2026–2036）飞控顶层架构蓝图

> **编纂基础**：由 Orca 并行编排 **20 位三模型专项架构师军团**（6×Claude Opus 5.5 `high` + 7×Claude Sonnet 5.6 `high` + 7×GPT-6.3-Astra `high`），基于 `D:\GitRepo\rustpilot` `main`（Wave 1+2 合入后，23 个 crate、136 个源文件、71,211 行真实源码）独立只读深挖，共产出 **12,224 行** 源码级专项报告，并经跨模型交叉复核与红队质询综合而成。

---

## 一、核心灵魂问题的一页终极裁决

围绕您提出的所有核心架构问题，20 位三模型架构师形成了高度一致的硬核结论：

| 核心问题 | 三模型共识裁决 | 为什么这样选（面向未来十年全球开发者） |
| :--- | :--- | :--- |
| **1. ArduPilot 前后台（Frontend/Backend）架构要不要借鉴？** | **强烈借鉴「职责切分」，彻底丢弃「C++ 对象图/单例/友元/虚函数/堆分配」** | 前台（`SensorBank<K, N>` + 策略目录）独占多实例管理、DEVID、标定、投票、故障切换、健康、旋转、参数、日志；后台（`drivers/<cat>/<chip>.rs`，**一芯片一文件**）采用 Sans-IO 编解码 + 薄异步 Runner，仅向只写 `SampleSink<T>` 单向推送带时间戳的传感器坐标系 SI 样本。编译期消除双向依赖与锁混乱，SITL 传感器也作为普通 Backend 走同一条 Frontend。 |
| **2. OOP 类的继承与多态要不要？** | **彻底拒绝 C++ 深继承树（`AP_Vehicle`/`Mode`/`AP_Motors`/`AP_Arming`/`AP_HAL`），采用「Rust 零成本五件套」** | ① **机型**：纯组合（`VehicleProfile` + `VehicleServices`）；② **飞行模式**：单文件实现统一 `FlightModeHandler` trait + 宏生成**封闭枚举静态分发**（`mode_set!` / `ActiveMode`），编译期穷尽匹配、无堆、可精确预算 `size_of`；③ **热路径控制/估计/高速传感器**：窄 Trait + 小范围静态泛型/生成枚举（零虚调用、防单态化膨胀）；④ **低速异构外设/插件/脚本边界**：静态固定池 `&mut dyn Trait`；⑤ **安全门禁**：不可 `Copy/Clone` 的 **Typestate 线性能力令牌**。 |
| **3. 如何做到极高内聚、极低耦合、每层一文件仅完成一个功能？** | **L0–L5 六层严格无环依赖 DAG + 工具强制棘轮门禁（`xtask arch-check` + `cargo-deny`）** | Rust 的 `crate` 是编译器强制的可见性防线：L(n) 只能依赖 L(<n)；板卡与 HAL 互不污染；热环用编译期类型化无锁通道（Seqlock/DoubleBuffer/SPSC）替代 72 个板级全局 `static` 与 90 字段上帝快照；强制 **单文件目标 ≤300 行 / 硬上限 600 行、单函数 ≤100 行、`lib.rs/mod.rs` 仅做门面禁止 `pub use *`**。 |
| **4. 如何 100% 保持 ArduPilot 功能与全球生态兼容，又保持内核洁净？** | **防腐兼容适配层（Anti-Corruption Layer, ACL）+ 去中心化参数系统 v2** | 内核永远使用强类型 SI 单位、坐标系泛型（`BodyFrd`/`WorldNed`）、无历史包袱的领域状态机；`rp-ap-compat` 专职在边界做双向翻译（MAVLink v2 / Mission Planner / QGC / `custom_mode` / `DEVID` / DataFlash `.bin` / `.apj` Bootloader）。废除 `CoreParams` 上帝结构体与 735 项无读取的假 PX4 扩展参数，改为各子系统 `#[derive(ParamGroup)]` + FNV-1a-32 键值追加日志。 |
| **5. 未来十年凭什么让全球开发者从 ArduPilot/PX4 迁移到 RustPilot？** | **四大不可替代的组合红利（而非“因为是 Rust”）** | ① **ArduPilot 级全生态开箱兼容 + PX4 级商业友好双许可（MIT/Apache-2.0）**；② **1 天移植一块新板卡**（`board.toml` 声明式清单 + `build.rs` 复用 `stm32-data` 编译期查错生成，把 12,500 行板卡压到 ~150 行 TOML）；③ **可审计安全微核（`#![forbid(unsafe)]` `rp-safety` + Typestate）与 SORA 2.5 / ASTM F3201 / DO-178C 认证降维**；④ **真机/SITL/日志位精确确定性回放**（同一套纯核，任何炸机日志可在宿主机 `cargo test` 逐微秒复现）。 |

---

## 二、当前 `rustpilot` 仓库现状的深度诊断（20 路联合审计实证）

20 位专家全量扫描了 23 个 crate、136 个源文件（71,211 LOC），发现了三类必须正视的现实问题：

### 2.1 结构性耦合与“双份真相”现状
1. **Wave 1+2 公共层尚无板级消费者（待 Wave 3 闭环）**：`crates/rp-runtime`（4,279 行）和 `hal/rp-hal-stm32`（3,630 行）已抽出并全绿测试，但 `boards/cuav-x7plus`（12,549 行，被 root `Cargo.toml` `exclude`）仍自带 9 份重复驱动/协议与 `rt_loop.rs` / `main.rs` 第二套实现，**真机固件、SITL（`EskfCore`）和 `rp-runtime`（`Eskf3Core`）目前跑的是三套不同装配**。
2. **依赖方向倒置（3 处）与 6 条幽灵依赖**：
   - `rp-pal -> rp-bus`（仅为了一个 `TimestampUs`，导致硬件契约反向依赖数据总线）；
   - `rp-control -> rp-vehicles`（把 ArduPilot `custom_mode` 映射带进了纯控制算法核）；
   - `rp-logger -> rp-ap-compat`（日志存储与 MAVFTP 协议缠绕）；
   - `hal/rp-hal-stm32 -> rp-drivers / rp-logger / rp-params` 且内部包含 `CUAV_X7PLUS_H743_LAYOUT` 与写死的 `PA0/PA1/TIM5` 引脚，目前实质仍是 X7+ BSP 而非通用 STM32H7 HAL；
   - `rp-pal` 定义的 8 个 trait 在 HAL 侧几乎零实现（仅 `rp-hal-linux` 实现了 `MonotonicClock`）。
3. **超大文件与上帝对象**：全仓 39 个文件超 600 行（`main.rs` 4,732 行含 1,007 行单函数；`mavlink_gcs.rs` 2,775 行；`rp-params/lib.rs` 2,751 行；`rt_loop.rs` 2,749 行；`modes.rs` 2,134 行；`calibration.rs` 1,864 行）。板级含 72 个全局 `static`；热环频繁按值拷贝 641 B 的 `CoreParams` 与近百字段的 `RtSnapshot`。
4. **文档与代码“宣称差”及开源合规缺口**：`RFC-0001` 宣称的 `wasmi`/`piccolo`/`mavspec`/`nalgebra`/`TopicCell` 均不在 `Cargo.lock`；`board.toml` 不驱动编译且已与 X7+ 源码漂移 6 处；`ExtendedParams<768>` 实为 735 项无任何代码读取的 PX4 参数名；仓库缺 `LICENSE-APACHE`、`.github/workflows`、`deny.toml`、`clippy.toml`；且 **实际飞行小时数为 0**。

### 2.2 军团静态检出的 S0 级实飞致命安全隐患清单（装桨前必须 100% 清零！）

> [!CAUTION]
> 以下 **8 项 S0 级飞控安全缺陷** 均已在当前源码中逐行核实。在任何带桨试飞前（并作为 Wave 3 切换 `boards/cuav-x7plus` 的前置条件），必须全部修复并补齐自动化回归单测！

| 编号 | 缺陷位置 | 致命后果 | 根治方案 |
| :--- | :--- | :--- | :--- |
| **S0-1** | `modes.rs:228-235` | `apply_failsafe_action` 在 500 Hz 每周期无条件调用 `enter_mode_unchecked`，导致 **失控 RTL 每 2ms 重置爬升阶段永远原地悬停**，**失控 Land 每 2ms 清零着陆检测器永远无法自动上锁**！ | 改为**边沿/升级触发**：仅当新失控动作高于当前已生效动作或首次进入时切换目标模式，且允许飞手链路恢复后主动切模式接管。 |
| **S0-2** | `failsafe.rs:243-245` | `action_from_param` 将参数值 `3` 映射为 `DisarmKill`。按 ArduPilot 标准设置 `BATT_FS_LOW_ACT=3`（SmartRTL）或 `FS_EKF_ACTION=3`（Land）会触发 **空中直接停桨坠机**！且 `select()` 首命中即返回，当高优先级项设为 `0`（仅告警）时会**屏蔽后续 RC 失控保护**！ | 按参数独立映射表严格对齐 ArduPilot 语义（禁止任何普通失效保护参数映射到 `DisarmKill`）；多故障源独立去抖并按**动作严重度**合并，严禁 `Action::None` 遮蔽其他源。 |
| **S0-3** | `gcs.rs:685-695`, `main.rs:3137` | **解锁状态仍接受 `PreflightRebootShutdown` 导致空中重启**；`gcs.rs:291` 将 `SetPositionTargetGlobalInt` 误路由成 `request_set_home`；`MissionCount` 上传围栏会清空航线；关键命令未过滤 `target_system`。 | 解锁状态强制拒绝重启（除非带 ArduPilot 魔数强制标志）；修正 `SetPositionTargetGlobalInt` 路由；`MissionCount` 按 `mission_type` 隔离；统一校验 `target_system`。 |
| **S0-4** | `flight_kernel.rs:156`, `flight_kernel.rs:206-212` | `FastLoopKernel::new` 创建 `BootGyroCalibrator::new()` 后**从未调用 `.start_boot_cal(...)`**，接入实机后 `boot_gyro_cal_done` 永远为 `false` 导致无法解锁；`apply_params` 改任意无关参数都会无条件重置 IMU LPF 与陷波滤波器状态；未阻止 ESC 直通期间解锁。 | 在 `new()` 中启动 `boot_gyro_cal.start_boot_cal(f as u32)`；仅当滤波/陷波参数实际变化时重建滤波器；`FastLoopInput` 增加 `esc_passthrough_active` 互斥门禁。 |
| **S0-5** | `rc.rs:19`, `periph/rc.rs` | **急停开关（`RCx_OPTION = 31`）极性与 ArduPilot 相反**（ArduPilot 是 HIGH ≥ 1700μs 触发急停，此处写成 ≤ 1300μs 且未判断 RC failsafe，接收机失控输出低电平将直接空中停桨！）。 | 严格对齐 ArduPilot：`!rc_failsafe && pwm >= 1700` 触发急停。 |
| **S0-6** | `esc_4way.rs` | BLHeli 4-Way 线协议规定 `param_len == 0` 表示 **256 字节**；若按 0 字节解析会导致大包读写帧失步。 | 修正 `wire_len = if raw_len == 0 { 256 } else { raw_len as usize }` 并补齐 256B 帧回归测试。 |
| **S0-7** | `rp-flight-core/src/lib.rs:137` | `SafetyOutputStage<State>` 派生了 `Copy, Clone`，破坏线性所有权——上锁后旧 `Armed` 令牌副本仍可调用 `build_armed_frame`；且 `ActuatorCommand` 字段全 `pub`。 | 移除 `SafetyOutputStage` 的 `Copy, Clone`，收紧 `Armed` 令牌构造可见性。 |
| **S0-8** | `modes.rs`, `failsafe.rs`, `journal.rs` | `Throw` 模式目标高度每拍累加 5m；电池百分比从 `[low, low+3.6]` 推算导致 21.73V 即提前触发严重低电量降落；FRAM 核心槽与扩展槽地址存在潜在重叠缺静态断言；`Eskf3Core` 扩展协方差未参与联合传播、`DelayBuffer` 只写不读、`MultiLaneEskf3` 假冗余。 | 本轮 S0 补丁先修 `Throw`、电池百分比阈值与 FRAM 静态断言；估计器多 Lane 真冗余与延迟融合纳入 Phase B 专项重构。 |

*(注：500 Hz 失控去抖计时器每拍清零的 S0 缺陷已在本轮提交 `1429155` 中修复并加入 500 Hz 回归测试。)*

---

## 三、面向未来十年的六层无环依赖 DAG 与“一文件一职责”规范

### 3.1 L0–L5 六层目标架构图

规则只有一条不可违背的铁律：**L(n) 只能依赖 L(<n)，同层默认零横向依赖；HAL 仅依赖 L0–L1；ArduPilot 兼容协议细节严禁渗入 L0–L3。**

```mermaid
flowchart BT
    subgraph L0["L0 Foundation (no_std, forbid unsafe)"]
        math["rp-math (坐标系/单位/四元数)"]
        dsp["rp-dsp (Biquad/谐波陷波/FFT)"]
    end

    subgraph L1["L1 Contracts (no_std, 稳定契约层)"]
        msg["rp-msg (纯领域消息结构体)"]
        bus["rp-bus (TopicCell/Seqlock/SPSC)"]
        pal["rp-pal (embedded-hal 1.0 + 最小飞控Trait)"]
        pcore["rp-param-core (ParamGroup/键值存储引擎)"]
    end

    subgraph L2["L2 Capabilities (no_std, forbid unsafe, Sans-IO)"]
        drv["rp-drivers (一芯片一文件 Backend)"]
        sen["rp-sensors (SensorBank + 投票/标定 Frontend)"]
        est["rp-estimator (EstimatorFrontend + 单文件融合器)"]
        ctl["rp-control (PID/SO3/INDI + 矩阵控制分配)"]
        guid["rp-guidance (L1/TECS/多旋翼位置环/VTOL过渡)"]
        proto["rp-proto-* (mavlink2 / dronecan / crsf / sbus / ubx / msp)"]
    end

    subgraph L3["L3 Domain (no_std, forbid unsafe)"]
        safe["rp-safety (安全微核: 状态机/输出门/失控/PreArm)"]
        modes["rp-modes (一模式一文件 + mode_set! 宏)"]
        miss["rp-mission (航点/围栏/Rally/地形/避障)"]
        veh["rp-vehicle (VehicleProfile 组合装配)"]
    end

    subgraph L4["L4 System (no_std, forbid unsafe, 零硬件依赖)"]
        rt["rp-runtime (真机/SITL/回放 唯一共用内核)"]
        gcs["rp-gcs (分域命令路由 + 串口端口管理器)"]
        ap["rp-ap-compat (ArduPilot 防腐适配层 ACL)"]
        log["rp-logger (零拷贝 DataFlash + Recorded 回放)"]
        scr["rp-scripting (沙箱脚本 + 租约指令仲裁器)"]
    end

    subgraph L5["L5 Platform & Products (独立部署边界)"]
        hal["hal/rp-hal-{stm32,nxp,rp2350,linux,sim}"]
        board["boards/<name> (board.toml + build.rs + <150行 main.rs)"]
        sitl["apps/rp-sitl (内置6DoF + SIM_JSON Gazebo/Isaac)"]
        tools["tools/{board-gen,param-meta-gen,replay-bench,rp-release,xtask}"]
    end

    L1 --> L0
    L2 --> L1
    L3 --> L2
    L4 --> L3
    hal --> L1
    board --> L4 & hal
    sitl --> L4 & hal
```

### 3.2 “每层一文件仅完成一个功能”硬性工程规范（由 `xtask arch-check` + CI 棘轮强制）
1. **文件体量红线**：单文件目标 **≤300 行**，硬上限 **600 行**（新增文件超限直接 CI 拦截；存量 39 个超限文件纳入棘轮基线只降不升）。
2. **函数体量红线**：单函数硬上限 **100 行**（热环 `step()` 拆分阶段子函数，消除 897 行/1,007 行怪兽函数）。
3. **纯净门面规则**：所有 `lib.rs` / `mod.rs` 只做模块声明与显式重导出，**禁止 `pub use foo::*` 通配导出**，禁止内嵌业务逻辑。
4. **“1 个文件新增 1 项能力”设计准则**：
   - 新增一款传感器驱动：`crates/rp-drivers/src/<cat>/<chip>.rs`（1 文件）+ `board.toml` 1 行；
   - 新增一种传感器融合模型：`crates/rp-estimator/src/fusion/fuse_<sensor>.rs`（1 文件）+ 注册表 1 行；
   - 新增一个飞行模式：`crates/rp-modes/src/modes/<mode>.rs`（1 文件）+ `mode_set!` 清单 1 行；
   - 新增一个子系统参数组：`crates/<subsys>/src/params.rs`（`#[derive(ParamGroup)]`）+ 整机注册 1 行；
   - 新增一块飞控硬件板卡：`boards/<vendor>-<model>/board.toml`（~150 行声明式配置 + <50 行可选钩子）。

---

## 四、关键架构模式裁决矩阵

### 4.1 ArduPilot 前后台（Frontend/Backend）的纯正 Rust 重塑
```text
芯片总线 ──▶ Backend（1 芯片 1 文件，Sans-IO 状态机 next()/complete()）
                 │ Step::Xfer(ReadReg)
                 ▼
            Runner（按总线一份，泛型 embedded-hal-async SpiDevice/I2c，硬件打时戳）
                 │ Stamped<RawSample>（传感器坐标系，不可变，只写 SampleSink）
                 ▼
            SampleQueue（每实例无锁 SPSC；同优先级直调）
                 ▼
            Frontend 目录（SensorBank<K, N> + 旋转/标定/投票/健康/DEVID/参数/日志）
```
- **单向借用强制**：Backend 的签名中**不传入 Frontend 引用**，编译器直接消灭 ArduPilot 式的 `friend` 双向耦合与竞态。
- **零堆静态容量**：实例数组容量 `const N` 与安装旋转、DEVID 全部由 `board.toml` 在编译期生成。

### 4.2 OOP 继承与多态 → Rust 零成本选型决策矩阵

| 子系统 | 推荐 Rust 机制 | 拒绝的做法 | STM32H7 资源与可维护性收益 |
| :--- | :--- | :--- | :--- |
| **机型装配（Copter/Plane/VTOL/Rover/Sub）** | **组合（`VehicleProfile` + `VehicleServices`）** | `AP_Vehicle` 多级继承树 | 共享逻辑零复制，无脆弱基类与 `protected` 隐式耦合 |
| **飞行模式（30+ 模式）** | **单文件 `FlightModeHandler` + 宏生成封闭枚举 `ActiveMode`** | `Box<dyn Mode>` 堆分配链表 | 编译期穷尽安全检查、`size_of` 锁死 ≤32 KiB、支持 feature 裁剪 |
| **内环控制 / 控制分配 / ESKF** | **窄 Trait + 静态具体类型 / 枚举分发** | P1 4kHz 热路径使用 `dyn Trait` | 零虚调用、零堆、可跨函数内联、避免多维泛型爆炸 |
| **高速传感器（IMU/Baro）** | **静态泛型 + `board-gen` 生成枚举** | 运行期 `new` 虚探测表 | 未焊在板子上的驱动完全不进 Flash 链接图 |
| **低速异构外设 / 外部观测 / 脚本插件** | **固定静态池 `&mut dyn Trait`（有上限预算）** | 堆分配动态加载 | 支持第三方扩展与稳定边界，同时保证零堆与可控间接跳转 |
| **安全输出 / 解锁 / DMA / ESC 直通** | **不可 `Copy/Clone` 的 Typestate 线性令牌** | `armed: bool` 四处传参 | 编译期数学保证：无有效 `ArmedToken` 不可能生成推力帧 |

### 4.3 实时数据流（对标 ArduPilot 单例 vs PX4 uORB）
- **摒弃** ArduPilot 全局可写单例、板级 72 个 `static` 与近百字段按值拷贝的 `RtSnapshot`；
- **摒弃** PX4 运行时字符串查找与堆分配的动态 uORB；
- **采用编译期类型化三原语（`rp-bus` v2）**：
  1. **最新状态（Latest-Value）**：无锁 `Seqlock<T>` / `DoubleBuffer<T>`，按领域拆分为紧凑小消息（`AttitudeState`、`NavState`、`SensorHealth`、`ActuatorState`、`RcState`、`PowerState`，单消息 <128 B，借用读写禁整块拷贝）；
  2. **累加/抽样流（Streaming）**：固定容量无锁 `SpscRing<T, N>`（P1→P2 抽样包、原始日志帧）；
  3. **指令/事件（Command/Event）**：经单一 `CommandArbiter` 仲裁的带租约、带超时的 `CommandIntent` 队列（P3/脚本/伴随板永远不能绕过仲裁直接碰执行器）。

### 4.4 去中心化参数系统 v2 & 声明式 `board.toml`
- **参数系统 v2**：
  - 废除 175 字段 `CoreParams` 与 735 项无用 PX4 `ExtendedParams`；
  - 子系统用 `#[derive(ParamGroup)]` 在本地 `params.rs` 定义强类型组（原值按地面站单位存储杜绝 `f32` 往返失真，SI 结构体作为按 `generation` 懒更新的派生视图）；
  - FRAM/Flash 存储改为 **FNV-1a-32 全名哈希键 + 16 B 定长带 CRC 追加日志 + 半区压缩**（仅存非默认值，按组版本迁移，降级保留未知键）；
  - 文档说明文字（目前占 32 KB Flash）彻底剥离出固件，由 `param-meta-gen` 从 Rust doc 注释自动生成 `apm.pdef.xml` 与 QGC JSON。
- **1 天移植新板卡（`board.toml` + `rp-board-gen`）**：
  - `build.rs` 消费 `board.toml` + 复用 Embassy `stm32-data` 芯片数据库，自动求解 DMA 与 PLL 写入 `board.lock`，生成类型安全的普通 `.rs` 与 `memory.x`（不用难调试的 proc-macro）；
  - `rustc` trait 系统兜底引脚复用与独占，`board-gen` 补足 19 条单文件跨领域规则（BDMA/SRAM4、DTCM 禁 DMA、定时器单一角色、USB 48 MHz、MPU 区域、SPI 实际分频、带宽预算），把 ArduPilot 运行时崩溃提前到 `cargo build` 行列号级报错。

### 4.5 分级 MCU 资源与编译速度预算（CI 强制门禁）

| 等级 | 目标芯片 | 应用 Flash 硬上限 | 热态/DTCM 上限 | 建议栈总量 | 编译与体积纪律 |
| :--- | :--- | ---: | ---: | ---: | :--- |
| **Tier-1** | STM32H7 / N6 (2 MiB / 1 MiB) | ≤ 1.70 MiB (X7+ ≤ 1.63 MiB) | ≤ 96 / 128 KiB | 64 KiB | 留 ≥15% Flash / ≥20% RAM 余量 |
| **Tier-2** | STM32F7 / H7-1M / RP2350 | ≤ 820 KiB | ≤ 64 KiB | 48 KiB | Cargo feature 按板裁剪机型与脚本 |
| **Tier-3** | 轻量单机型 | ≤ 400 KiB | ≤ 32 KiB | 32 KiB | 禁 `core::fmt` 进热环，诊断集中 `#[cold] #[inline(never)]` |

---

## 五、三模型有价值的交锋点与最终仲裁

| 争议焦点 | 阵营观点 | 最终仲裁结论 |
| :--- | :--- | :--- |
| **多机型装配：编译期决定 vs 运行时切 `FRAME_CLASS`** | Sonnet (`06`) 与 GPT-6.3 (`19`) 建议编译期锁定载具大类（省 Flash、防空中改型）；现行代码允许运行时改 `FRAME_CLASS` 切换。 | **编译期 Cargo feature 决定载具大类（Tier-1 可启用 `all-vehicles` 便于测试），运行时仅允许在未解锁状态下切换具体机架几何构型（QuadX/Hexa/Octa 等）**。 |
| **机载脚本：自研零堆 VM vs `wasmi` + Lua-to-WASM** | Sonnet (`16`) 建议停扩自研 2,679 行 `vm.rs`，改用 `wasmi` 并用 Lua 编译到 Wasm 兼容 AP 生态；GPT-6.3 (`19`) 警示 `alloc` 与 Flash 体积风险。 | **双轨渐进**：保持 `scripting` feature 隔离与统一带租约 `CommandArbiter`，首飞阶段保留现零堆 `no_std` VM；通过 Flash/RAM/WCET/OOM 四道门禁测试后再平滑升级 `wasmi`。 |
| **ROS 2 / Zenoh-Pico 是否进飞控 MCU 固件？** | Sonnet (`09`, `16`) 明确反对把 Zenoh-Pico 塞进 MCU 固件，主张伴随计算机侧跑 Rust 桥接、MCU 侧保持确定性二进制/MAVLink v2。 | **采纳**：MCU 固件保持极简确定性，ROS 2 / Zenoh / AI VLA 策略通过官方 **Rust Companion Bridge** 以 <5 ms p99 链路接入。 |
| **立即继续大重构 vs 先合入 Wave 3 拿到首飞 10 分钟日志？** | Opus (`18` 红队) 警示“零飞行小时下切忌无休止架构空转”；其余专题提出中长期大拆分。 | **分阶推进，严禁空转**：当前先完成 **S0 安全清零 + Wave 3 板级瘦身（消灭双份代码）**，随即按 Phase B 清单有序落地门禁、单文件模式、`rp-safety`、参数 v2 与 `board.toml` 生成器，并把 **实机 10 分钟悬停 + 位精确回放日志** 设为 v1.0 唯一硬毕业线！ |

---

## 六、分阶段演进路线图（2026–2036）

### 阶段 0：当前立即执行（本周 — Wave 3 闭环与 S0 安全清零）
1. **S0 安全清零补丁**：一次性修复 S0-1 ~ S0-7（失控边沿触发、ArduPilot 失效保护参数语义、解锁禁重启与 `target_system`/围栏隔离、`boot_gyro_cal.start_boot_cal` 与滤波器防误重置、急停开关极性、4-Way 256B `param_len=0`、`SafetyOutputStage` 去 `Copy/Clone`、`Throw` 高度累加修复），全部配主机回归单测。
2. **Wave 3 `boards/cuav-x7plus` 瘦身切换**：删除板级 9 个重复驱动/协议文件，全量切换到 `rp-runtime` + `rp-ap-compat::telemetry` + `rp-hal-stm32`，跑通全量工作区测试 + 双模式 ARM Clippy/Release，消灭“三套实现分叉”。
3. **清理文档宣称差与开源合规**：补齐 `LICENSE-APACHE`、`CONTRIBUTING.md`、`SECURITY.md`，修正 README / `RFC-0001` 真实状态表。

### 阶段 1：架构门禁与核心解耦（1–2 个月 — 达成 v1.0 首飞标准）
1. 上线 `.github/workflows` + `cargo-deny` + `xtask arch-check`（强制 L0–L5 依赖方向、600 行文件棘轮、Flash/DTCM/Stack 体积报告）。
2. 抽出 `#![forbid(unsafe)]` `crates/rp-safety` 安全微核；将 2,134 行 `modes.rs` 拆为 `crates/rp-modes` **一模式一文件** + `mode_set!` 宏分发；将 `rp-bus` 升级为 Seqlock/SPSC 紧凑主题，消除热环大结构体拷贝。
3. 落地 **Parameter System v2**（废除 735 个假 PX4 参数，上线 `#[derive(ParamGroup)]` + FNV-1a-32 键值日志 + 剥离 32 KB 文档串）与 **DataFlash 完整回放链路**。
4. **真机里程碑**：完成 CUAV X7+ 真实 10 分钟 Stabilize / AltHold / Loiter / RTL 试飞，并将真实飞行 `.bin` 日志纳入 `replay-bench` 位精确 CI 回归。

### 阶段 2：全球硬件生态与开发者爆发期（3–12 个月）
1. **通用化 `hal/rp-hal-stm32` + 实装 `rp-board-gen` 生成器**：从 `board.toml` 自动生成初始化 `.rs`、`memory.x` 与 `board.lock`，用 **1 个工作日内完成第二块异厂板卡（如 Pixhawk 6X / Matek H743）移植**作为验收！
2. 完成 **Sensor Frontend/Backend 重构**（`SensorBank<K, N>` + Sans-IO 1 文件驱动）与 **Estimator 真多 Lane 24 态联合协方差 + 延迟缓冲融合**。
3. 发布 `rp-cli` / `cargo xtask`（5 分钟上手 SITL + Gazebo/Isaac Sim `SIM_JSON`）、`rp-release` `.apj` 打包器与 **Web Serial 轻量化刷写/校准工具**，开源上线 mdBook 文档站。

### 阶段 3：行业标准与商业认证平台（1–3 年 → 2036）
1. 多芯片家族实机量产矩阵：STM32H7/H7R/N6 + NXP i.MX RT117x + RP2350 + Linux PREEMPT_RT，同一核心、同一测试矩阵。
2. 面向商业无人机与行业客户推出 **SORA 2.5 + ASTM F3201 证据包** 及 `rp-safety` 微核 **DO-178C / Ferrocene 可追溯认证套件**。
3. 打造全球安全扩展生态：WASM 沙箱应用商店（兼容 Lua 编译客体）+ 官方 ROS 2 / Zenoh 伴随计算机 AI 自主飞行 SDK。

---

## 附录：20 位三模型架构军团完整原始专题报告索引

所有 20 份独立深度专题报告（共 12,224 行，均含精确源码行号证据、Rust 代码骨架、单文件职责表与路线图）原件已归档到仓库外：

| 编号 | 专题 | 负责模型 | 行数 | 报告文件 |
| :---: | :--- | :--- | ---: | :--- |
| 01 | 六层无环依赖 DAG 与单文件单一职责 | Claude Opus 5.5 (`high`) | 836 | `01-layering-dag.md` |
| 02 | 高内聚低耦合实时数据流与 IPC | GPT-6.3-Astra (`high`) | 294 | `02-high-cohesion-low-coupling.md` |
| 03 | 执行器无关实时调度（Embassy/RTIC/Linux-RT） | Claude Sonnet 5.6 (`high`) | 515 | `03-concurrency-rtos-vs-embassy.md` |
| 04 | ArduPilot 前后台（Frontend/Backend）Rust 重塑 | Claude Opus 5.5 (`high`) | 1,261 | `04-frontend-backend-rust.md` |
| 05 | OOP 类继承与多态 vs 零成本 Rust 量化裁决 | GPT-6.3-Astra (`high`) | 276 | `05-oop-inheritance-vs-rust.md` |
| 06 | 多机型与单文件飞行模式插件架构 | Claude Sonnet 5.6 (`high`) | 661 | `06-vehicle-mode-plugin-design.md` |
| 07 | ArduPilot 4.6 功能对等与防腐适配层 | GPT-6.3-Astra (`high`) | 341 | `07-ardupilot-parity-gap.md` |
| 08 | 去中心化类型安全参数系统 v2（1000+ 参数） | Claude Opus 5.5 (`high`) | 1,439 | `08-param-system-v2.md` |
| 09 | 多协议通信（MAVLink2/DroneCAN/CRSF/ROS 2） | Claude Sonnet 5.6 (`high`) | 694 | `09-comms-mavlink-dronecan-ros2.md` |
| 10 | 多通道可插拔状态估计器（EKF3 + VIO） | Claude Opus 5.5 (`high`) | 1,021 | `10-estimator-ekf-modularity.md` |
| 11 | 控制回路、控制分配与执行器输出后端 | GPT-6.3-Astra (`high`) | 274 | `11-control-allocator-motors.md` |
| 12 | 安全关键架构、故障隔离与适航认证 | Claude Sonnet 5.6 (`high`) | 596 | `12-safety-certification-assurance.md` |
| 13 | 跨 MCU / 跨 OS 硬件抽象层战略 | GPT-6.3-Astra (`high`) | 267 | `13-hal-multi-mcu-portability.md` |
| 14 | 声明式 `board.toml` 与 1 天移植新板卡 | Claude Opus 5.5 (`high`) | 1,027 | `14-declarative-board-manifest.md` |
| 15 | 零拷贝飞行黑匣子与位精确确定性回放 | Claude Sonnet 5.6 (`high`) | 471 | `15-logging-replay-diagnostics.md` |
| 16 | 安全运行时扩展（WASM/Lua + 机载 AI SDK） | Claude Sonnet 5.6 (`high`) | 580 | `16-scripting-wasm-ai-extensibility.md` |
| 17 | 世界级仿真（SITL/HITL/Renode/Gazebo）与 DX | GPT-6.3-Astra (`high`) | 353 | `17-sim-sitl-hitl-ci-dx.md` |
| 18 | 2026–2036 全球市场战略、治理与无情红队审视 | Claude Opus 5.5 (`high`) | 486 | `18-global-10yr-strategy-redteam.md` |
| 19 | STM32H7/F7/RP2350 Flash/RAM/DTCM 与编译预算 | GPT-6.3-Astra (`high`) | 282 | `19-flash-ram-compile-budget.md` |
| 20 | 全球 OEM 接入、`.apj` 打包与现代 Web 配置生态 | Claude Sonnet 5.6 (`high`) | 550 | `20-global-tooling-oem-gcs.md` |

---

## 实施进度总账（Waves 1–10 Implementation Ledger）

> 记录日期：2027-01-01。基线：`c7d0df9`。
> 上面的蓝图保留原文，其中的行号、行数和文件名描述的是编写时的代码。现状以本节为准。

状态含义：**完成** = 实现、有测试，且固件或工具链在用。**仅库** = 实现、有测试，固件不调用。**部分** = 只做了一部分。**未做** = 没有实现。实飞记录为 0 小时。

### 阶段 0：S0 安全清零与 Wave 3

| 项目 | 状态 | 模块与证据 |
| :--- | :---: | :--- |
| S0-1 失控动作边沿触发 | 完成 | `FlightModeManager::apply_failsafe_action`（`rp-flight-core/src/modes/mod.rs`） |
| S0-2 失效保护参数不映射到 `DisarmKill` | 完成 | `rp-flight-core/src/failsafe.rs`，测试 `param_value_3_maps_safely_never_disarm_kill` |
| S0-3 解锁拒绝重启、`target_system`、任务类型隔离 | 完成 | `rp-runtime/src/gcs/{commands,offboard,mission}.rs` |
| S0-4 开机陀螺校准、ESC 直通互斥、滤波器按变化重建 | 完成 | `rp-runtime/src/flight_kernel/{fast_loop,fast_arm,kernel_params}.rs` |
| S0-5 急停开关极性 | 完成 | `rp-runtime/src/rc.rs` |
| S0-6 4-Way 256 字节帧 | 完成 | `rp-runtime/src/esc_4way/fourway.rs` |
| S0-7 `SafetyOutputStage` 去掉 `Copy/Clone` | 完成 | `rp-flight-core/src/lib.rs` |
| S0-8 Throw 高度累加、FRAM 静态断言 | 完成 | `modes/advanced.rs`、`journal/mod.rs` |
| S0-8 电池百分比阈值 | 完成 | `battery_voltage_range`，0% 对应 `BATT_CRT_VOLT`（Wave 10.2）；CAN 电池路径的百分比仍未计算 |
| `boards/cuav-x7plus` 切换到 `rp-runtime` 和 HAL | 完成 | Wave 3（`ed3d844`、`e4fbaa6`、`09402cd`），Wave 7.1 修复接线回归 |

清单外的缺陷“无 GPS 定位时手动模式解锁约 0.5 s 后被切到 `Land`”已在 Wave 10.2 修复并有单元测试，待台架验证。其余修复和尚存缺口见 [上飞准备](../cuav-x7plus-quad-flight-readiness.md)。

### 阶段 1：架构门禁与解耦

| 项目 | 状态 | 模块与证据 |
| :--- | :---: | :--- |
| 分层与行数门禁 | 完成 | `tools/arch-guard`：523 个 Rust 文件，`legacy LOC ratchets: 0`（Wave 4–7） |
| CI、`cargo xtask`、固件预算门禁 | 完成 | `.github/workflows/ci.yml`、`tools/xtask`（Wave 4B、10.1） |
| `cargo-deny` | 部分 | 有 `deny.toml`，CI 没有运行它 |
| 层级债务清零 | 部分 | 剩 `rp-hal-stm32 -> rp-logger` 一条 |
| 单函数 ≤100 行、禁止 `pub use *` | 部分 | 没有工具检查，仍有通配导出 |
| `rp-safety` 独立安全微核 | 未做 | 安全状态机仍在 `rp-flight-core` |
| 模式拆分 | 部分 | 按文件拆进 `rp-flight-core/src/modes/`；没有 `rp-modes` crate 和 `mode_set!` |
| `rp-bus` 紧凑主题 | 仅库 | `TopicCell`、`DoubleBuffer`、`SpscQueue`（Wave 8.3） |
| 参数系统 v2 | 仅库 | `V2Journal`（`RPP2`）、`detect_foreign_nv_layout`（Wave 8.6）；固件用 `RPP1` |
| 参数分组热更新 | 完成 | `ParamGroupId`/`ParamGenerations`，X7+ P1/P2 使用 `apply_params_with_generations`（Wave 10.2） |
| 废除 735 项扩展参数 | 未做 | 保留用于 Mission Planner 参数编号连续，飞行算法不读 |
| DataFlash 回放链路 | 部分 | `ISBH`/`ISBD`/`RPKI`/`RPKO` 与 `replay-bench --eskf3`（Wave 9.2）；固件不写这些记录 |
| 真机 10 分钟试飞与日志回归 | **未做** | 实飞 0 小时 |

### 阶段 2：硬件生态与开发者工具

| 项目 | 状态 | 模块与证据 |
| :--- | :---: | :--- |
| `board.toml` → `build.rs` → `board_gen.rs` + `memory.x` | 完成 | `tools/board-gen`，12 条规则（Wave 8.4）；没有 `board.lock` 和自动 DMA/PLL 求解 |
| 通用化 `hal/rp-hal-stm32` | 部分 | 多个驱动仍写死 X7+ 引脚 |
| 第二块异厂板卡 | 部分 | `boards/stm32-pixhawk6x` 启动固件 279 行（Wave 9.5），不驱动传感器和输出，无实板记录 |
| 24 态联合协方差、延迟缓冲、真多通道 | 完成 | `Eskf3Core`、`DelayBuffer`、`OutputPredictor`、`MultiLaneEskf3<3>`、`EkfLanes`（Wave 8.1、9.1） |
| `SensorBank<K, N>` + Sans-IO 前后端 | 未做 | |
| 矩阵控制分配与失效重构 | 部分 | `MatrixAllocator<N>`（Wave 8.2、9.1）；固件没有上报电机反馈 |
| `ServoFunctionMap`、`SerialPortManager` | 仅库 | Wave 8.2、8.5 |
| MAVLink v2 签名 | 部分 | `MavlinkSigner`、`dispatch_inbound_frame`、`verify_frame_rolling`，X7+ 已接线（Wave 10.2）；默认关闭，无 `SETUP_SIGNING` 和密钥持久化 |
| 控制权仲裁与租约 | 完成 | `ControlAuthorityArbiter`，X7+ 模式与 Guided 目标按四种来源仲裁（Wave 10.2）；待台架验证 |
| 故障注入 SITL | 完成 | `rp-sim/src/scenarios/` 六个场景（Wave 9.4）；不经过整套 `rp-runtime` |
| `SIM_JSON` 对接 | 完成 | `rustpilot-sitl` |
| `.apj` 打包 | 完成 | `cargo xtask release-apj`（Wave 10.1）；没有经 Bootloader 上传验证 |
| Web Serial 刷写工具、mdBook 文档站 | 未做 | |

### 剩余事项（Phase B / C / D）

按建议顺序排列。这里的分期是本总账的归类，原蓝图用“阶段 0–3”。

**Phase B：首飞之前**

1. 用当前固件重做无桨台架和 Renode 联合仿真。
2. 评审两项飞行中处置行为：地面站不能接管飞手的手动模式；失控保护锁存到上锁为止。
3. 修 CAN 电池路径的剩余电量百分比。
4. 接上 X7+ 的电机反馈、地面站失联和撞机输入。
5. 首次写 FRAM 前做 `detect_foreign_nv_layout` 检查。
6. 系留悬停，取得第一批实飞小时和真机日志，纳入 `replay-bench` 回归。

**Phase C：功能落到固件**

1. 清掉 `rp-hal-stm32 -> rp-logger` 这条债务。
2. 修 `V2Journal` 和 `ServoFunctionMap` 的已知缺陷后接入固件；补 `SETUP_SIGNING` 和密钥持久化；启用 `SerialPortManager` 和高速记录。
3. HAL 引脚参数化；Pixhawk 6X 补齐 IMU、气压、GPS、输出（含 IOMCU）、存储和安全开关。
4. 故障注入场景改为驱动整套 `FastLoopKernel` + `SlowLoopKernel`。

**Phase D：生态与认证**

1. 评估 `wasmi`（Flash、RAM、WCET、OOM 四道门禁），通过后替换自研 VM。
2. 更多 MCU 家族实机（H7R/N6、i.MX RT117x、RP2350、Linux PREEMPT_RT）。
3. `rp-safety` 微核、SORA 2.5 / ASTM F3201 证据包。

