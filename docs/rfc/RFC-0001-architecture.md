# RFC-0001：RustPilot 下一代跨平台全机型飞控系统架构设计规范

> **文档状态**：Final v1.0（已定稿，进入 Phase 1 工程落地）  
> **项目名称 / 许可证**：`RustPilot`（Crate 前缀 `rp-*`，默认 `MIT OR Apache-2.0` 双许可）  
> **硬件基线**：STM32 系列（首批 `STM32H743 / STM32H753`）、自研 NXP i.MX RT 系列（首批 `i.MX RT1062` + 双核 `i.MX RT1176`）、GD32 系列（首批 `GD32H757`）、Linux/PC SITL  
> **机型范围**：全机型覆盖（验证顺序：多旋翼 + 倾转/自定义分配构型 → 固定翼/VTOL → 直升机/车/船/水下/跟踪器）  
> **生态基线**：深度兼容 ArduPilot 4.5+ 外部协议（MAVLink v2 / DroneCAN / MAVFTP / DataFlash `.bin`）与参数命名体系；**机载脚本采用 100% 纯 Rust 沙箱方案（全仓零 C 代码）**  
> **构建与测试环境**：标准 Rust Cargo Workspace（支持 Linux / Windows / macOS 本地构建、确定性倍速 SITL 与 `thumbv7em-none-eabihf` 交叉编译）

---

## 1. 背景、设计目标与架构铁律

### 1.1 立项背景
ArduPilot 是目前功能最完备的开源飞控生态，拥有十余年实战打磨的估计/控制边界逻辑和庞大的地面站、外设与脚本生态。然而其底层 C++ 工程长期背负沉重历史债务：全局单例隐式强耦合、不同机型深层继承导致的大量代码重复、对 1MB Flash 老旧芯片的宏开关妥协、难以静态消除的中断/线程数据竞争，以及真机与仿真依靠 `#ifdef` 割裂拼凑的测试困境。

本项目的目标**不是**将 ArduPilot 的 C++ 代码逐行翻译成 Rust，而是遵循 **“对外兼容生态，对内重构内核（Outer Compatibility, Inner Purity）”** 的核心战略：
* **对外**：无缝承接 Mission Planner / QGroundControl / DroneCAN 外设 / DataFlash 日志工具链 / 参数调参习惯与 Lua 脚本生态；
* **对内**：充分利用 Rust 的所有权、零成本抽象、类型状态机和 `no_std` 生态，从第一性原理构建一套确定性更强、安全性更高、更适配自研高端芯片（如 i.MX RT1170、GD32H7）与非常规构型飞行器的新一代飞控底座。

### 1.2 七条架构铁律（Architecture Invariants）

> [!IMPORTANT]
> 以下七条为本项目的不可妥协红线，所有后续模块设计、代码评审（PR Review）与 CI 门禁必须强制校验。

1. **Sans-I/O 确定性飞控核**：所有状态估计、控制律、控制分配、制导、飞行模式、Failsafe 与任务逻辑位于纯 `#![no_std]` 核心库中，**零硬件依赖、零 OS 依赖、零墙钟依赖**，同一份二进制算法逻辑同时运行于 MCU 真机、Linux 机载端与 PC 倍速锁步仿真。
2. **硬实时热路径零不确定性**：控制环与估计环（Priority 1~3）**绝对禁止**动态堆内存分配（`no-alloc`）、禁止阻塞互斥锁、禁止 `core::fmt` 格式化、禁止递归、禁止隐式 `panic!`（通过编译期与链接期检查强制验证）。
3. **100% 纯 Rust 与类型安全内存防线**：全仓零 C 代码依赖（包括机载脚本沙箱），所有算法核心 Crate 与脚本沙箱层默认启用 `#![forbid(unsafe_code)]`；Cortex-M7 平台的 D-Cache 与 DMA 一致性通过专用 `DmaBuf<N>` 类型与 MPU Non-Cacheable 分区强制保障。
4. **编译期物理量与安全状态门禁**：通过零成本 Newtype 区分坐标系（FRD/NED/ENU）与物理单位（SI 国际单位），通过 Type-State 模式隔离 `Disarmed` 与 `Armed` 执行器权限，从编译期杜绝坐标系混算与未解锁误输出。
5. **外兼内净的 ArduPilot 兼容边界**：内核一律使用干净的 SI 单位与强类型结构体；ArduPilot 兼容参数名、历史单位换算（如 `cm/s`、`cdeg`）与 `custom_mode` 映射全部收敛在独立的兼容层并由过程宏自动生成；机载脚本全面采用纯 Rust 燃料受控安全沙箱，不背负旧 C-Lua 历史包袱。
6. **单核抢占与双核物理隔离同构**：实时调度抽象同时支持单核 MCU（高优中断抢占 + 低优异步执行器）与异构双核 MCU（如 RT1176 M7+M4、STM32H745/755），上层业务无感知切换。
7. **测试驱动可靠性**：确定性倍速 SITL 与 **ArduPilot 真机 `.bin` 日志直灌回放** 在项目第一阶段即作为一等公民建立，任何估计器与控制器的合入必须通过自动化回归基准。

### 1.3 明确的非目标（Non-Goals）
* **不支持 8-bit 芯片与老旧资源受限芯片**（如 STM32F1/F3 及 1MB Flash 的 STM32F405/F427），拒绝为了省几十 KB Flash 而引入满屏编译宏。
* **不重复造地面站轮子**：优先 100% 对接 QGroundControl、Mission Planner、MAVProxy、Foxglove Studio 与 PlotJuggler。
* **不盲目复用 STM32 HAL 强跑 GD32**：GD32 系列独立维护基于官方 SVD 的专属核心驱动，消除隐蔽的时钟、Flash 与外设寄存器差异隐患。

---

## 2. 系统总体分层与数据流架构

系统自底向上划分为 **五个逻辑层级**，依赖方向严格单向向下，严禁逆向依赖与循环引用：

```mermaid
flowchart TB
    subgraph L5["Layer 5: 外部生态与扩展接口层 (rp-ap-compat / rp-scripting / rp-protocols)"]
        MAV["MAVLink v2 + MAVFTP"]
        DCAN["DroneCAN / VESC CAN / CRSF / UBX"]
        LUA["纯 Rust 脚本沙箱 (wasmi / piccolo)"]
        LOG["DataFlash .bin 黑匣子落盘"]
    end

    subgraph L4["Layer 4: 全机型装配与模式层 (rp-vehicles / rp-flight-core)"]
        VEH["机型装配 Profile (Copter/Heli/Plane/VTOL/Rover/Sub/Tracker)"]
        FSM["模式状态机 + PreArm 门禁 + Failsafe 仲裁 + Mission 引擎"]
    end

    subgraph L3["Layer 3: Sans-I/O 确定性算法核 (rp-estimator / rp-control / rp-math)"]
        EST["多通道 24 态延迟补偿 ESKF + 故障隔离"]
        GUI["制导域 (Hover / L1+TECS / Surface / VTOL Transition)"]
        CTL["内环控制器插槽 (PID / INDI / ESO / DOB)"]
        ALC["广义控制分配器 (矩阵 / 饱和重分配 / 实时 QP)"]
    end

    subgraph L2["Layer 2: 静态总线、参数与混合实时调度层 (rp-bus / rp-params / rp-drivers)"]
        BUS["静态强类型数据总线 (TopicCell / SPSC / TripleBuffer)"]
        PRM["双层参数系统 (SI 内核 + ArduPilot 兼容映射)"]
        DRV["纯外设驱动与前端滤波 (IMU/Baro/Mag/动态陷波)"]
    end

    subgraph L1["Layer 1: 跨平台硬件抽象与板级层 (rp-pal / hal / boards)"]
        PAL["飞控硬件契约 (rp-pal) + board.toml 编译期校验"]
        STM["rp-hal-stm32 (H743/H753/F7/H5)"]
        IMX["rp-hal-imxrt (RT1062 / 双核 RT1176)"]
        GD["rp-hal-gd32 (GD32H757/F4/E5)"]
        SIM["rp-hal-linux / rp-sim (确定性锁步 SITL)"]
    end

    L5 --> L4
    L5 --> L2
    L4 --> L3
    L4 --> L2
    L3 --> L2
    L2 --> PAL
    PAL --> STM
    PAL --> IMX
    PAL --> GD
    PAL --> SIM
```

### 2.1 强类型坐标系与物理单位模型（`rp-math`）
为彻底消除坐标系混淆与单位换算错误，`rp-math` 以零运行时开销的泛型标记类型（`PhantomData`）封装所有空间向量、旋转与物理量：

```rust
#![no_std]
use core::marker::PhantomData;

/// 坐标系标记（零尺寸类型 ZST）
pub struct BodyFrd;   // 机体坐标系：前-右-下
pub struct WorldNed;  // 导航坐标系：北-东-地
pub struct WorldEnu;  // 外部视觉/ROS 坐标系：东-北-天
pub struct WindFrame; // 固定翼气流坐标系

/// 物理量纲标记（SI 国际单位制）
pub struct Meters;
pub struct Mps;
pub struct Mps2;
pub struct RadPerSec;
pub struct Newtons;
pub struct NewtonMeters;

/// 强类型三维向量：内存布局等价于 [f32; 3]
#[repr(transparent)]
#[derive(Copy, Clone, Debug)]
pub struct Vec3<Frame, Unit> {
    pub raw: nalgebra::Vector3<f32>,
    _marker: PhantomData<(Frame, Unit)>,
}

/// 强类型旋转四元数：表达从 From 坐标系到 To 坐标系的变换
#[repr(transparent)]
#[derive(Copy, Clone, Debug)]
pub struct Quat<From, To> {
    pub raw: nalgebra::UnitQuaternion<f32>,
    _marker: PhantomData<(From, To)>,
}

/// 只有同坐标系、同量纲的向量才能相加；跨坐标系必须显式旋转变换
impl<From, To, Unit> Quat<From, To> {
    #[inline(always)]
    pub fn transform(&self, v: Vec3<From, Unit>) -> Vec3<To, Unit> {
        Vec3 {
            raw: self.raw.transform_vector(&v.raw),
            _marker: PhantomData,
        }
    }
}
```

* **精度分层原则**：角速率、姿态滤波、内环控制与分配采用 `f32`（充分利用 Cortex-M7 单周期单精度 FPU）；全局经纬度（`LatLon` 采用 `i32` 1e-7 度或 `f64`）、ESKF 协方差矩阵关键累积量与大地坐标系转换按需使用 `f64`（Cortex-M7 具备硬件双精度 FPU）。

---

## 3. 实时执行模型与内存布局规范

### 3.1 五级优先级执行域与时间预算（WCET Budget）
飞控最核心的可靠性指标不是平均吞吐，而是**最坏情况执行时间（WCET）与控制环抖动（Jitter）的可证明上界**。系统严格划分为五个优先级域：

| 优先级域 | 执行机制 | 运行频率 | 核心职责 | WCET 预算 | 允许行为限制 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **P0：硬安全域** | NMI / 最高 NVIC | 事件触发 | 硬件急停、电压跌落 BOD、硬件看门狗、Fault 故障转储 | < 5 μs | 仅读/写安全寄存器 |
| **P1：高频传感域** | 硬件中断（DMA 完成 / DRDY） | 2 kHz ~ 8 kHz | IMU SPI DMA 采数、硬件打标、标定、动态谐波陷波、圆锥/划桨增量积分（Δv, Δθ） | < 40 μs | 零堆、零锁、零日志格式化 |
| **P2：核心控制域** | 抢占式高优中断执行器 | 500 Hz ~ 2 kHz | 姿态/角速率内环、广义控制分配、饱和保护、DShot/PWM/舵机硬件触发 | < 120 μs | 零堆、零锁、抖动 < 25 μs |
| **P3：估计与制导域** | 中优中断执行器 | 100 Hz ~ 400 Hz | 多通道 24 态 ESKF、位置/L1/TECS/过渡外环、模式状态机、Failsafe 仲裁 | < 800 μs | 零堆、零锁、禁止等待外部 I/O |
| **P4：异步 I/O 与脚本域** | Embassy 协作式 Async Executor | 事件驱动 / 1~100 Hz | MAVLink 路由、MAVFTP、DroneCAN、GPS/光流/雷达、RC 解析、参数持久化、SD 卡日志落盘、纯 Rust 脚本沙箱 | 软实时 | 禁止阻塞 P1~P3；脚本限静态池与 Fuel |

### 3.2 单核与异构双核的统一部署拓扑

针对 STM32H743/753 / GD32H757 / RT1062（单核）与 i.MX RT1176 / STM32H745/755（异构双核 M7+M4），采用完全一致的通信契约，仅在编译期选择部署模式：

```mermaid
flowchart LR
    subgraph SINGLE["单核拓扑 (STM32H743/753 / GD32H757 / RT1062)"]
        S_RT["P1~P3 硬实时层 (NVIC 硬件抢占)"]
        S_BUF["无锁 SPSC + TripleBuffer (DTCM/SRAM)"]
        S_IO["P4 异步层 (Embassy Thread-Mode + 纯 Rust 脚本沙箱)"]
        S_RT <--> S_BUF <--> S_IO
    end

    subgraph DUAL["异构双核拓扑 (i.MX RT1176 / STM32H745)"]
        D_M7["Core 0: Cortex-M7 (ITCM/DTCM 独占 P1~P3 硬实时环)"]
        D_IPC["共享 Non-Cacheable OCRAM 无锁环形队列 + 硬件邮箱中断"]
        D_M4["Core 1: Cortex-M4 (独占 P4: MAVLink/DroneCAN/SD 日志/脚本沙箱)"]
        D_M7 <--> D_IPC <--> D_M4
    end
```

### 3.3 三平台内存分区与 D-Cache 一致性规范

Cortex-M7（STM32H7、i.MX RT1062/1176、GD32H757）均带有 L1 I-Cache 与 D-Cache，**DMA 与 D-Cache 一致性踩坑是飞控偶发传感器乱码和 HardFault 的头号元凶**。本架构制定统一内存分区规则：

| 内存段 | 硬件物理区 | 缓存/MPU 属性 | 强制放置对象 |
| :--- | :--- | :--- | :--- |
| `.itcm_hot` | ITCM（零等待指令 RAM） | 无需 Cache | P0/P1/P2 中断向量表、IMU 滤波、内环控制、ESKF 热点函数（**i.MX RT XIP 必做**） |
| `.dtcm_rt` | DTCM（零等待数据 RAM） | 无需 Cache，DMA 不可直接访问（视芯片而定） | 硬实时任务栈、ESKF 状态矩阵、控制器状态、静态 TopicCell |
| `.dma_nocache` | AXI SRAM / SRAM3 / OCRAM 划定子区 | **MPU 强制 Non-Cacheable & Shareable**（满足 2^n 对齐） | 所有 SPI/UART/I2C/SDMMC/CAN/DShot 的 `DmaBuf<N>`、双核共享 IPC 队列 |
| `.sram_bulk` | 主 AXI SRAM / OCRAM | Write-Back Cacheable | 高频日志双缓冲（64~256 KB）、MAVLink 路由缓存、航点表 |
| `.script_arena` | 独立静态 RAM 区块 | Write-Back Cacheable（可选 MPU 隔离） | 纯 Rust 脚本沙箱专属静态内存池（128 KB ~ 2 MB，按芯片配置） |
| `.flash_xip` | 内部 Flash / RT 外部 FlexSPI NOR | Read-Only, I-Cache 加速 | 固件主体、参数元数据表、默认配置、低频初始化与协议代码 |

* **类型级防呆设计**：`rp-pal` 中所有 DMA 接口只接受 `&'static mut DmaBuf<N>`（由宏 `dma_buf!(NAME, 512)` 自动放置到 `#[link_section = ".dma_nocache"]` 并强制 32 字节对齐），从编译期消灭“把 DTCM/栈上 Cacheable 缓冲传给 DMA”的隐患。

---

## 4. 跨平台硬件抽象（`rp-pal`）与声明式板级系统（`board.toml`）

### 4.1 三大家族底层实现策略
1. **STM32（`rp-hal-stm32`）**：
   * 覆盖 STM32H743/753/757/745/755、STM32F765、STM32H5 等主流 Pixhawk / 开源飞控芯片。
   * 底层基于 `embassy-stm32`，在其之上补齐飞控特化能力：带硬件时间戳的零拷贝 SPI-DMA 事务、定时器 Burst-DMA 双向 DShot（含 GCR 解码）、多通道独立刷新率 PWM、SDMMC 4-bit 高速防卡顿异步块写入。
2. **自研 NXP i.MX RT（`rp-hal-imxrt`）**：
   * 覆盖 RT1062（600MHz 单核）与 RT1170/1176（1GHz M7 + 400MHz M4 双核）。
   * 底层复用 `imxrt-ral` / `embassy-imxrt`，重点自控四块工业硬核逻辑：
     * FlexSPI 启动头（FCB / IVT / BootData）与外部 NOR Flash 适配；
     * 上电早期（Reset Handler 前）动态重配 **FlexRAM（GPR16/GPR17）**，将 512KB TCM 合理分配给 ITCM/DTCM；
     * FlexPWM / QuadTimer 硬件实现高精度 PWM 与双向 DShot；
     * RT1170 异构双核启动引导（M7 拉起 M4）与 MU（Messaging Unit）无锁 IPC。
3. **GD32（`rp-hal-gd32`）**：
   * 首批锁定 **`GD32H757`**（600MHz Cortex-M7、最高 3840KB Flash、1MB SRAM 含可配 ITCM/DTCM、3×CAN-FD、2×OSPI、6×SPI、8×UART、SDIO），后续可扩展至 GD32F4/E5。
   * **完全自主可控策略**：由兆易创新官方 SVD 经 `chiptool`/`svd2rust` 生成精准 PAC，**自主实现飞控必需的 9 个核心外设驱动**（RCU 时钟树、GPIO/AF、DMA/DMAMUX、SPI、USART、I2C、TIMER/PWM/DShot、CAN/CANFD、SDIO），以及 MPU/Cache 与 Flash/FMC 擦写驱动。
   * 优势：不等待社区不成熟的通用 HAL，代码量精简（约 5,000~8,000 行核心代码），性能、DMA 通道与异常恢复行为 100% 可控。

### 4.2 `rp-pal` 核心契约定义示例

```rust
#![no_std]

/// 带硬件微秒级时间戳的高速 IMU SPI 总线契约
pub trait ImuSpiBus {
    type Error;
    /// 等待 DRDY 边沿后启动 DMA 突发读取，返回采样瞬间硬件时间戳
    fn transfer_imu_dma(
        &mut self,
        tx: &[u8],
        rx: &mut [u8],
    ) -> Result<TimestampUs, Self::Error>;
}

/// 统一执行器硬件输出组（按定时器分组支持不同协议）
pub enum OutputProtocol {
    Pwm { freq_hz: u16 },
    OneShot125,
    DShot300 { bidirectional: bool },
    DShot600 { bidirectional: bool },
}

pub trait ActuatorHardware {
    type Error;
    fn configure_group(&mut self, group_id: u8, proto: OutputProtocol) -> Result<(), Self::Error>;
    /// 仅接受经过 Arming Type-State 校验后的标准化输出帧
    fn write_frame(&mut self, outputs: &[u16; 16]) -> Result<(), Self::Error>;
    /// 读取双向 DShot 回传 eRPM（无回传返回 None）
    fn read_erpm(&mut self, channel: usize) -> Option<u32>;
}

/// CAN / CAN-FD 总线契约（服务 DroneCAN 与 VESC CAN）
pub trait CanFdBus {
    type Error;
    fn try_send(&mut self, frame: &CanFrame) -> Result<(), Self::Error>;
    fn try_recv(&mut self) -> Option<CanFrame>;
}

/// 掉电安全参数非易失存储契约（支持 FRAM 与内部 Flash 双区）
pub trait ParamNvStore {
    type Error;
    fn capacity_bytes(&self) -> usize;
    fn read(&mut self, offset: usize, buf: &mut [u8]) -> Result<(), Self::Error>;
    fn write_sector(&mut self, offset: usize, data: &[u8]) -> Result<(), Self::Error>;
    fn erase_sector(&mut self, offset: usize) -> Result<(), Self::Error>;
}
```

### 4.3 声明式板级描述文件（`board.toml`）与编译期校验
每个硬件板卡只需在 `boards/<board-name>/board.toml` 中声明资源拓扑，由 `tools/board-gen` 在 `build.rs` 阶段自动校验并生成零开销初始化代码：

```toml
[board]
name = "custom-rt1170-fc-v1"
arch = "imxrt1176"
topology = "dual-core"          # single-core | dual-core
hse_hz = 24_000_000

[memory]
itcm_kb = 256
dtcm_kb = 256
dma_nocache_kb = 64
script_arena_kb = 512

[clocks]
m7_core_hz = 996_000_000
m4_core_hz = 400_000_000

[[imu]]
id = 0
driver = "icm42688p"
bus = "LPSPI1"
cs_pin = "GPIO_AD_29"
drdy_pin = "GPIO_AD_30"
dma_tx = "DMA0_CH0"
dma_rx = "DMA0_CH1"
rotation = "ROTATION_YAW_90"
sample_rate_hz = 4000

[[imu]]
id = 1
driver = "bmi088"
bus = "LPSPI2"
cs_accel_pin = "GPIO_AD_18"
cs_gyro_pin = "GPIO_AD_19"
dma_tx = "DMA0_CH2"
dma_rx = "DMA0_CH3"
rotation = "ROTATION_NONE"

[[uart]]
ap_serial_index = 0             # 映射 ArduPilot SERIAL0 (USB/Console)
periph = "USB_OTG1"
default_protocol = "mavlink2"

[[uart]]
ap_serial_index = 1             # 映射 ArduPilot SERIAL1 (TELEM1)
periph = "LPUART1"
tx_pin = "GPIO_AD_24"
rx_pin = "GPIO_AD_25"
dma_tx = "DMA0_CH4"
dma_rx = "DMA0_CH5"
default_protocol = "mavlink2"
default_baud = 921600

[[can]]
index = 0
periph = "FLEXCAN3"
tx_pin = "GPIO_LPSR_00"
rx_pin = "GPIO_LPSR_01"
fd_capable = true

[[pwm_group]]
group = 0
timer = "FLEXPWM1"
channels = [1, 2, 3, 4]         # 对应 SERVO1..SERVO4
pins = ["GPIO_AD_00", "GPIO_AD_01", "GPIO_AD_02", "GPIO_AD_03"]
dshot_capable = true

[storage]
param_backend = { type = "fram_spi", bus = "LPSPI3", cs_pin = "GPIO_AD_12", size_kb = 32 }
log_backend   = { type = "sdmmc", periph = "USDHC1", bus_width = 4 }
```

**`board-gen` 编译期自动防错检查项**：
1. 同一物理引脚是否被多个外设重复占用；
2. 同一芯片 DMA 通道/Stream 是否冲突；
3. 同一 PWM 定时器组内是否错误混用了不兼容的协议或刷新率；
4. Non-Cacheable MPU 区域大小与基址是否满足 ARMv7-M 2^N 自然对齐约束；
5. `ap_serial_index`、`SERVO` 通道编号与 ArduPilot 映射表是否存在跳号或越界。

---

## 5. 静态强类型内部总线与时间同步（`rp-bus`）

借鉴 PX4 uORB 的发布-订阅解耦优势，去除动态字符串 Topic 与运行时堆分配，构建 **编译期零开销静态总线**：

* **两类核心通道**：
  1. **`TopicCell<T>`（最新状态快照，Triple-Buffer / SeqLock）**：单生产者、任意多消费者，零阻塞读取最新一帧强类型数据（如 `VehicleAttitude`、`LocalPosition`、`ImuFiltered`、`BatteryStatus`）。
  2. **`EventRing<T, N>`（保序事件队列，无锁 SPSC/MPSC）**：用于不可丢失的离散消息（如 `CommandRequest`、`ModeSwitchEvent`、`GnssRawPacket`、`LogRecord`）。
* **统一时间基准与延迟追踪**：
  * 所有传感器消息携带两个时间戳：`sample_time_us`（硬件采集/事件发生瞬间，由 DRDY/UART 空闲中断/CAN 接收时间戳捕获）与 `publish_time_us`（发布入总线时刻）。
  * `rp-estimator` 严格依据 `sample_time_us` 将 GPS/气压/视觉/磁罗盘观测插入对应历史时间窗，确保延迟补偿精确无漂移。
* **录制即回放（Record & Replay）**：
  * 所有总线 Topic 结构体均派生定长无填充二进制序列化（`#[derive(Loggable)]`）；黑匣子模块作为只读订阅者按设定速率抓取原始帧。离线回放时，将 `.bin` 中的传感器帧反灌进同一套 `rp-bus`，即可实现**确定性逐帧复现**。

---

## 6. 全机型统一飞行控制与状态估计架构

### 6.1 传感器前端与多通道 ESKF（`rp-estimator`）

1. **IMU 前端处理流水线（P1 域，2~8 kHz）**：
   * 温度补偿标定 + 轴向安装旋转校正 + 加速度计削波（Clipping）实时检测标记；
   * **动态谐波陷波滤波器（Dynamic Harmonic Notch）**：支持基于双向 DShot eRPM、油门曲线或在线轻量 FFT 自动追踪电机主频及 2/3 次谐波；
   * 二阶巴特沃斯低通滤波（独立配置陀螺与加计截止频率）；
   * **惯导增量积分（Coning & Sculling Compensation）**：输出供 ESKF 使用的精确 $\Delta\theta$ 与 $\Delta v$。

2. **24 态延迟补偿误差状态卡尔曼滤波器（ESKF，P3 域）**：
   * **状态向量**：姿态误差（3）、NED 速度（3）、NED 位置（3）、陀螺零偏（3）、加计零偏（3）、地球磁场（3）、机体磁场（3）、水平风速（2）、气压高度偏置（1）。
   * **延迟融合环（Output Predictor + Ring Buffer）**：维护过去 250~500ms 的状态历史环；延迟到达的 GNSS、光流、VIO、空速、测距、磁罗盘观测在对应历史时刻完成创新检验（Innovation Gate）与协方差更新，并由前向输出预测器无相位滞后地推算当前高频状态。
   * **多通道（Multi-Lane）故障隔离**：为每颗 IMU 独立运行一条 ESKF Lane，持续评估各 Lane 的新息一致性、震动水平与陀螺/加计健康度，异常时自动无扰切换（对齐 ArduPilot EKF3 Affinity / Lane Switching 机制）。
   * **全机型观测插件 Trait (`MeasurementModel`)**：
     * 固定翼/VTOL：空速计融合 + 无空速计合成空速/侧滑约束；
     * 旋翼/室内：光流（OptFlow）、激光测距（Rangefinder）、外部视觉（VIO/MoCap）；
     * 地面/水面（Rover/Boat）：轮速计（Wheel Odometry）+ 非完整运动学零侧滑约束；
     * 水下（Sub）：静压深度计 + 多普勒计程仪（DVL）。

### 6.2 四轴正交全机型控制架构（`rp-control` + `rp-vehicles`）

彻底抛弃“一类载具一套独立飞控代码”的做法，所有机型统一运行在同一条标准控制数据流上：

```mermaid
flowchart LR
    IN["遥控 RC / 航点 Mission / MAVLink Offboard / Lua"] --> ARB["安全指令仲裁器 (Command Arbiter)"]
    ARB --> MODE["飞行模式与制导层 (Guidance + VTOL TransitionManager)"]
    MODE -->|"统一参考轨迹 (Pos/Vel/Acc/Att/Yaw)"| CTL["内环动力学控制器插槽 (PID / INDI / ESO / DOB)"]
    CTL -->|"广义期望力与力矩 ControlWrench (Fx,Fy,Fz,Tx,Ty,Tz,Aux)"| ALC["广义控制分配器 (Matrix / 动态倾转 B / 饱和重分配 / 实时 QP)"]
    ALC -->|"16~32 路标准执行器值 (-1..1 / 0..1)"| SRV["SRV_Channels 映射 (兼容 SERVO_FUNCTION)"]
    SRV -->|"仅 Armed Token 可写"| HW["ActuatorHardware (DShot / PWM / 舵机 / VESC / DroneCAN)"]
```

#### 全机型正交装配矩阵

| 机型类别 | 制导域 (`Guidance`) | 内环控制器 (`Controller`) | 控制分配器 (`Allocator`) | ArduPilot `MAV_TYPE` |
| :--- | :--- | :--- | :--- | :--- |
| **标准多旋翼 (Copter)** | `HoverGuidance` (S-Curve 轨迹 + 位置/高度环) | 级联 PID / INDI / ADRC-ESO / DOB | 静态/饱和重分配矩阵（四/六/八/共轴/X8） | `QUADROTOR` / `HEXAROTOR` / `OCTOROTOR` |
| **非常规/倾转多旋翼 (如三旋翼/矢量)** | `HoverGuidance` + 姿态/推力矢量解耦 | 级联 PID / ESO / DOB | **动态效率矩阵 $B(\alpha)$ + 饱和重分配 / 轻量 QP 分配器** | `TRICOPTER` / `GENERIC` |
| **传统直升机 (Heli)** | `HoverGuidance` + 转速调速器 | 周期变距/总距/锁尾前馈 PID | 斜盘几何混控（H1/H3/H4/HR3）+ 尾桨/电调 | `HELICOPTER` |
| **固定翼 (Plane)** | `FixedWingGuidance` (L1 航迹 + TECS 总能量高度/空速) | 空速动态缩放姿态/角速率 PID ($1/V^2$) | 气动舵面混控（常规/飞翼/V尾/襟翼/差动油门） | `FIXED_WING` |
| **复合翼/倾转/尾座 (VTOL/QuadPlane)** | **`TransitionManager`** 统筹 `HoverGuidance` + `FixedWingGuidance` | 悬停态与固定翼态无缝混合内环 | 旋翼 + 舵面 + 倾转舵机联合分配（含失速保护与尾座 90° 连续四元数切换） | `VTOL_TILTROTOR` / `VTOL_FIXEDROTOR` / `VTOL_TAILSITTER` |
| **无人车/无人船 (Rover/Boat)** | `SurfaceGuidance` (2D L1 / Pure-Pursuit + 倒车规划) | 转向角速率 + 纵速油门环 | 差速履带 / 阿克曼前轮转向 / 全向麦轮 / 双推船 | `GROUND_ROVER` / `SURFACE_BOAT` |
| **水下机器人 (Sub)** | 6-DOF `HoverGuidance` + 深度/定艏控制 | 6 轴阻尼补偿 PID | 6-DOF 水下推进器矩阵（Vectored 6/8 推） | `SUBMARINE` |
| **天线跟踪器 (Tracker)** | 目标经纬高方位/俯仰跟踪制导 | 双轴伺服位置/速度环 | 云台方位/俯仰舵机或连续旋转电机 | `ANTENNA_TRACKER` |

#### 核心控制器插槽契约（支持现代控制算法无缝接入）

```rust
/// 统一期望广义力与力矩（机体坐标系 FRD，归一化或物理单位可选）
#[derive(Copy, Clone, Debug, Default)]
pub struct ControlWrench {
    pub force_body: [f32; 3],   // Fx, Fy, Fz (含悬停油门/前飞推力/侧向力)
    pub torque_body: [f32; 3],  // Roll, Pitch, Yaw 力矩需求
    pub aux: [f32; 4],          // 附加自由度（如倾转角参考、襟翼、总距）
}

/// 控制器插槽：PID、INDI、ESO、DOB 均实现此 Trait，零代码侵入切换
pub trait InnerLoopController {
    fn reset(&mut self, state: &VehicleState);
    fn update(
        &mut self,
        dt_s: f32,
        target: &AttitudeRateSetpoint,
        state: &VehicleState,
        imu_filtered: &ImuFiltered,
    ) -> ControlWrench;
}

/// 广义控制分配器：将 ControlWrench 映射至 N 路虚拟执行器
pub trait ControlAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        actuator_state: &ActuatorFeedback, // 含当前倾转角、电机转速、故障掩码
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus; // 返回饱和标志位，用于内环抗积分饱和 (Anti-Windup)
}
```

### 6.3 安全状态机、Type-State 门禁与 Failsafe 仲裁（`rp-flight-core`）

```mermaid
stateDiagram-v2
    [*] --> BootSelfTest
    BootSelfTest --> Disarmed: 硬件与传感器自检完成
    Disarmed --> PreArmChecking: 收到解锁请求
    PreArmChecking --> Disarmed: 任一 PreArm 检查失败 (回报原因至 GCS)
    PreArmChecking --> ArmedIdle: 全部检查通过 (签发 ArmedToken)
    ArmedIdle --> InFlight: 起飞/油门过阈值/离地检测
    InFlight --> FailsafeAction: 触发任一安全边界 (RC/GCS/Batt/EKF/Fence)
    FailsafeAction --> InFlight: 故障恢复且飞手接管
    FailsafeAction --> ArmedIdle: RTL/Land 完成触地检测
    InFlight --> ArmedIdle: 正常着陆触地确认
    ArmedIdle --> Disarmed: 加锁指令或超时自动加锁
    ArmedIdle --> EmergencyKill: 硬件急停/Motor Interlock
    InFlight --> EmergencyKill: 硬件急停/严重失控保护
    EmergencyKill --> Disarmed: 故障清除并复位
```

* **Type-State 解锁保护**：`ActuatorOutput<Disarmed>` 类型**仅允许输出安全中立/怠速关断值**，在 API 层面不存在写推力的方法；只有 `ArmingGate` 逐项验证完传感器健康、EKF 收敛、电池电压、RC 通道、地理围栏与安全开关后，才构造出受限生命周期的 `ArmedToken`，驱动执行器进入 `ActuatorOutput<Armed>`。
* **指令仲裁器（Command Arbiter）**：严格按照优先级仲裁多个控制输入源：`Hardware Emergency Stop > Safety Failsafe > Pilot RC Override > Companion Offboard / Mission Engine > Lua Script`。任意高层输入超时（如 Offboard 或 Lua 脚本心跳丢失 > 500ms）自动平滑降级，绝不悬空失控。

---

## 7. ArduPilot 生态深度兼容架构

### 7.1 双层参数系统（`rp-params`）
为兼顾地面站生态与内核整洁，参数系统采用 **“SI 强类型内核 + 过程宏自动生成的 ArduPilot 兼容映射层”**：

1. **命名与单位兼容**：
   * 完整对齐常用 ArduPilot 参数命名习惯（如 `ATC_RAT_RLL_P/I/D`、`PSC_POSXY_P`、`INS_GYRO_FILTER`、`EK3_SRC1_POSXY`、`SERVO1_FUNCTION`、`Q_ENABLE`、`SCR_ENABLE`、`BATT_LOW_VOLT` 等），并限制导出名 ≤ 16 字节以完全符合 MAVLink 规范。
   * 宏属性支持 `scale_to_si` 与 `offset_to_si` 自动换算，实现“地面站显示 cm/s、内核运算用 m/s”的零误差桥接。
   * 本项目独有现代功能采用清晰隔离前缀：`ALLOC_*`（控制分配）、`ESO_*`（扩张状态观测器）、`DOB_*`（扰动观测器）、`RP_*`（平台扩展特性）。
2. **元数据自动化**：编译期脚本 `tools/param-meta-gen` 从同一份 Rust 源码注释提取范围、单位、枚举选项与位掩码定义，直接生成标准 `apm.pdef.xml`，供 Mission Planner 与 QGroundControl 原生解析展示。
3. **掉电安全持久化存储**：
   * 内部 Flash 采用 **A/B 双区日志结构追加写（Append-Only Journal）+ CRC32 校验 + Schema 版本号**，写入中途断电自动回退至上一完整帧；
   * 支持外部 SPI FRAM 直接映射，写参数无擦除阻塞延迟；固件升级新增参数自动注入默认值，废弃参数平滑忽略。

### 7.2 MAVLink v2、DroneCAN 与外部协议栈（`rp-ap-compat` + `rp-protocols`）
* **MAVLink v2（`mavio` + `mavspec`）**：
  * 编译生成完整 `ardupilotmega` 方言，零堆内存解析与组包；
  * 实现多端口 MAVLink 路由器（USB + TELEM1/2 + Companion UART/Ethernet）、兼容 `SRx_*` 数据流频率控制；
  * **全机型 `custom_mode` 编号严格对齐 ArduPilot**：例如 Copter（0=STABILIZE, 2=ALT_HOLD, 3=AUTO, 4=GUIDED, 5=LOITER, 6=RTL, 9=LAND）、Plane（0=MANUAL, 5=FBWA, 10=AUTO, 11=RTL, 17=QSTABILIZE, 18=QHOVER, 19=QLOITER, 21=QRTL）等，确保连接 Mission Planner / QGC 时模式显示、一键返航、航点下发与校准向导 100% 原生工作；
  * 内建 **MAVFTP 服务端**，允许地面站直接在线浏览 SD 卡、下载 `.bin` 黑匣子日志、上传/修改 `/scripts/` 下的 `.wasm` 或轻量脚本。
* **DroneCAN & 总线生态**：
  * 纯 `no_std` DroneCAN 协议栈（兼容 CAN 2.0B 与 CAN-FD），支持动态节点分配（DNA）、GNSS/罗盘/气压/空速/电池/ESC/舵机/安全灯等工业标准消息；
  * 原生支持 **VESC CAN**（支持直接读转速/电流/温度与发扭矩/占空比指令）、**CRSF/ELRS（双向遥测）**、**SBUS/FPort**、**u-blox UBX（含 RTK RTCM3 透传）**、**MSP DisplayPort OSD**。

### 7.3 原生兼容 DataFlash `.bin` 高速黑匣子（`rp-logger`）
* **写入管线**：硬实时层 P1~P3 通过无锁 SPSC 队列将定长日志结构写入 `.sram_bulk` 双缓冲（64~256 KB）；低优先级 P4 异步任务（或双核 M4）按 4KB~16KB 对齐块批量通过 SDMMC DMA 写入 SD 卡。即使 SD 卡突发 200ms 内部垃圾回收卡顿，仅可能触发低优先级日志丢帧计数（记录 `dropped_frames`），**绝对不影响飞行控制**。
* **格式兼容**：直接写入与 ArduPilot DataFlash `.bin` 规范一致的 `0xA3 0x95` 帧头与 `FMT` / `FMTU` / `UNIT` / `MULT` / `PARM` / `MSG` / 数据记录，确保插卡后可**直接拖入 Mission Planner、MAVExplorer、ArduPilot Log Viewer、PlotJuggler 打开**；同时工具链提供 `log-cli` 一键转换为 Foxglove MCAP 格式。

### 7.4 100% 纯 Rust 燃料受控脚本与插件沙箱（`rp-scripting`）

本项目**彻底放弃 C99 Lua FFI 路线**，不强求向后兼容 ArduPilot 历史 C-Lua 细节，全面采用 **100% 纯 Rust、零 `unsafe`、零 C 工具链依赖** 的双引擎安全沙箱架构：

```mermaid
flowchart TB
    SRC["SD 卡 /scripts/ 用户脚本 (.wasm / .rp.lua)"] --> ENGINE["统一 ScriptEngine Trait (Fuel 燃料受控)"]
    ENGINE --> WASM["主引擎: wasmi (纯 Rust no_std WASM 解释器, 用 Rust 编写高性能机载插件)"]
    ENGINE --> PICO["轻量引擎: piccolo (纯 Rust 无栈协作式 Lua VM, 快速交互脚本)"]
    WASM --> ARENA["静态固定内存池 (.script_arena, 对应 SCR_HEAP_SIZE)"]
    PICO --> ARENA
    WASM --> FUEL["指令级 Fuel 燃料计量 (对应 SCR_VM_I_COUNT, 耗尽安全挂起/截断)"]
    PICO --> FUEL
    ENGINE --> HOST["Safe Rust Host API (ahrs / vehicle / param / servos / rc / gcs / can)"]
    HOST -->|"只读原子快照"| BUS["rp-bus 静态数据总线"]
    HOST -->|"受限指令队列"| ARB["rp-flight-core 安全仲裁器 (超时自动回收控制权)"]
```

* **为什么“纯 Rust 双引擎（`wasmi` + `piccolo`）”全面超越传统 C-Lua**：
  1. **主引擎 `wasmi`（纯 Rust `no_std` WebAssembly 沙箱）**：
     * 开发者可以直接用 **Rust（或任意编译到 `wasm32-unknown-unknown` 的语言）** 编写机载业务脚本、自定义控制实验模块、外设协议解析器或任务状态机，经 MAVFTP 热传 `.wasm` 到 SD 卡立即加载运行，**无需重新刷写主飞控固件**；
     * 执行速度比解释型脚本快 5~10 倍，具备天然线性内存硬隔离边界，且内置确定性燃料计量（`TrapCode::OutOfFuel`），彻底杜绝死循环与越界；
  2. **轻量引擎 `piccolo`（纯 Rust 无栈协作式 Lua VM）**：
     * 面向外场快速调参/逻辑联调场景，提供类 Lua 轻量脚本体验；
     * 无栈蹦床式调度（`Executor::step(&mut fuel)`）与 `gc-arena` 静态内存池天然契合 Embassy 异步模型，绝无 C 栈溢出与 `setjmp/longjmp` 隐患。
  3. **全仓 `#![forbid(unsafe_code)]`**：脚本子系统无一行 C 代码、无一行 `unsafe` FFI，真正做到“脚本崩一百次，硬实时控制环稳如磐石”。
* **贴近飞控直觉的 Host API 模块**：
  * 保持类似 ArduPilot 的模块划分习惯，降低工程师迁移门槛：`ahrs`、`vehicle`、`param`、`servos`、`rc`、`motors`、`arming`、`gcs`、`mission`、`battery`、`gps`、`can`、`logger`；
  * 沿用 `SCR_ENABLE`、`SCR_HEAP_SIZE`、`SCR_VM_I_COUNT` 等熟悉参数控制沙箱开关、内存池上限与单周期燃料配额。

---

## 8. 确定性仿真、日志回放与四层验证体系

飞控的可靠性不能依赖“人肉读代码+实飞碰运气”，必须在架构阶段建立完整的四层自动化验证体系：

| 验证层级 | 核心工具 | 运行时机 | 验证目标与门禁红线 |
| :--- | :--- | :--- | :--- |
| **L1：单元与属性测试** | `cargo test` + `proptest` | 每次本地/PR 提交 | 数学库精度、坐标系不变式、参数编解码、分配器饱和求解；用随机事件序列轰炸 `Arming` / `Failsafe` / `TransitionManager` 状态机确保无死锁无非法跳转 |
| **L2：静态安全与资源门禁** | `clippy` + `no_panic` + `cargo-call-stack` + `cargo-bloat` | 每次 PR 提交（CI） | 核心 crate 强制 `#![forbid(unsafe_code)]`；热路径验证无 panic 分支、无堆调用、无 `core::fmt`；静态计算每级中断最坏栈深（留足 ≥30% 余量）；监控 Flash/RAM 增长 |
| **L3：确定性 SITL 与真机日志回放** | `rp-sim` + `tools/replay-bench` | 每次合并主干 / 夜间 CI | 1）1000x 锁步倍速蒙特卡洛仿真（覆盖全机型 + 风扰 + 单发失效 + 传感器故障注入）；<br>2）**直灌真实 ArduPilot `.bin` 飞行日志**，对比 Rust ESKF 与 ArduPilot EKF3 的姿态/速度/位置残差与通道切换一致性；<br>3）对接 Gazebo / MuJoCo / UE5 外部高保真物理引擎 |
| **L4：三平台并行 HIL 测试台** | `tools/hil-runner` | 每日构建 / 发版前 | STM32H753 + 自研 i.MX RT1062/1176 + GD32H757 真实硬件并行跑闭环仿真，自动校验 1kHz 控制环抖动（目标 < 25μs）、SD 卡满速写入稳定性与看门狗恢复 |

---

## 9. Cargo Workspace 工程组织与编码红线

### 9.1 仓库目录结构

```text
rustpilot/
├── Cargo.toml                  # Workspace 统一版本、Profile (LTO/panic=abort/opt-level) 与 lints
├── crates/                     # 纯 no_std 平台无关核心库 (#![forbid(unsafe_code)] 优先)
│   ├── rp-math/                # 坐标系、SI 单位、四元数/SO3、滤波器、动态陷波
│   ├── rp-bus/                 # 静态 TopicCell、SPSC RingBuffer、时间戳、Loggable 派生
│   ├── rp-pal/                 # 跨芯片硬件契约 Trait、DmaBuf 安全封装
│   ├── rp-params/              # 声明式参数宏、SI/AP 换算、双区掉电安全存储
│   ├── rp-estimator/           # 多通道 24 态 ESKF、IMU 增量积分、全机型观测插件
│   ├── rp-control/             # 制导(Hover/L1/TECS/Surface/VTOL)、控制器(PID/INDI/ESO/DOB)、分配器
│   ├── rp-flight-core/         # Type-State Arming、Failsafe 仲裁、Mission/Fence/Rally、指令仲裁器
│   ├── rp-vehicles/            # 全机型装配 Profile (copter/heli/plane/vtol/rover/sub/tracker)
│   ├── rp-ap-compat/           # MAVLink v2(ardupilotmega)、MAVFTP、custom_mode 映射、DataFlash .bin
│   ├── rp-protocols/           # DroneCAN、VESC CAN、CRSF/ELRS、SBUS、UBX、MSP
│   ├── rp-drivers/             # 纯外设驱动 (ICM42688P/BMI088/ADIS/BMP390/IST8310/MS4525...)
│   ├── rp-logger/              # 无锁高频日志聚合与异步分块落盘引擎
│   ├── rp-scripting/           # 100% 纯 Rust 燃料受控沙箱 (wasmi + piccolo, #![forbid(unsafe_code)])
│   └── rp-sim/                 # (std) 确定性锁步 SITL、故障注入、外部物理引擎桥接
├── hal/                        # 三大芯片家族底层驱动（全部实现 rp-pal 契约）
│   ├── rp-hal-stm32/           # STM32H743 / H753 / F7 / H5
│   ├── rp-hal-imxrt/           # NXP i.MX RT1062 (单核) / RT1176 (双核 M7+M4 + FlexRAM/FlexSPI)
│   ├── rp-hal-gd32/            # GD32H757 (官方 SVD PAC + 自研 9 大核心外设)
│   └── rp-hal-linux/           # Linux 机载端 / PC SITL 运行时
├── boards/                     # 声明式板级定义 (每个板子仅含 board.toml + 链接脚本 + 极薄入口)
│   ├── stm32-pixhawk6x/        # STM32H753
│   ├── imxrt-rt1062-fc/        # 自研 i.MX RT1062
│   ├── imxrt-rt1176-fc/        # 自研双核 i.MX RT1176
│   ├── gd32-h757-fc/           # 自研 GD32H757
│   └── sitl-generic/
└── tools/
    ├── board-gen/              # board.toml 冲突校验与初始化代码生成器
    ├── param-meta-gen/         # 生成 Mission Planner / QGC 用的 apm.pdef.xml
    ├── log-cli/                # .bin 检查、导出 CSV / Foxglove MCAP
    ├── replay-bench/           # ArduPilot .bin 批量离线回放与精度对齐基准工具
    └── hil-runner/             # 多板自动化 HIL 测试台控制脚本
```

### 9.2 工程编码红线与依赖治理
1. **`unsafe` 隔离区制度**：
   * `rp-math`、`rp-estimator`、`rp-control`、`rp-flight-core`、`rp-vehicles`、`rp-ap-compat`、`rp-protocols`、`rp-drivers`、`rp-logger`、`rp-scripting` **全部强制 `#![forbid(unsafe_code)]`**；
   * 仅允许在 `hal/*`（硬件寄存器/DMA/MPU）和 `rp-bus`（无锁原子底层原语，如有必要）内出现受审 `unsafe`，且每一处必须附带 `// SAFETY:` 不变式证明注释。
2. **数值健壮性红线**：
   * 禁止在控制环与估计环产生未拦截的 `NaN` / `Inf`：所有传感器进入 `rp-bus` 前执行 `is_finite()` 门禁，控制器输出与分配器出口强制饱和限幅与有限性兜底（异常立即上报故障并切安全态）。
3. **二进制体积与编译治理**：
   * Release 固件统一启用 `lto = "fat"`、`codegen-units = 1`、`opt-level = 3`（或对非热路径 crate 使用 `opt-level = "s"`）、`panic = "abort"`；
   * 严控大型泛型状态机在热路径被多次单态化；第三方依赖必须经过 `no_std`、License 与维护活跃度审查，核心协议/算法尽量自有可控。

---

## 10. 六阶段实施里程碑与硬性验收指标

| 阶段 | 核心交付物 | 量化验收标准（Exit Criteria） |
| :--- | :--- | :--- |
| **Phase 1：数字底座与协议闭环** | `rp-math`、`rp-bus`、`rp-params`、`rp-ap-compat`、`rp-sim`、`param-meta-gen` | PC 跑通确定性 SITL；Mission Planner 与 QGC 原生连入识别 Copter/Plane，读写 `ATC_*`/`WPNAV_*` 参数，MAVFTP 传文件，导出 `.bin` 日志可用 MP 直接打开 |
| **Phase 2：三平台 PAL 与硬实时悬停** | `rp-pal`、`board-gen`、`rp-hal-stm32/imxrt/gd32`、4 块首批参考板（STM32H753 / RT1062 / RT1176 / GD32H757）、基础传感器与 DShot/PWM、黑匣子 | **STM32H753 + RT1062/RT1176 + GD32H757** 跑同一份核心代码：1kHz 控制环抖动 < 25μs、满载写 SD 卡零控制卡顿、真机完成 Acro/Stabilize 稳定悬停 |
| **Phase 3：多通道 ESKF 与离线对齐** | `rp-estimator`（24 态 ESKF + Multi-Lane + 动态谐波陷波）、`replay-bench` | 灌入 ≥20 份涵盖剧烈震动/磁干扰/GPS 跳变/固定翼的 ArduPilot 真机 `.bin` 日志，姿态误差 < 0.5°、位置轨迹与故障切换达到或优于 EKF3，真机通过 Loiter/Auto/RTL 实飞 |
| **Phase 4：全机型统一控制管线** | `rp-control` 全制导域（含 `TransitionManager`）、通用/QP 分配器、`rp-vehicles` 全机型 | 按既定顺序通过 SITL + 实飞验证：多旋翼 + 倾转/自定义分配构型 → 固定翼/VTOL → 直升机/车/船/水下/跟踪器 |
| **Phase 5：纯 Rust 沙箱与 DroneCAN 全栈** | `rp-scripting`（`wasmi` + `piccolo` 纯 Rust 燃料受控沙箱 + Host API）、完整 `rp-protocols`（DroneCAN/VESC/CRSF/UBX） | `.wasm` 与轻量脚本经 MAVFTP 热加载运行；死循环/OOM 脚本被燃料与静态池 100% 截断，零影响控制环；工业级 DroneCAN GPS/电调/电池即插即用 |
| **Phase 6：工业化验证与长期加固** | L1~L4 全自动 CI 门禁、`hil-runner` 三板并行 HIL 测试台、完整开发者文档 | 全套 `proptest` + 栈深静态门禁 + 夜间三板 HIL 回归连续稳定运行，形成首个可对外发布版本 `v1.0.0` |

---

## 11. 已拍板决策记录（Decision Log）

| 决策项 | 最终结论 |
| :--- | :--- |
| **项目命名与前缀** | `RustPilot`（Crate 前缀 `rp-*`，许可证默认 `MIT OR Apache-2.0`） |
| **首批参考硬件** | STM32：`STM32H753 / H743`；自研 RT：`i.MX RT1062`（单核）+ `i.MX RT1176`（双核）；GD32：`GD32H757` |
| **脚本沙箱路线** | **100% 纯 Rust 方案**（主引擎 `wasmi` + 轻量引擎 `piccolo`，零 C 代码，燃料受控 + 静态内存池） |
| **机型验证顺序** | 多旋翼 + 倾转/自定义分配构型 → 固定翼/VTOL → 直升机/车/船/水下/跟踪器 |
| **代码仓库与执行环境** | 标准开源 Cargo Workspace，支持本地/CI 确定性仿真回归与 ARM Cortex-M7 交叉编译刷写 |
