# 板卡移植指南

本指南说明怎样在 RustPilot 里点亮一块新板卡。

**能做到什么程度**：RFC-0002 把“1 个工作日移植一块板”定为目标。对 STM32H743/H753 板卡，这个目标现实的含义是做出“内核空转 + MAVLink 遥测 + 看门狗”的启动固件（耗时没有计时记录）。参考实现是 [`boards/stm32-pixhawk6x`](../boards/stm32-pixhawk6x/src/main.rs)。这样的固件不驱动传感器和输出，不能飞。补齐到可飞要多得多的工作，见第 5 节。

**开始前先确认**：

- `board-gen` 的链接脚本生成只支持 STM32H7，且 Flash 必须落在 2 MiB 片内范围。
- `hal/rp-hal-stm32` 把 `embassy-stm32` 固定为 `stm32h743bi`。H753 可以用它；其它型号或封装要先改 HAL 的 feature。
- HAL 里多个驱动写死了 CUAV X7+ 的引脚和外设（例如 SDMMC1、`PA0`/`PA1` 电源 ADC、`TIM5` 的 `PH10..PH12`）。别的板要用这些驱动，得先把引脚参数化。

## 1. 写 `boards/<name>/board.toml`

`board.toml` 是内存布局和板级常量的唯一来源。未知字段会直接报错。

```toml
[board]
name = "my-board"
display_name = "My-Board"     # 可省略
arch = "stm32h753"
topology = "single-core"
board_id = 0                  # 换成分配给这块板的 APJ board_id
hse_hz = 16_000_000

[flash]
flash_origin = 0x0802_0000    # 保留 128 KiB Bootloader
flash_kb = 1920
vtor_offset = 0x0802_0000     # 必须等于 flash_origin

[memory]
itcm_kb = 64
dtcm_kb = 128
axi_sram_kb = 512
sram123_kb = 288
sram4_kb = 64
dma_nocache_kb = 64
script_arena_kb = 256

[clocks]
m7_core_hz = 480_000_000

[[imu]]
id = 0
driver = "icm42688p"
bus = "SPI2"
cs_pin = "PH5"
rotation = "ROTATION_PITCH_180_YAW_90"
sample_rate_hz = 4000

[[uart]]
ap_serial_index = 5
periph = "USART2"
tx_pin = "PD5"
rx_pin = "PA3"
default_protocol = "mavlink2"
default_baud = 57600

[[can]]
index = 0
periph = "FDCAN1"
tx_pin = "PD1"
rx_pin = "PD0"
fd_capable = true
driven = false                # 固件没有初始化它

[[pwm_group]]
group = 0
timer = "TIM5"
channels = [9, 10, 11, 12]
pins = ["PI0", "PH12", "PH11", "PH10"]
dshot_capable = true
driven = false

[storage]
param_backend = "fram_spi5"
log_backend = "sdmmc2"
```

引脚要从原理图或 ArduPilot 的 `hwdef` 逐个核对。完整字段定义见 [`tools/board-gen/src/schema.rs`](../tools/board-gen/src/schema.rs)。

## 2. 校验 12 条硬件规则

```bash
cargo run --bin board-gen -- boards
```

| 规则 | 检查内容 |
| :-: | :--- |
| R01 | IMU 片选/DRDY、UART、CAN、PWM 引脚不重复 |
| R02 | DMA 通道不重复（同一 SPI 总线共享除外） |
| R03 | STM32H7 的 `SPI6` 只能用 `BDMA`，且 `sram4_kb` 不能为 0 |
| R04 | 一个定时器只担任一个角色 |
| R05 | SERVO 编号在 1..=16 且唯一，通道数等于引脚数 |
| R06 | `dma_nocache_kb` 是 2 的幂（MPU 区域） |
| R07 | `vtor_offset` 等于 `flash_origin` 且按 `0x400` 对齐（H7）；Flash 在片内；各内存区非零 |
| R08 | `ap_serial_index` 唯一且在 0..=9 |
| R09 | `hse_hz`、`m7_core_hz` 非零；H743/H753 不超过 480 MHz |
| R10 | IMU 编号唯一、安装方向合法、采样率非零 |
| R11 | CAN 总线号和外设唯一 |
| R12 | non-cacheable 区和脚本区放得进对应内存 |

校验只覆盖 `board.toml` 里声明的资源。SPI 的 SCK/MOSI/MISO、I2C、SDMMC 等引脚没有字段，冲突要靠 `embassy-stm32` 的类型所有权和人工核对。

## 3. 建固件工程并接 `build.rs`

照 `boards/stm32-pixhawk6x` 建这些文件：

```text
boards/<name>/
├── board.toml
├── Cargo.toml          # 带空的 [workspace]，独立于根工作区
├── build.rs
├── .cargo/config.toml  # target = thumbv7em-none-eabihf，链接参数 -Tlink.x
└── src/
    ├── main.rs
    ├── board_generated.rs
    └── clocks.rs
```

根 `Cargo.toml` 的 `exclude` 里也加上 `boards/<name>`。`build.rs`：

```rust
use std::env;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=board.toml");
    println!("cargo:rerun-if-changed=build.rs");
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let spec = board_gen::generate_from_file_to_out_dir("board.toml", &out)
        .unwrap_or_else(|e| panic!("{e}"));
    assert!(spec.flash.is_some(), "board.toml must declare [flash]");
    println!("cargo:rustc-link-search={}", out.display());
}
```

`src/board_generated.rs` 只有一行：

```rust
include!(concat!(env!("OUT_DIR"), "/board_gen.rs"));
```

**不要手写 `memory.x`。** 链接器会先查包根目录，手写文件会盖掉生成的版本。

生成的常量有 `BOARD_NAME`、`BOARD_ID`、`HSE_HZ`、`M7_CORE_HZ`、`VTOR_ADDR`、`IMUS`、`UARTS`、`PWM_GROUPS` 等。CAN 和 `[storage]` 目前只参与解析和校验，不生成描述表。

## 4. 编译期断言和内核接线

`embassy-stm32` 按类型取引脚（`p.PD5`），这和 `board.toml` 里的字符串没有自动关联。用编译期断言把两者绑住：

```rust
const TELEM: &BoardUartDesc = usart2(); // const fn，在 board_generated::UARTS 里找 USART2
const _: () = assert!(matches!(TELEM.tx_pin.unwrap().as_bytes(), b"PD5"));
const _: () = assert!(matches!(TELEM.rx_pin.unwrap().as_bytes(), b"PA3"));
// 波特率在编译期取出，缺省会编译失败
uart_cfg.baudrate = const { TELEM.default_baud.unwrap() };
```

时钟同理：PLL 分频写在 `clocks.rs`，用 `const _: () = assert!(...)` 核对它和 `HSE_HZ`、`M7_CORE_HZ` 一致。

两个内核放进 DTCM：

```rust
struct Kernels { fast: FastLoopKernel, slow: SlowLoopKernel }

#[link_section = ".dtcm"]
static mut KERNELS: MaybeUninit<Kernels> = MaybeUninit::uninit();
```

启动顺序是：`rp_hal_stm32::boot::bootloader_handoff_reset_and_vtor(VTOR_ADDR)`，`embassy_stm32::init`，`init_iwdg`，初始化内核。主循环每拍调用 `FastLoopKernel::step`；拿到 `decim_pkt` 时调用 `SlowLoopKernel::step`，把返回的 `anchor` 送回快环，然后喂狗。

## 5. 参考实现与到可飞的差距

Pixhawk 6X（FMUv6X，`board_id = 53`）工程一共 279 行 Rust：

| 文件 | 行数 | 内容 |
| :--- | ---: | :--- |
| `src/main.rs` | 225 | 1 kHz P1 / 500 Hz P2（单任务内分频）、USART2 MAVLink2 遥测、IWDG |
| `src/clocks.rs` | 37 | 480 MHz 时钟树 |
| `build.rs` | 14 | 代码生成 |
| `src/board_generated.rs` | 3 | `include!` |

它和 X7+ 用同一套 `FastLoopKernel`、`SlowLoopKernel` 和代码生成。它没有跑过实板的记录。

做成可飞固件还要按 `boards/cuav-x7plus` 补齐：

- [ ] 双速率硬抢占：`TIM7`（P1）和 `TIM6_DAC`（P2）上的中断执行器。
- [ ] SPI IMU 驱动和 DMA，三路样本填进 `FastLoopInput::raw_imus`。
- [ ] 气压计、磁罗盘、GPS，填进 `SlowLoopInput`。
- [ ] DShot/PWM 输出。Pixhawk 6X 的 MAIN 1..8 由 IOMCU 输出，仓库里没有 IOMCU 支持。
- [ ] 双向 DShot 回传时调用 `FastLoopKernel::update_actuator_feedback`（X7+ 目前也没有接）。
- [ ] 模式请求和外部目标带来源走 `submit_mode_request_from` / `request_guided_from`，不要直接写 `mode_mgr`。
- [ ] 位置健康按 GNSS 定位和新鲜度判断；入站帧经 `dispatch_inbound_frame` 过签名门禁。
- [ ] 电池百分比用 `battery_voltage_range` 换算。
- [ ] FRAM 参数存储和 SD 日志。首次写 FRAM 前检查原有内容（见下）。
- [ ] 硬件安全开关、急停、RC 输入、电源监测。
- [ ] 无桨台架门禁，清单见 [CUAV X7+ 上飞准备](cuav-x7plus-quad-flight-readiness.md)。

**保护已有的非易失数据。** 板子原来跑 ArduPilot 时，FRAM 里是它的参数。`rp-params` 提供了 `detect_foreign_nv_layout`，新板接线时应在任何写入之前调用它。X7+ 固件目前没有调用。

## 6. 构建、预算检查和打包

`cargo xtask fw` 和 `release-apj` 只认识 `cuav-x7plus` 和 `stm32-pixhawk6x`。新板先直接用 Cargo：

```bash
cd boards/<name>
cargo clippy -- -D warnings
cargo build --release
```

要纳入预算门禁、打包和 CI，在 [`tools/xtask/src/commands.rs`](../tools/xtask/src/commands.rs) 里登记板名和二进制名（含 `fw --board all` 的列表），再在 `.github/workflows/ci.yml` 里加 `release-apj` 步骤。登记之后：

```bash
cargo xtask fw --board <name>
cargo xtask release-apj --board <name> --out target/release-artifacts/<name>.apj
```

`fw` 会检查 `.vector_table` 的地址等于 VTOR 和 Flash 起点，并要求 Flash、DTCM、AXI SRAM、SRAM4 各自不超过预算的 90%。作为参照，Pixhawk 6X 启动固件约占 Flash 248 KiB / 1920 KiB、DTCM 34.2 KiB / 128 KiB、AXI SRAM 5.3 KiB / 512 KiB。

仓库里没有 `.apj` 经 Bootloader 上传验证的记录，第一次刷写请保留 SWD 作为恢复手段。
