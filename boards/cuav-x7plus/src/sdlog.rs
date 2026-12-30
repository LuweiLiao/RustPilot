//! CUAV X7+ (STM32H743II) `SDMMC1` 4-bit 异步黑匣子落盘封装（基于 `embassy-stm32 0.6.0`）。
//!
//! 硬件引脚映射（严格对齐 `CUAV-X7/hwdef.dat` 与 STM32H743BI AF12）：
//! - `PC12` = `SDMMC1_CK`
//! - `PD2`  = `SDMMC1_CMD`
//! - `PC8`  = `SDMMC1_D0`
//! - `PC9`  = `SDMMC1_D1`
//! - `PC10` = `SDMMC1_D2`
//! - `PC11` = `SDMMC1_D3`
//! - 内核时钟源：默认 `PLL1_Q`（`main.rs` 已配置为 48 MHz，满足 RM0433 55.5.8 带宽约束）
//! - STM32H743 `SDMMC1` 内置 IDMA，无需外挂 DMA 通道；`memory.x` 已将 `RAM` 置于 AXI SRAM
//!   (`0x2400_0000`)，4 字节对齐的 [`DataBlock`] / [`CmdBlock`] 可直接被 IDMA 访问。
//!
//! 容错降级策略：
//! - 卡片初始化与每次 512B 扇区写盘均受 `embassy_time::with_timeout` 保护；
//! - 未插卡、初始化超时或连续写盘失败时自动优雅降级为 [`SdLogMode::RamOnly`]，绝不 Panic，
//!   绝不阻塞 500 Hz 实时飞控主循环；地面站仍可通过 MAVFTP 从片上 `BlackboxStore` 下载完整 `.bin`。

#![allow(dead_code)]

use core::future::Future;

use embassy_stm32::interrupt::typelevel::{Binding, SDMMC1 as Sdmmc1Irq};
use embassy_stm32::peripherals::{PC10, PC11, PC12, PC8, PC9, PD2, SDMMC1};
use embassy_stm32::sdmmc::sd::{Addressable, Card, CmdBlock, DataBlock, StorageDevice};
use embassy_stm32::sdmmc::{self, Config as SdmmcConfig, Error as SdmmcError, Sdmmc};
use embassy_stm32::time::Hertz;
use embassy_stm32::Peri;
use embassy_time::{with_timeout, Duration, Timer};

/// 默认 SDMMC 数据传输频率（24 MHz = 48 MHz PLL1_Q / 2，稳定可靠且兼容所有 SDHC/SDXC）
pub const DEFAULT_SD_CLOCK_HZ: Hertz = Hertz(24_000_000);

/// 默认 SD 卡上电探测超时（避免无卡或坏卡拖慢启动）
pub const DEFAULT_INIT_TIMEOUT: Duration = Duration::from_millis(500);

/// 单扇区 512B 写盘超时
pub const DEFAULT_WRITE_TIMEOUT: Duration = Duration::from_millis(250);

/// 默认原始黑匣子起始 LBA（1 MiB 偏移，避开 LBA 0 MBR/GPT 分区表）
pub const DEFAULT_RAW_START_LBA: u32 = 2048;

/// 连续写盘失败达到此阈值后自动降级至 `RamOnly`
const MAX_CONSECUTIVE_WRITE_ERRORS: u8 = 3;

/// RustPilot 原始黑匣子扇区头魔数（写入 `start_lba`，实际 DataFlash `.bin` 从 `start_lba + 1` 开始）
const RPBB_HEADER_MAGIC: &[u8; 8] = b"RPBB0001";

/// 黑匣子存储运行模式
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SdLogMode {
    /// SDMMC1 4-bit 卡已挂载并可写
    SdCard,
    /// 无卡或总线错误，优雅降级为纯片上 RAM 黑匣子（MAVFTP 仍可随时下载）
    RamOnly,
}

/// 降级至 `RamOnly` 的具体原因（用于诊断日志与 `/SYS/BOARD.TXT`）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SdFallbackReason {
    None,
    NoCardOrCmdTimeout,
    InitTimeout,
    CardUnsupported,
    BusError,
    WriteFailureLimit,
    CapacityTooSmall,
}

/// 运行期可观测状态快照
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SdLogStatus {
    pub mode: SdLogMode,
    pub fallback_reason: SdFallbackReason,
    pub card_capacity_bytes: u64,
    pub blocks_written: u32,
    pub write_errors: u32,
    pub next_lba: u32,
}

impl SdLogStatus {
    pub const fn ram_only(reason: SdFallbackReason) -> Self {
        Self {
            mode: SdLogMode::RamOnly,
            fallback_reason: reason,
            card_capacity_bytes: 0,
            blocks_written: 0,
            write_errors: 0,
            next_lba: 0,
        }
    }
}

/// 按 CUAV X7+ 固定 4-bit 引脚构造 `SDMMC1` 控制器（`PC12=CK, PD2=CMD, PC8..PC11=D0..D3`）。
///
/// 集成提示：需在 `main.rs` 的 `bind_interrupts!` 中加入：
/// ```ignore
/// SDMMC1 => embassy_stm32::sdmmc::InterruptHandler<peripherals::SDMMC1>;
/// ```
#[allow(clippy::too_many_arguments)]
pub fn create_sdmmc1<'d>(
    sdmmc1: Peri<'d, SDMMC1>,
    irq: impl Binding<Sdmmc1Irq, sdmmc::InterruptHandler<SDMMC1>> + 'd,
    clk_pc12: Peri<'d, PC12>,
    cmd_pd2: Peri<'d, PD2>,
    d0_pc8: Peri<'d, PC8>,
    d1_pc9: Peri<'d, PC9>,
    d2_pc10: Peri<'d, PC10>,
    d3_pc11: Peri<'d, PC11>,
) -> Sdmmc<'d> {
    Sdmmc::new_4bit(
        sdmmc1,
        irq,
        clk_pc12,
        cmd_pd2,
        d0_pc8,
        d1_pc9,
        d2_pc10,
        d3_pc11,
        SdmmcConfig::default(),
    )
}

enum SdBackend<'a, 'd> {
    Ready {
        dev: StorageDevice<'a, 'd, Card>,
        end_lba: u32,
    },
    RamOnly,
}

/// CUAV X7+ `SDMMC1` 异步落盘会话（内置无卡检测与 `RamOnly` 自动降级）
pub struct SdLogSession<'a, 'd> {
    backend: SdBackend<'a, 'd>,
    status: SdLogStatus,
    consecutive_errors: u8,
    write_timeout: Duration,
    io_block: DataBlock,
}

impl core::fmt::Debug for SdLogSession<'_, '_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SdLogSession")
            .field("status", &self.status)
            .field("consecutive_errors", &self.consecutive_errors)
            .finish()
    }
}

impl<'a, 'd> SdLogSession<'a, 'd> {
    /// 探测并初始化 4-bit microSD 卡；失败或超时时优雅降级为 [`SdLogMode::RamOnly`]（绝不 Panic）。
    ///
    /// 若卡初始化成功，会在 `start_lba` 写入 512 字节 `RPBB0001` 元数据头，
    /// 随后将 DataFlash `.bin` 512B 扇区顺序写入 `start_lba + 1 .. end_lba`。
    pub async fn init_or_fallback(
        sdmmc: &'a mut Sdmmc<'d>,
        clock_hz: Hertz,
        init_timeout: Duration,
        start_lba: u32,
    ) -> Self {
        let mut cmd_block = CmdBlock::new();
        let mut io_block = DataBlock::new();

        match with_timeout(
            init_timeout,
            StorageDevice::new_sd_card(sdmmc, &mut cmd_block, clock_hz),
        )
        .await
        {
            Err(_elapsed) => Self {
                backend: SdBackend::RamOnly,
                status: SdLogStatus::ram_only(SdFallbackReason::InitTimeout),
                consecutive_errors: 0,
                write_timeout: DEFAULT_WRITE_TIMEOUT,
                io_block,
            },
            Ok(Err(err)) => {
                let reason = map_sdmmc_error(err);
                Self {
                    backend: SdBackend::RamOnly,
                    status: SdLogStatus::ram_only(reason),
                    consecutive_errors: 0,
                    write_timeout: DEFAULT_WRITE_TIMEOUT,
                    io_block,
                }
            }
            Ok(Ok(mut dev)) => {
                let capacity_bytes = dev.card().size();
                let total_sectors = (capacity_bytes / 512).min(u32::MAX as u64) as u32;
                if total_sectors <= start_lba.saturating_add(16) {
                    return Self {
                        backend: SdBackend::RamOnly,
                        status: SdLogStatus::ram_only(SdFallbackReason::CapacityTooSmall),
                        consecutive_errors: 0,
                        write_timeout: DEFAULT_WRITE_TIMEOUT,
                        io_block,
                    };
                }

                // 在 start_lba 写入 RustPilot 黑匣子原始流元数据头，确认介质确实可写
                let data_start_lba = start_lba.saturating_add(1);
                let max_data_sectors = total_sectors.saturating_sub(data_start_lba);
                encode_rpbb_header(&mut io_block, data_start_lba, max_data_sectors);
                match with_timeout(DEFAULT_WRITE_TIMEOUT, dev.write_block(start_lba, &io_block))
                    .await
                {
                    Ok(Ok(())) => Self {
                        backend: SdBackend::Ready {
                            dev,
                            end_lba: total_sectors,
                        },
                        status: SdLogStatus {
                            mode: SdLogMode::SdCard,
                            fallback_reason: SdFallbackReason::None,
                            card_capacity_bytes: capacity_bytes,
                            blocks_written: 0,
                            write_errors: 0,
                            next_lba: data_start_lba,
                        },
                        consecutive_errors: 0,
                        write_timeout: DEFAULT_WRITE_TIMEOUT,
                        io_block,
                    },
                    Ok(Err(err)) => Self {
                        backend: SdBackend::RamOnly,
                        status: SdLogStatus::ram_only(map_sdmmc_error(err)),
                        consecutive_errors: 0,
                        write_timeout: DEFAULT_WRITE_TIMEOUT,
                        io_block,
                    },
                    Err(_elapsed) => Self {
                        backend: SdBackend::RamOnly,
                        status: SdLogStatus::ram_only(SdFallbackReason::InitTimeout),
                        consecutive_errors: 0,
                        write_timeout: DEFAULT_WRITE_TIMEOUT,
                        io_block,
                    },
                }
            }
        }
    }

    /// 按 CUAV X7+ 推荐默认参数（24 MHz / 500 ms 超时 / LBA 2048 起始）初始化
    pub async fn init_default(sdmmc: &'a mut Sdmmc<'d>) -> Self {
        Self::init_or_fallback(
            sdmmc,
            DEFAULT_SD_CLOCK_HZ,
            DEFAULT_INIT_TIMEOUT,
            DEFAULT_RAW_START_LBA,
        )
        .await
    }

    pub const fn mode(&self) -> SdLogMode {
        self.status.mode
    }

    pub const fn is_sd_ready(&self) -> bool {
        matches!(self.status.mode, SdLogMode::SdCard)
    }

    pub const fn status(&self) -> SdLogStatus {
        self.status
    }

    /// 异步写入一个 512 字节 DataFlash 扇区。
    ///
    /// - `SdCard` 模式：带超时执行 IDMA 写盘；连续失败达到阈值时自动降级 `RamOnly`；
    /// - `RamOnly` 模式：立即返回 `false`（零阻塞）。
    pub async fn write_sector_512(&mut self, sector: &[u8; 512]) -> bool {
        let lba = self.status.next_lba;
        let write_timeout = self.write_timeout;

        let capacity_exceeded = matches!(
            &self.backend,
            SdBackend::Ready { end_lba, .. } if lba >= *end_lba
        );
        if capacity_exceeded {
            self.degrade_to_ram_only(SdFallbackReason::CapacityTooSmall);
            return false;
        }

        let res = match &mut self.backend {
            SdBackend::RamOnly => return false,
            SdBackend::Ready { dev, .. } => {
                self.io_block.copy_from_slice(sector);
                with_timeout(write_timeout, dev.write_block(lba, &self.io_block)).await
            }
        };

        match res {
            Ok(Ok(())) => {
                self.consecutive_errors = 0;
                self.status.blocks_written = self.status.blocks_written.saturating_add(1);
                self.status.next_lba = self.status.next_lba.saturating_add(1);
                true
            }
            Ok(Err(_)) | Err(_) => {
                self.status.write_errors = self.status.write_errors.saturating_add(1);
                self.consecutive_errors = self.consecutive_errors.saturating_add(1);
                if self.consecutive_errors >= MAX_CONSECUTIVE_WRITE_ERRORS {
                    self.degrade_to_ram_only(SdFallbackReason::WriteFailureLimit);
                }
                false
            }
        }
    }

    /// 批量拉取并落盘至多 `max_sectors` 个 512B 扇区。
    ///
    /// `pop_sector` 应在极短临界区内调用 `BlackboxStore::drain_block_512` 并立即释放互斥锁，
    /// 保证 SDMMC 异步 DMA 写盘期间绝不持有 `BLACKBOX` 锁，从而避免阻塞 500 Hz 姿态循环。
    pub async fn flush_batch<F, Fut>(&mut self, max_sectors: usize, mut pop_sector: F) -> usize
    where
        F: FnMut() -> Fut,
        Fut: Future<Output = Option<[u8; 512]>>,
    {
        if !self.is_sd_ready() {
            return 0;
        }
        let mut flushed = 0usize;
        while flushed < max_sectors {
            let Some(sector) = pop_sector().await else {
                break;
            };
            if self.write_sector_512(&sector).await {
                flushed += 1;
            } else {
                break;
            }
        }
        flushed
    }

    /// 周期性后台异步落盘主循环（供 `#[embassy_executor::task]` 直接调用）。
    ///
    /// - `SdCard` 模式：每 `poll_interval` 刷出至多 `max_sectors_per_tick` 个 512B 扇区；
    /// - `RamOnly` 模式：低功耗休眠，仅按需调用 `on_ram_only_tick`（例如清空 `sd_stage`），
    ///   同时保持 `BlackboxStore` 片上 RAM 日志持续响应 MAVFTP 下载。
    pub async fn run_flush_loop<F, Fut>(
        &mut self,
        poll_interval: Duration,
        max_sectors_per_tick: usize,
        mut pop_sector: F,
    ) -> !
    where
        F: FnMut() -> Fut,
        Fut: Future<Output = Option<[u8; 512]>>,
    {
        loop {
            if self.is_sd_ready() {
                let _ = self.flush_batch(max_sectors_per_tick, &mut pop_sector).await;
                Timer::after(poll_interval).await;
            } else {
                // RamOnly 降级模式：休眠避免空转占 CPU，片上 RAM 视图继续服务 MAVFTP
                Timer::after(Duration::from_millis(500)).await;
            }
        }
    }

    fn degrade_to_ram_only(&mut self, reason: SdFallbackReason) {
        self.backend = SdBackend::RamOnly;
        self.status.mode = SdLogMode::RamOnly;
        self.status.fallback_reason = reason;
    }
}

fn map_sdmmc_error(err: SdmmcError) -> SdFallbackReason {
    match err {
        SdmmcError::NoCard | SdmmcError::Timeout | SdmmcError::SoftwareTimeout => {
            SdFallbackReason::NoCardOrCmdTimeout
        }
        SdmmcError::UnsupportedCardVersion
        | SdmmcError::UnsupportedCardType
        | SdmmcError::UnsupportedVoltage => SdFallbackReason::CardUnsupported,
        _ => SdFallbackReason::BusError,
    }
}

fn encode_rpbb_header(dst: &mut [u8; 512], data_start_lba: u32, max_data_sectors: u32) {
    dst.fill(0);
    dst[0..8].copy_from_slice(RPBB_HEADER_MAGIC);
    dst[8..12].copy_from_slice(&1u32.to_le_bytes()); // format version = 1
    dst[12..16].copy_from_slice(&data_start_lba.to_le_bytes());
    dst[16..20].copy_from_slice(&max_data_sectors.to_le_bytes());
    dst[20..31].copy_from_slice(b"CUAV-X7Plus");
}
