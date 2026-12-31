#[cfg(not(feature = "stm32h743"))]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SdLogMode {
    Fat32Card,
    RamOnly,
}

#[cfg(feature = "stm32h743")]
mod hw {
    //! CUAV X7+ (STM32H743II) `SDMMC1` 4-bit 异步 FAT32 黑匣子落盘驱动（v0.6）。
    //!
    //! 硬件引脚映射（严格对齐 `CUAV-X7/hwdef.dat` 与 STM32H743BI AF12）：
    //! - `PC12` = `SDMMC1_CK`
    //! - `PD2`  = `SDMMC1_CMD`
    //! - `PC8`  = `SDMMC1_D0`
    //! - `PC9`  = `SDMMC1_D1`
    //! - `PC10` = `SDMMC1_D2`
    //! - `PC11` = `SDMMC1_D3`
    //! - 内核时钟源：`PLL1_Q = 48 MHz`，4-bit 数据线 24 MHz IDMA（AXI SRAM `0x2400_0000` 4 字节对齐）
    //!
    //! **用户 microSD 卡安全契约**：
    //! - **绝不向未识别介质或 LBA 2048 写任何裸扇区**，彻底保护用户卡上的 MBR、FAT32 分区表与既有文件；
    //! - 自动挂载真实 FAT32 卷（支持 MBR `0x0B`/`0x0C` 分区及无分区超级软盘），按标准 ArduPilot 目录结构
    //!   创建并顺序编号 `/APM/LOGS/NNNNNNNN.BIN`；
    //! - 若未插卡、卡为 exFAT/NTFS 非 FAT32 格式、或出现连续写盘错误，自动优雅降级为 [`SdLogMode::RamOnly`]，
    //!   绝不破坏 SD 卡内容，绝不阻塞 4 kHz / 500 Hz 实时环；地面站仍可通过 MAVFTP 拉取片上 RAM `.bin`。

    #![allow(dead_code)]

    use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};

    use embassy_stm32::interrupt::typelevel::{Binding, SDMMC1 as Sdmmc1Irq};
    use embassy_stm32::peripherals::{PC10, PC11, PC12, PC8, PC9, PD2, SDMMC1};
    use embassy_stm32::sdmmc::sd::{Addressable, Card, CmdBlock, DataBlock, StorageDevice};
    use embassy_stm32::sdmmc::{self, Config as SdmmcConfig, Error as SdmmcError, Sdmmc};
    use embassy_stm32::time::Hertz;
    use embassy_stm32::Peri;
    use embassy_time::{with_timeout, Duration};

    use rp_logger::{AsyncBlockDevice512, Fat32Error, Fat32FileHandle, Fat32Volume};

    /// 默认 SDMMC 数据传输频率（24 MHz = 48 MHz PLL1_Q / 2，兼容所有 SDHC/SDXC）
    pub const DEFAULT_SD_CLOCK_HZ: Hertz = Hertz(24_000_000);

    /// 默认 SD 卡上电探测超时（容忍大容量 SDXC 上电复位）
    pub const DEFAULT_INIT_TIMEOUT: Duration = Duration::from_millis(1200);

    /// 单扇区 512B 读写超时
    pub const DEFAULT_IO_TIMEOUT: Duration = Duration::from_millis(300);

    /// 连续写盘失败达到此阈值后自动降级至 `RamOnly`
    const MAX_CONSECUTIVE_WRITE_ERRORS: u8 = 3;

    /// 每累积写盘 8 个扇区（4 KiB）刷新一次目录项 `file_size`，兼顾掉电安全与降低目录扇区擦写磨损
    const DIR_SYNC_EVERY_SECTORS: u32 = 8;

    // ============================================================================
    // 全局零锁可观测遥测（供 USB 控制台、BOOT_REPORT 与 MAVLink 读取）
    // ============================================================================

    /// 0 = 未初始化, 1 = FAT32 挂载就绪, 2 = RamOnly 降级
    pub static SD_MODE_CODE: AtomicU8 = AtomicU8::new(0);
    pub static SD_FALLBACK_CODE: AtomicU8 = AtomicU8::new(0);
    pub static SD_CAPACITY_MB: AtomicU32 = AtomicU32::new(0);
    pub static SD_PART_LBA: AtomicU32 = AtomicU32::new(0);
    pub static SD_CLUSTER_BYTES: AtomicU32 = AtomicU32::new(0);
    pub static SD_LOG_FILE_NUM: AtomicU32 = AtomicU32::new(0);
    pub static SD_BLOCKS_WRITTEN: AtomicU32 = AtomicU32::new(0);
    pub static SD_WRITE_ERRORS: AtomicU32 = AtomicU32::new(0);

    /// 黑匣子存储运行模式
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum SdLogMode {
        /// SDMMC1 4-bit 卡已成功挂载 FAT32 并打开 `/APM/LOGS/NNNNNNNN.BIN`
        Fat32Card,
        /// 无卡、非 FAT32 或总线错误，优雅降级为纯片上 RAM 黑匣子（对 SD 卡零写入）
        RamOnly,
    }

    /// 降级至 `RamOnly` 的具体原因
    #[repr(u8)]
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum SdFallbackReason {
        None = 0,
        NoCardOrCmdTimeout = 1,
        InitTimeout = 2,
        CardUnsupported = 3,
        BusError = 4,
        NotFat32 = 5,
        InvalidBootSector = 6,
        FsNoSpace = 7,
        FsIoError = 8,
        WriteFailureLimit = 9,
    }

    impl SdFallbackReason {
        pub const fn from_u8(v: u8) -> Self {
            match v {
                0 => Self::None,
                1 => Self::NoCardOrCmdTimeout,
                2 => Self::InitTimeout,
                3 => Self::CardUnsupported,
                4 => Self::BusError,
                5 => Self::NotFat32,
                6 => Self::InvalidBootSector,
                7 => Self::FsNoSpace,
                8 => Self::FsIoError,
                9 => Self::WriteFailureLimit,
                _ => Self::BusError,
            }
        }

        pub const fn short_label(self) -> &'static str {
            match self {
                Self::None => "OK",
                Self::NoCardOrCmdTimeout => "NoCard",
                Self::InitTimeout => "Timeout",
                Self::CardUnsupported => "UnsupCard",
                Self::BusError => "BusErr",
                Self::NotFat32 => "NotFat32",
                Self::InvalidBootSector => "BadVBR",
                Self::FsNoSpace => "NoSpace",
                Self::FsIoError => "FsIO",
                Self::WriteFailureLimit => "WrLimit",
            }
        }
    }

    /// 运行期可观测状态快照
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub struct SdLogStatus {
        pub mode: SdLogMode,
        pub fallback_reason: SdFallbackReason,
        pub card_capacity_bytes: u64,
        pub partition_lba: u32,
        pub cluster_bytes: u32,
        pub log_file_num: u32,
        pub blocks_written: u32,
        pub write_errors: u32,
    }

    impl SdLogStatus {
        pub const fn ram_only(reason: SdFallbackReason) -> Self {
            Self {
                mode: SdLogMode::RamOnly,
                fallback_reason: reason,
                card_capacity_bytes: 0,
                partition_lba: 0,
                cluster_bytes: 0,
                log_file_num: 0,
                blocks_written: 0,
                write_errors: 0,
            }
        }
    }

    /// 按 CUAV X7+ 固定 4-bit 引脚构造 `SDMMC1` 控制器（`PC12=CK, PD2=CMD, PC8..PC11=D0..D3`）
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

    /// `StorageDevice` → `rp_logger::AsyncBlockDevice512` 零拷贝 4 字节对齐 IDMA 适配器
    struct SdmmcFatAdapter<'a, 'd> {
        dev: StorageDevice<'a, 'd, Card>,
        io_block: DataBlock,
        io_timeout: Duration,
    }

    impl AsyncBlockDevice512 for SdmmcFatAdapter<'_, '_> {
        type Error = ();

        async fn read_sector(&mut self, lba: u32, buf: &mut [u8; 512]) -> Result<(), Self::Error> {
            match with_timeout(
                self.io_timeout,
                self.dev.read_block(lba, &mut self.io_block),
            )
            .await
            {
                Ok(Ok(())) => {
                    buf.copy_from_slice(&*self.io_block);
                    Ok(())
                }
                _ => Err(()),
            }
        }

        async fn write_sector(&mut self, lba: u32, buf: &[u8; 512]) -> Result<(), Self::Error> {
            self.io_block.copy_from_slice(buf);
            match with_timeout(self.io_timeout, self.dev.write_block(lba, &self.io_block)).await {
                Ok(Ok(())) => Ok(()),
                _ => Err(()),
            }
        }
    }

    #[allow(clippy::large_enum_variant)]
    enum SdBackend<'a, 'd> {
        Fat32 {
            adapter: SdmmcFatAdapter<'a, 'd>,
            vol: Fat32Volume,
            logs_cluster: u32,
            log_file: Fat32FileHandle,
            dirty_sectors: u32,
        },
        RamOnly,
    }

    /// CUAV X7+ `SDMMC1` 异步 FAT32 黑匣子落盘会话
    #[allow(missing_debug_implementations)]
    pub struct SdLogSession<'a, 'd> {
        backend: SdBackend<'a, 'd>,
        status: SdLogStatus,
        consecutive_errors: u8,
    }

    impl<'a, 'd> SdLogSession<'a, 'd> {
        /// 探测 4-bit microSD 卡、只读校验并挂载标准 FAT32 卷、创建 `/APM/LOGS/NNNNNNNN.BIN`。
        /// 若卡未插入、非 FAT32 格式（例如 exFAT）或读写超时，立即零写入安全降级至 `RamOnly`。
        pub async fn init_fat32(
            sdmmc: &'a mut Sdmmc<'d>,
            clock_hz: Hertz,
            init_timeout: Duration,
        ) -> Self {
            let mut cmd_block = CmdBlock::new();

            let dev = match with_timeout(
                init_timeout,
                StorageDevice::new_sd_card(sdmmc, &mut cmd_block, clock_hz),
            )
            .await
            {
                Err(_elapsed) => return Self::make_ram_only(SdFallbackReason::InitTimeout, 0),
                Ok(Err(err)) => return Self::make_ram_only(map_sdmmc_error(err), 0),
                Ok(Ok(d)) => d,
            };

            let capacity_bytes = dev.card().size();
            let mut adapter = SdmmcFatAdapter {
                dev,
                io_block: DataBlock::new(),
                io_timeout: DEFAULT_IO_TIMEOUT,
            };

            // 1. 纯只读挂载 FAT32 卷（MBR 0x0B/0x0C 或超级软盘），非 FAT32 立即退出且零写入
            let mut vol = match Fat32Volume::mount_async(&mut adapter).await {
                Ok(v) => v,
                Err(err) => return Self::make_ram_only(map_fat32_error(err), capacity_bytes),
            };

            // 2. 创建或复用标准 ArduPilot 日志目录 `/APM/LOGS`
            let apm_clus = match vol
                .ensure_dir_async(&mut adapter, vol.root_cluster(), "APM")
                .await
            {
                Ok(c) => c,
                Err(err) => return Self::make_ram_only(map_fat32_error(err), capacity_bytes),
            };
            let logs_clus = match vol.ensure_dir_async(&mut adapter, apm_clus, "LOGS").await {
                Ok(c) => c,
                Err(err) => return Self::make_ram_only(map_fat32_error(err), capacity_bytes),
            };

            // 3. 扫描已有日志文件获取下一个递增编号并新建空 `.BIN`
            let (log_num, log_name) =
                match vol.next_log_filename_async(&mut adapter, logs_clus).await {
                    Ok(pair) => pair,
                    Err(err) => return Self::make_ram_only(map_fat32_error(err), capacity_bytes),
                };
            let log_file = match vol
                .create_empty_file_async(&mut adapter, logs_clus, log_name)
                .await
            {
                Ok(h) => h,
                Err(err) => return Self::make_ram_only(map_fat32_error(err), capacity_bytes),
            };

            let status = SdLogStatus {
                mode: SdLogMode::Fat32Card,
                fallback_reason: SdFallbackReason::None,
                card_capacity_bytes: capacity_bytes,
                partition_lba: vol.partition_lba(),
                cluster_bytes: vol.bytes_per_cluster(),
                log_file_num: log_num,
                blocks_written: 0,
                write_errors: 0,
            };
            publish_atomics(&status);

            Self {
                backend: SdBackend::Fat32 {
                    adapter,
                    vol,
                    logs_cluster: logs_clus,
                    log_file,
                    dirty_sectors: 0,
                },
                status,
                consecutive_errors: 0,
            }
        }

        /// 按 CUAV X7+ 默认参数（24 MHz / 1.2 s 超时）初始化真实 FAT32 日志会话
        pub async fn init_default(sdmmc: &'a mut Sdmmc<'d>) -> Self {
            Self::init_fat32(sdmmc, DEFAULT_SD_CLOCK_HZ, DEFAULT_INIT_TIMEOUT).await
        }

        fn make_ram_only(reason: SdFallbackReason, capacity_bytes: u64) -> Self {
            let mut status = SdLogStatus::ram_only(reason);
            status.card_capacity_bytes = capacity_bytes;
            publish_atomics(&status);
            Self {
                backend: SdBackend::RamOnly,
                status,
                consecutive_errors: 0,
            }
        }

        pub const fn mode(&self) -> SdLogMode {
            self.status.mode
        }

        pub const fn is_sd_ready(&self) -> bool {
            matches!(self.status.mode, SdLogMode::Fat32Card)
        }

        pub const fn status(&self) -> SdLogStatus {
            self.status
        }

        /// 异步向 `/APM/LOGS/NNNNNNNN.BIN` 追加一个 512 字节 DataFlash 扇区。
        pub async fn write_sector_512(&mut self, sector: &[u8; 512]) -> bool {
            let res = match &mut self.backend {
                SdBackend::RamOnly => return false,
                SdBackend::Fat32 {
                    adapter,
                    vol,
                    log_file,
                    dirty_sectors,
                    ..
                } => {
                    let will_sync =
                        *dirty_sectors + 1 >= DIR_SYNC_EVERY_SECTORS || log_file.file_size() == 0;
                    let r = vol
                        .append_sector_async(adapter, log_file, sector, will_sync)
                        .await;
                    if r.is_ok() {
                        if will_sync {
                            *dirty_sectors = 0;
                        } else {
                            *dirty_sectors += 1;
                        }
                    }
                    r
                }
            };

            match res {
                Ok(()) => {
                    self.consecutive_errors = 0;
                    self.status.blocks_written = self.status.blocks_written.saturating_add(1);
                    SD_BLOCKS_WRITTEN.store(self.status.blocks_written, Ordering::Relaxed);
                    true
                }
                Err(_) => {
                    self.status.write_errors = self.status.write_errors.saturating_add(1);
                    SD_WRITE_ERRORS.store(self.status.write_errors, Ordering::Relaxed);
                    self.consecutive_errors = self.consecutive_errors.saturating_add(1);
                    if self.consecutive_errors >= MAX_CONSECUTIVE_WRITE_ERRORS {
                        self.degrade_to_ram_only(SdFallbackReason::WriteFailureLimit);
                    }
                    false
                }
            }
        }

        /// 周期性同步未落盘的目录项 `file_size`（保证随时断电/拔卡时文件长度准确）
        pub async fn sync_metadata_if_dirty(&mut self) {
            if let SdBackend::Fat32 {
                adapter,
                vol,
                log_file,
                dirty_sectors,
                ..
            } = &mut self.backend
            {
                if *dirty_sectors > 0 && vol.sync_file_async(adapter, log_file).await.is_ok() {
                    *dirty_sectors = 0;
                }
            }
        }

        /// 尝试从已挂载 FAT32 卡读取 `/APM/SCRIPTS/MAIN.WSM`（若不存在返回 `None`，绝不创建或修改文件）
        pub async fn try_read_boot_wasm_script(&mut self, dst: &mut [u8]) -> Option<usize> {
            let SdBackend::Fat32 { adapter, vol, .. } = &mut self.backend else {
                return None;
            };
            // 只读检查：先通过 read_file_async 依赖已有目录，不新建 SCRIPTS 目录
            let apm = vol
                .ensure_dir_async(adapter, vol.root_cluster(), "APM")
                .await
                .ok()?;
            let scripts = vol.ensure_dir_async(adapter, apm, "SCRIPTS").await.ok()?;
            vol.read_file_async(adapter, scripts, "MAIN.WSM", dst)
                .await
                .ok()
        }

        fn degrade_to_ram_only(&mut self, reason: SdFallbackReason) {
            self.backend = SdBackend::RamOnly;
            self.status.mode = SdLogMode::RamOnly;
            self.status.fallback_reason = reason;
            publish_atomics(&self.status);
        }
    }

    fn publish_atomics(st: &SdLogStatus) {
        SD_MODE_CODE.store(
            match st.mode {
                SdLogMode::Fat32Card => 1,
                SdLogMode::RamOnly => 2,
            },
            Ordering::Relaxed,
        );
        SD_FALLBACK_CODE.store(st.fallback_reason as u8, Ordering::Relaxed);
        SD_CAPACITY_MB.store(
            (st.card_capacity_bytes / (1024 * 1024)) as u32,
            Ordering::Relaxed,
        );
        SD_PART_LBA.store(st.partition_lba, Ordering::Relaxed);
        SD_CLUSTER_BYTES.store(st.cluster_bytes, Ordering::Relaxed);
        SD_LOG_FILE_NUM.store(st.log_file_num, Ordering::Relaxed);
        SD_BLOCKS_WRITTEN.store(st.blocks_written, Ordering::Relaxed);
        SD_WRITE_ERRORS.store(st.write_errors, Ordering::Relaxed);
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

    fn map_fat32_error(err: Fat32Error) -> SdFallbackReason {
        match err {
            Fat32Error::NotFat32 => SdFallbackReason::NotFat32,
            Fat32Error::InvalidBootSector => SdFallbackReason::InvalidBootSector,
            Fat32Error::NoSpace | Fat32Error::FileTooLarge => SdFallbackReason::FsNoSpace,
            _ => SdFallbackReason::FsIoError,
        }
    }
}
#[cfg(feature = "stm32h743")]
pub use hw::*;
