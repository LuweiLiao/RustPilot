//! 纯 `no_std`、`#![forbid(unsafe_code)]`、零堆分配 FAT32 文件系统驱动。
//!
//! 专为飞控 SDMMC / microSD 卡黑匣子日志与机载 Wasm 脚本存储设计：
//! - 支持标准 MBR 分区表（分区类型 `0x0B` / `0x0C`）以及无分区超级软盘（BPB 位于 LBA 0）
//! - 支持 8.3 短文件名目录遍历与创建（自动生成 `.` 与 `..` 目录项）
//! - 支持 ArduPilot 目录结构 `/APM/LOGS/00000001.BIN` 顺序编号与按 512 字节扇区流式追加（自动跨簇分配并刷新目录项 `file_size`）
//! - 支持多簇文件覆写与读取（例如 `/APM/SCRIPTS/MAIN.WSM`）
//! - 支持日志目录枚举与任意偏移分块读取（MAVLink 日志下载）
//! - 内置 [`format_minimal_fat32`]，可在内存虚拟盘或空白 SD 卡上生成标准兼容 FAT32 卷
//!
//! 本文件单一职责：门面层，定义共享常量、块设备 trait、`Fat32Error` 与 `Fat32Volume`，并重导出公共 API。

mod bpb;
mod create;
mod dir;
mod fat_table;
mod file;
mod format;
mod log_seq;
mod name;
mod reader;
mod subdir;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_reader;

pub use file::Fat32FileHandle;
pub use format::{format_minimal_fat32, format_minimal_fat32_at};
pub use name::{format_83_name, format_log_filename_83, parse_log_filename_83, FatName83};
pub use reader::LogFileEntry;

const SECTOR_SIZE: usize = 512;
const DIR_ENTRY_SIZE: usize = 32;
const DIR_ENTRIES_PER_SECTOR: usize = SECTOR_SIZE / DIR_ENTRY_SIZE;
const FAT_ENTRIES_PER_SECTOR: u32 = (SECTOR_SIZE / 4) as u32;

const FAT32_MASK: u32 = 0x0FFF_FFFF;
const FAT32_EOC_MIN: u32 = 0x0FFF_FFF8;
const FAT32_EOC: u32 = 0x0FFF_FFFF;

const ATTR_VOLUME_ID: u8 = 0x08;
const ATTR_DIRECTORY: u8 = 0x10;
const ATTR_ARCHIVE: u8 = 0x20;
const ATTR_LONG_NAME: u8 = 0x0F;
const ATTR_LONG_NAME_MASK: u8 = 0x3F;

/// 默认 FAT32 日期戳（2026-01-01），确保 Windows/macOS/Linux 直接挂载时不报零日期异常
const DEFAULT_FAT_DATE: u16 = ((2026 - 1980) << 9) | (1 << 5) | 1;
const DEFAULT_FAT_TIME: u16 = 0;

/// 512 字节块设备抽象（供 STM32 SDMMC1 / SPI SD / 内存测试盘统一实现）
pub trait BlockDevice512 {
    type Error;

    fn read_sector(&mut self, lba: u32, buf: &mut [u8; 512]) -> Result<(), Self::Error>;
    fn write_sector(&mut self, lba: u32, buf: &[u8; 512]) -> Result<(), Self::Error>;
}

/// 异步 512 字节块设备抽象（供 STM32H7 `SDMMC1` IDMA 异步落盘任务零阻塞调用）
#[allow(async_fn_in_trait)]
pub trait AsyncBlockDevice512 {
    type Error;

    async fn read_sector(&mut self, lba: u32, buf: &mut [u8; 512]) -> Result<(), Self::Error>;
    async fn write_sector(&mut self, lba: u32, buf: &[u8; 512]) -> Result<(), Self::Error>;
}

/// FAT32 文件系统错误类型
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Fat32Error {
    Io,
    InvalidBootSector,
    NotFat32,
    NotFound,
    NoSpace,
    InvalidName,
    AlreadyExists,
    FileTooLarge,
}

/// 已挂载的纯 `no_std` FAT32 卷句柄
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Fat32Volume {
    partition_lba: u32,
    sectors_per_cluster: u8,
    reserved_sectors: u16,
    num_fats: u8,
    fat_size_sectors: u32,
    total_sectors: u32,
    root_cluster: u32,
    fat_start_lba: u32,
    data_start_lba: u32,
    total_clusters: u32,
    next_free_hint: u32,
}

impl Fat32Volume {
    pub const fn root_cluster(&self) -> u32 {
        self.root_cluster
    }

    pub const fn partition_lba(&self) -> u32 {
        self.partition_lba
    }

    pub const fn sectors_per_cluster(&self) -> u8 {
        self.sectors_per_cluster
    }

    pub const fn bytes_per_cluster(&self) -> u32 {
        (self.sectors_per_cluster as u32) * (SECTOR_SIZE as u32)
    }

    pub const fn total_clusters(&self) -> u32 {
        self.total_clusters
    }

    pub const fn fat_start_lba(&self) -> u32 {
        self.fat_start_lba
    }

    pub const fn data_start_lba(&self) -> u32 {
        self.data_start_lba
    }

    pub const fn reserved_sectors(&self) -> u16 {
        self.reserved_sectors
    }

    pub const fn total_sectors(&self) -> u32 {
        self.total_sectors
    }

    /// 将簇号（`>= 2`）映射为对应数据区首扇区 LBA
    pub fn cluster_to_lba(&self, cluster: u32) -> Option<u32> {
        let max_cluster = 2u32.checked_add(self.total_clusters)?;
        if cluster < 2 || cluster >= max_cluster {
            return None;
        }
        let rel = (cluster - 2).checked_mul(self.sectors_per_cluster as u32)?;
        self.data_start_lba.checked_add(rel)
    }
}
