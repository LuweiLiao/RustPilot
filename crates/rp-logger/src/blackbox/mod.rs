//! 双模式无堆黑匣子存储 `BlackboxStore<const RAM_CAP: usize>`（纯 `no_std`）。
//!
//! 设计架构：
//! 1. **SDMMC 512B 扇区暂存环 (`sd_stage`)**：所有日志记录按整帧写入定长暂存缓冲，
//!    低优先级异步任务通过 [`BlackboxStore::drain_block_512`] 按 512 字节整块刷出至 SDMMC，
//!    完全不阻塞 500 Hz 实时控制环；
//! 2. **片上紧凑 RAM 回退日志视图 (`ram_buf`)**：同步保留从 `0xA3 0x95 0x80`（`FMT` 表）起始的
//!    整帧对齐 `.bin` 字节流，并直接实现 [`rp_ap_compat::mavftp::VirtualFs`]，对外暴露
//!    `/LOGS/00000001.BIN` 与 `/SYS/BOARD.TXT`。即使未插 microSD 卡，Mission Planner / QGC
//!    也可通过 MAVFTP 直接拉取标准 ArduPilot `.bin` 日志并用 `replay-bench` / PlotJuggler 打开。
//!
//! 本文件单一职责：门面层，定义 `BlackboxStore` 结构、构造与板级信息 / Wasm 脚本槽访问。

mod batch;
mod records;
mod ring;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_batch;
#[cfg(test)]
mod tests_ram;
mod vfs;

pub use batch::{ImuBatch, ImuBatchSampler, ISB_ACCEL_MUL, ISB_GYRO_MUL};

use core::fmt;

use crate::DataFlashRing;

/// SDMMC 512 字节扇区暂存环默认容量（32 个扇区 = 16384 字节，覆盖 248 项参数开机头 + SD 卡挂载期零丢包）
const SD_STAGE_CAP: usize = 16384;

/// 虚拟文件 `/SYS/BOARD.TXT` 最大长度
const BOARD_INFO_CAP: usize = 256;

/// 静态片上 Wasm 脚本槽位容量（4 KiB，全零落入 `.bss`）
pub const SCRIPT_MAX_BYTES: usize = 4096;

const DEFAULT_BOARD_INFO: &[u8] =
    b"RustPilot Blackbox VirtualFS\nBoard: CUAV-X7Plus (STM32H743)\nLogFormat: ArduPilot DataFlash .bin\n";

/// 双模式黑匣子存储（SDMMC 512B 扇区刷盘 + 片上 RAM 回退 MAVFTP `.bin` 视图 + 4 KiB 可写 Wasm 脚本槽）
#[derive(Clone)]
pub struct BlackboxStore<const RAM_CAP: usize> {
    sd_stage: DataFlashRing<SD_STAGE_CAP>,
    ram_buf: [u8; RAM_CAP],
    ram_len: usize,
    ram_dropped_bytes: u64,
    board_info: [u8; BOARD_INFO_CAP],
    board_info_len: usize,
    total_records: u64,
    script_buf: [u8; SCRIPT_MAX_BYTES],
    script_len: usize,
    script_write_len: usize,
    script_revision: u32,
    script_dirty: bool,
    /// 下一个 `ISBH.N` 批次序号
    isb_seq: u16,
}

impl<const RAM_CAP: usize> fmt::Debug for BlackboxStore<RAM_CAP> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("BlackboxStore")
            .field("ram_cap", &RAM_CAP)
            .field("ram_len", &self.ram_len)
            .field("ram_dropped_bytes", &self.ram_dropped_bytes)
            .field("sd_pending_bytes", &self.sd_stage.used_bytes())
            .field("sd_dropped_bytes", &self.sd_stage.dropped_bytes())
            .field("total_records", &self.total_records)
            .field("script_len", &self.script_len)
            .field("script_revision", &self.script_revision)
            .field("script_dirty", &self.script_dirty)
            .finish()
    }
}

impl<const RAM_CAP: usize> Default for BlackboxStore<RAM_CAP> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const RAM_CAP: usize> BlackboxStore<RAM_CAP> {
    /// 常量构造函数（全零初始化，确保 `static BLACKBOX` 落入 `.bss` 而非 `.data`，0 Flash 膨胀）
    pub const fn new() -> Self {
        Self {
            sd_stage: DataFlashRing::new(),
            ram_buf: [0u8; RAM_CAP],
            ram_len: 0,
            ram_dropped_bytes: 0,
            board_info: [0u8; BOARD_INFO_CAP],
            board_info_len: 0,
            total_records: 0,
            script_buf: [0u8; SCRIPT_MAX_BYTES],
            script_len: 0,
            script_write_len: 0,
            script_revision: 0,
            script_dirty: false,
            isb_seq: 0,
        }
    }

    /// 设置 `/SYS/BOARD.TXT` 暴露给地面站的硬件与探测诊断信息
    pub fn set_board_info(&mut self, text: &str) {
        let bytes = text.as_bytes();
        let n = bytes.len().min(BOARD_INFO_CAP);
        self.board_info.fill(0);
        self.board_info[..n].copy_from_slice(&bytes[..n]);
        self.board_info_len = n;
    }

    /// 返回 `/SYS/BOARD.TXT` 当前内容（若未显式设置，则返回只读常量默认诊断文本）
    pub fn board_info_bytes(&self) -> &[u8] {
        if self.board_info_len == 0 {
            DEFAULT_BOARD_INFO
        } else {
            &self.board_info[..self.board_info_len]
        }
    }

    /// 返回当前已提交的片上 Wasm 脚本字节切片
    pub fn script_bytes(&self) -> &[u8] {
        &self.script_buf[..self.script_len]
    }

    /// 返回脚本提交修订号（每次 MAVFTP 上传提交、覆写或删除均自增，供 `RustPilotWasmVm` 热重载检测）
    pub const fn script_revision(&self) -> u32 {
        self.script_revision
    }

    /// 当前是否已加载非空 Wasm 脚本
    pub const fn has_script(&self) -> bool {
        self.script_len > 0
    }

    /// 直接写入并提交片上 Wasm 脚本字节（超 4 KiB 返回 `false` 且不修改既有内容）
    pub fn set_script_bytes(&mut self, bytes: &[u8]) -> bool {
        if bytes.len() > SCRIPT_MAX_BYTES {
            return false;
        }
        self.script_buf.fill(0);
        self.script_buf[..bytes.len()].copy_from_slice(bytes);
        self.script_len = bytes.len();
        self.script_write_len = bytes.len();
        self.script_dirty = false;
        self.script_revision = self.script_revision.wrapping_add(1);
        true
    }
}
