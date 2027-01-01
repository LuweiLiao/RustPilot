//! 掉电安全 A/B 双槽参数持久化日志引擎（`no_std` / 零堆分配 / 零不安全代码）。
//!
//! ## 槽位二进制帧格式（全字段小端序 Little-Endian）
//!
//! ```text
//! Offset | Size | Field
//! -------+------+------------------------------------------------------
//! 0      | 4    | magic: [u8; 4] = *b"RPP1"
//! 4      | 2    | schema_version: u16 (= 1)
//! 6      | 4    | seq: u32 (单调递增序号，从 1 开始)
//! 10     | 2    | count: u16 (参数记录条数)
//! 12     | 20*N | records[N]: 每条 (name: [u8; 16] 零填充ASCII, value_ap: f32 LE)
//! 12+20N | 4    | crc32: u32 (对 [0 .. 12+20N] 全部字节计算 IEEE CRC32)
//! ```
//!
//! ## 掉电安全保证
//! - `save` 总是先完整校验 A/B 两槽 CRC32，仅向“无效槽”或“较旧槽”顺序写入 `seq + 1` 新帧，
//!   绝对不触碰当前最新的有效槽。
//! - 整个帧的 `crc32` 在末尾写入；写入中途任意字节断电都会导致目标槽 CRC32 校验失败，
//!   下次启动 `load` 自动无缝回退到另一张完整有效的槽。
//! - 全程使用 ≤ 32 字节栈缓冲区流式读写与流式 CRC32 计算，严禁大栈数组或堆分配。

mod core_slot;
mod ext_slot;
mod storage;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod v2_tests;

pub use core_slot::ParamStorage;
pub use ext_slot::ExtendedParamStorage;
pub use storage::{
    ByteStorage, JournalError, LoadReport, SaveReport, SlotId, SlotPair, SlotSummary,
};

use crate::EXTENDED_PARAM_COUNT;

/// 槽位帧魔数 `"RPP1"` (RustPilot Params v1)
pub const SLOT_MAGIC: [u8; 4] = *b"RPP1";

/// 当前二进制格式版本号
pub const SCHEMA_VERSION: u16 = 1;

/// 帧头字节数：`magic(4) + schema_version(2) + seq(4) + count(2)`
pub const HEADER_LEN: usize = 12;

/// 单条参数记录名称长度（与 ArduPilot / MAVLink 16 字节上限对齐）
pub const RECORD_NAME_LEN: usize = 16;

/// 单条参数记录字节数：`name(16) + ap_value_f32_le(4)`
pub const RECORD_LEN: usize = RECORD_NAME_LEN + 4;

/// 帧尾 IEEE CRC32 字节数
pub const CRC_LEN: usize = 4;

/// 扩展参数使用每个 16 KiB 核心槽的后 8 KiB，记录 `(index:u16, value:f32)`。
pub const EXTENDED_SLOT_A_OFFSET: usize = 8192;
pub const EXTENDED_SLOT_B_OFFSET: usize = 24_576;
pub const EXTENDED_SLOT_SIZE: usize = 8192;
pub const EXTENDED_HEADER_LEN: usize = 12;
pub const EXTENDED_RECORD_LEN: usize = 6;
pub const EXTENDED_MAGIC: [u8; 4] = *b"RPE1";
pub const EXTENDED_SCHEMA_VERSION: u16 = 1;
pub const EXTENDED_FRAME_LEN: usize =
    EXTENDED_HEADER_LEN + EXTENDED_PARAM_COUNT * EXTENDED_RECORD_LEN + CRC_LEN;
pub const FRAM_32K_EXT_SLOT_A_OFFSET: usize = EXTENDED_SLOT_A_OFFSET;
pub const FRAM_32K_EXT_SLOT_B_OFFSET: usize = EXTENDED_SLOT_B_OFFSET;
pub const CURRENT_EXT_FRAME_LEN: usize = EXTENDED_FRAME_LEN;

/// 通用默认 A/B 槽位布局（每槽 8 KiB，共 16 KiB，可容纳 408 条参数）
pub const DEFAULT_SLOT_A_OFFSET: usize = 0;
pub const DEFAULT_SLOT_B_OFFSET: usize = 8192;
pub const DEFAULT_SLOT_SIZE: usize = 8192;

/// CUAV X7+ 32 KiB FRAM (`FM25V02A`) 推荐 A/B 槽位布局（每槽 16 KiB，可容纳 818 条参数）
pub const FRAM_32K_SLOT_A_OFFSET: usize = 0;
pub const FRAM_32K_SLOT_B_OFFSET: usize = 16_384;
pub const FRAM_32K_SLOT_SIZE: usize = 16_384;

/// 当前 252 项参数表完整单帧字节数（12B 头 + 252×20B 记录 + 4B CRC32 = 5056B）
pub const CURRENT_FRAME_LEN: usize = HEADER_LEN + crate::PARAM_TABLE.len() * RECORD_LEN + CRC_LEN;

const _: () = assert!(CURRENT_FRAME_LEN == 5056);
const _: () = assert!(CURRENT_FRAME_LEN <= DEFAULT_SLOT_SIZE);
const _: () = assert!(CURRENT_FRAME_LEN <= FRAM_32K_SLOT_SIZE);
const _: () = assert!(FRAM_32K_SLOT_A_OFFSET + CURRENT_FRAME_LEN <= FRAM_32K_EXT_SLOT_A_OFFSET);
const _: () = assert!(FRAM_32K_EXT_SLOT_A_OFFSET + CURRENT_EXT_FRAME_LEN <= FRAM_32K_SLOT_B_OFFSET);
const _: () = assert!(FRAM_32K_SLOT_B_OFFSET + CURRENT_FRAME_LEN <= FRAM_32K_EXT_SLOT_B_OFFSET);
const _: () = assert!(FRAM_32K_EXT_SLOT_B_OFFSET + CURRENT_EXT_FRAME_LEN <= 32 * 1024);

pub mod v2_log;
pub use v2_log::{
    detect_foreign_nv_layout, fnv1a_32, ForeignNvKind, V2Bank, V2Journal, V2Record, V2_TOMBSTONE,
    V2_VALID,
};
