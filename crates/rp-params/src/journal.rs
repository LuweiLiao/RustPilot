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

use crate::{crc32_ieee_update, CoreParams, ExtendedParams, EXTENDED_PARAM_COUNT};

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

/// 面向任意非易失字节存储设备的零依赖抽象（FRAM / EEPROM / Flash 映射 / 内存测试桩）
pub trait ByteStorage {
    type Error;

    /// 从字节偏移 `offset` 处读取 `buf.len()` 字节
    fn read(&mut self, offset: usize, buf: &mut [u8]) -> Result<(), Self::Error>;

    /// 向字节偏移 `offset` 处写入 `data` 全部字节
    fn write(&mut self, offset: usize, data: &[u8]) -> Result<(), Self::Error>;
}

/// A/B 双槽标识
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SlotId {
    A,
    B,
}

/// 单个有效槽的摘要元数据
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SlotSummary {
    pub slot: SlotId,
    pub schema_version: u16,
    pub seq: u32,
    pub record_count: u16,
}

/// A/B 双槽同步校验结果
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct SlotPair {
    pub slot_a: Option<SlotSummary>,
    pub slot_b: Option<SlotSummary>,
}

/// 参数加载结果报告
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct LoadReport {
    /// 最终选中的有效槽
    pub slot: SlotId,
    /// 选中槽的序列号
    pub seq: u32,
    /// 槽中记录总数
    pub record_count: u16,
    /// 成功通过 `set_ap_by_name` 恢复的参数条数
    pub applied: u16,
    /// 被忽略的未知旧参数或越界条目数
    pub ignored: u16,
}

/// 参数保存结果报告
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SaveReport {
    /// 本次写入的目标槽
    pub slot: SlotId,
    /// 本次写入的新序列号
    pub seq: u32,
    /// 本次写入总字节数（含帧头、记录体与 CRC32）
    pub bytes_written: usize,
}

/// 参数持久化操作错误
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum JournalError<E> {
    /// 底层字节存储读写失败
    Storage(E),
    /// A/B 两槽均为空白或校验失败
    NoValidSlot,
    /// 配置的 `slot_size` 不足以容纳当前参数表完整帧
    SlotTooSmall,
}

/// 掉电安全 A/B 双槽参数持久化引擎
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ParamStorage {
    slot_a_offset: usize,
    slot_b_offset: usize,
    slot_size: usize,
}

/// 扩展参数的紧凑 A/B 日志。参数名来自固件内置目录，FRAM 只保存索引和值。
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ExtendedParamStorage {
    slot_a_offset: usize,
    slot_b_offset: usize,
    slot_size: usize,
}

impl Default for ExtendedParamStorage {
    fn default() -> Self {
        Self::for_fram_32k()
    }
}

impl ExtendedParamStorage {
    pub const fn for_fram_32k() -> Self {
        Self {
            slot_a_offset: EXTENDED_SLOT_A_OFFSET,
            slot_b_offset: EXTENDED_SLOT_B_OFFSET,
            slot_size: EXTENDED_SLOT_SIZE,
        }
    }

    pub fn save<S: ByteStorage>(
        &self,
        store: &mut S,
        params: &ExtendedParams,
    ) -> Result<SaveReport, JournalError<S::Error>> {
        if EXTENDED_FRAME_LEN > self.slot_size {
            return Err(JournalError::SlotTooSmall);
        }
        let a = self.validate_slot(store, SlotId::A)?;
        let b = self.validate_slot(store, SlotId::B)?;
        let (slot, seq) = match (a, b) {
            (Some(a), Some(b)) if a.seq >= b.seq => (SlotId::B, a.seq.wrapping_add(1)),
            (Some(_a), Some(b)) => (SlotId::A, b.seq.wrapping_add(1)),
            (Some(a), None) => (SlotId::B, a.seq.wrapping_add(1)),
            (None, Some(b)) => (SlotId::A, b.seq.wrapping_add(1)),
            (None, None) => (SlotId::A, 1),
        };
        let mut header = [0u8; EXTENDED_HEADER_LEN];
        header[0..4].copy_from_slice(&EXTENDED_MAGIC);
        header[4..6].copy_from_slice(&EXTENDED_SCHEMA_VERSION.to_le_bytes());
        header[6..10].copy_from_slice(&seq.to_le_bytes());
        header[10..12].copy_from_slice(&(EXTENDED_PARAM_COUNT as u16).to_le_bytes());
        let mut cursor = self.offset(slot);
        store
            .write(cursor, &header)
            .map_err(JournalError::Storage)?;
        cursor += EXTENDED_HEADER_LEN;
        let mut crc = crc32_ieee_update(0xFFFF_FFFF, &header);
        let mut record = [0u8; EXTENDED_RECORD_LEN];
        for index in 0..EXTENDED_PARAM_COUNT {
            record[0..2].copy_from_slice(&(index as u16).to_le_bytes());
            let value = params.get_ap_by_index(index).map(|(_, v)| v).unwrap_or(0.0);
            record[2..6].copy_from_slice(&value.to_le_bytes());
            store
                .write(cursor, &record)
                .map_err(JournalError::Storage)?;
            cursor += EXTENDED_RECORD_LEN;
            crc = crc32_ieee_update(crc, &record);
        }
        store
            .write(cursor, &(!crc).to_le_bytes())
            .map_err(JournalError::Storage)?;
        Ok(SaveReport {
            slot,
            seq,
            bytes_written: EXTENDED_FRAME_LEN,
        })
    }

    pub fn load<S: ByteStorage>(
        &self,
        store: &mut S,
        params: &mut ExtendedParams,
    ) -> Result<LoadReport, JournalError<S::Error>> {
        let a = self.validate_slot(store, SlotId::A)?;
        let b = self.validate_slot(store, SlotId::B)?;
        let winner = match (a, b) {
            (Some(a), Some(b)) if a.seq >= b.seq => a,
            (Some(_), Some(b)) => b,
            (Some(a), None) => a,
            (None, Some(b)) => b,
            (None, None) => return Err(JournalError::NoValidSlot),
        };
        let mut loaded = ExtendedParams::default();
        let mut cursor = self.offset(winner.slot) + EXTENDED_HEADER_LEN;
        let mut record = [0u8; EXTENDED_RECORD_LEN];
        let mut applied = 0u16;
        for _ in 0..winner.record_count {
            store
                .read(cursor, &mut record)
                .map_err(JournalError::Storage)?;
            cursor += EXTENDED_RECORD_LEN;
            let index = u16::from_le_bytes([record[0], record[1]]) as usize;
            let value = f32::from_le_bytes([record[2], record[3], record[4], record[5]]);
            if loaded.set_ap_by_index(index, value).is_ok() {
                applied = applied.saturating_add(1);
            }
        }
        *params = loaded;
        Ok(LoadReport {
            slot: winner.slot,
            seq: winner.seq,
            record_count: winner.record_count,
            applied,
            ignored: winner.record_count.saturating_sub(applied),
        })
    }

    #[inline]
    const fn offset(&self, slot: SlotId) -> usize {
        match slot {
            SlotId::A => self.slot_a_offset,
            SlotId::B => self.slot_b_offset,
        }
    }

    fn validate_slot<S: ByteStorage>(
        &self,
        store: &mut S,
        slot: SlotId,
    ) -> Result<Option<SlotSummary>, JournalError<S::Error>> {
        let mut header = [0u8; EXTENDED_HEADER_LEN];
        store
            .read(self.offset(slot), &mut header)
            .map_err(JournalError::Storage)?;
        if header[0..4] != EXTENDED_MAGIC
            || u16::from_le_bytes([header[4], header[5]]) != EXTENDED_SCHEMA_VERSION
        {
            return Ok(None);
        }
        let count = u16::from_le_bytes([header[10], header[11]]) as usize;
        let frame_len = EXTENDED_HEADER_LEN + count * EXTENDED_RECORD_LEN + CRC_LEN;
        if count != EXTENDED_PARAM_COUNT || frame_len > self.slot_size {
            return Ok(None);
        }
        let mut crc = crc32_ieee_update(0xFFFF_FFFF, &header);
        let mut record = [0u8; EXTENDED_RECORD_LEN];
        let mut cursor = self.offset(slot) + EXTENDED_HEADER_LEN;
        for _ in 0..count {
            store
                .read(cursor, &mut record)
                .map_err(JournalError::Storage)?;
            cursor += EXTENDED_RECORD_LEN;
            crc = crc32_ieee_update(crc, &record);
        }
        let mut tail = [0u8; CRC_LEN];
        store
            .read(cursor, &mut tail)
            .map_err(JournalError::Storage)?;
        if u32::from_le_bytes(tail) != !crc {
            return Ok(None);
        }
        Ok(Some(SlotSummary {
            slot,
            schema_version: EXTENDED_SCHEMA_VERSION,
            seq: u32::from_le_bytes([header[6], header[7], header[8], header[9]]),
            record_count: count as u16,
        }))
    }
}

impl Default for ParamStorage {
    fn default() -> Self {
        Self::new(
            DEFAULT_SLOT_A_OFFSET,
            DEFAULT_SLOT_B_OFFSET,
            DEFAULT_SLOT_SIZE,
        )
    }
}

impl ParamStorage {
    /// 使用自定义 A/B 槽偏移与单槽容量构造持久化引擎
    pub const fn new(slot_a_offset: usize, slot_b_offset: usize, slot_size: usize) -> Self {
        Self {
            slot_a_offset,
            slot_b_offset,
            slot_size,
        }
    }

    /// 构造适配 32 KiB FRAM (`FM25V02A`) 的 A/B 双槽配置（A=0..16K, B=16K..32K）
    pub const fn for_fram_32k() -> Self {
        Self::new(
            FRAM_32K_SLOT_A_OFFSET,
            FRAM_32K_SLOT_B_OFFSET,
            FRAM_32K_SLOT_SIZE,
        )
    }

    /// 计算存储 `param_count` 条参数记录所需的总帧长（字节）
    pub const fn frame_len(param_count: usize) -> usize {
        HEADER_LEN + param_count * RECORD_LEN + CRC_LEN
    }

    #[inline]
    const fn slot_offset(&self, slot: SlotId) -> usize {
        match slot {
            SlotId::A => self.slot_a_offset,
            SlotId::B => self.slot_b_offset,
        }
    }

    /// 扫描并完整校验 A/B 两槽（含全帧 IEEE CRC32），返回两槽各自的有效摘要
    pub fn inspect_slots<S: ByteStorage>(
        &self,
        store: &mut S,
    ) -> Result<SlotPair, JournalError<S::Error>> {
        let slot_a = self.validate_slot(store, SlotId::A)?;
        let slot_b = self.validate_slot(store, SlotId::B)?;
        Ok(SlotPair { slot_a, slot_b })
    }

    /// 将 `params` 写入较旧或无效槽（序列号递增 `seq + 1`），保证断电时另一槽完整可读
    pub fn save<S: ByteStorage>(
        &self,
        store: &mut S,
        params: &CoreParams,
    ) -> Result<SaveReport, JournalError<S::Error>> {
        let param_count = CoreParams::param_count();
        let total_len = match param_count
            .checked_mul(RECORD_LEN)
            .and_then(|body| body.checked_add(HEADER_LEN + CRC_LEN))
        {
            Some(n) if n <= self.slot_size && param_count <= u16::MAX as usize => n,
            _ => return Err(JournalError::SlotTooSmall),
        };

        let slots = self.inspect_slots(store)?;
        let (target_slot, next_seq) = match (slots.slot_a, slots.slot_b) {
            (Some(a), Some(b)) => {
                if a.seq >= b.seq {
                    (SlotId::B, a.seq.wrapping_add(1))
                } else {
                    (SlotId::A, b.seq.wrapping_add(1))
                }
            }
            (Some(a), None) => (SlotId::B, a.seq.wrapping_add(1)),
            (None, Some(b)) => (SlotId::A, b.seq.wrapping_add(1)),
            (None, None) => (SlotId::A, 1),
        };

        let base = self.slot_offset(target_slot);
        let mut cursor = base;

        // 1. 构造并写入 12 字节帧头
        let mut hdr = [0u8; HEADER_LEN];
        hdr[0..4].copy_from_slice(&SLOT_MAGIC);
        hdr[4..6].copy_from_slice(&SCHEMA_VERSION.to_le_bytes());
        hdr[6..10].copy_from_slice(&next_seq.to_le_bytes());
        hdr[10..12].copy_from_slice(&(param_count as u16).to_le_bytes());

        store.write(cursor, &hdr).map_err(JournalError::Storage)?;
        cursor += HEADER_LEN;
        let mut crc_state = crc32_ieee_update(0xFFFF_FFFF, &hdr);

        // 2. 逐条写入 20 字节参数记录（零堆分配，20B 栈缓冲）
        let mut rec = [0u8; RECORD_LEN];
        for idx in 0..param_count {
            if let Some((meta, ap_val)) = params.get_ap_by_index(idx) {
                rec.fill(0);
                let name_bytes = meta.ap_name.as_bytes();
                let copy_len = name_bytes.len().min(RECORD_NAME_LEN);
                rec[..copy_len].copy_from_slice(&name_bytes[..copy_len]);
                rec[RECORD_NAME_LEN..RECORD_LEN].copy_from_slice(&ap_val.to_le_bytes());

                store.write(cursor, &rec).map_err(JournalError::Storage)?;
                cursor += RECORD_LEN;
                crc_state = crc32_ieee_update(crc_state, &rec);
            }
        }

        // 3. 最后写入 4 字节 IEEE CRC32 作为原子提交点
        let crc = !crc_state;
        store
            .write(cursor, &crc.to_le_bytes())
            .map_err(JournalError::Storage)?;

        Ok(SaveReport {
            slot: target_slot,
            seq: next_seq,
            bytes_written: total_len,
        })
    }

    /// 校验 A/B 两槽 CRC32，选择 `seq` 更大的有效槽恢复到 `params`。
    ///
    /// - 对未知旧参数自动忽略（计入 `LoadReport::ignored`）
    /// - 对新版本固件新增而存储中缺失的参数保留 `CoreParams::default()` 默认值
    /// - 若两槽均无效，返回 `Err(JournalError::NoValidSlot)` 且不修改 `params`
    pub fn load<S: ByteStorage>(
        &self,
        store: &mut S,
        params: &mut CoreParams,
    ) -> Result<LoadReport, JournalError<S::Error>> {
        let slots = self.inspect_slots(store)?;
        let winner = match (slots.slot_a, slots.slot_b) {
            (Some(a), Some(b)) => {
                if a.seq >= b.seq {
                    a
                } else {
                    b
                }
            }
            (Some(a), None) => a,
            (None, Some(b)) => b,
            (None, None) => return Err(JournalError::NoValidSlot),
        };

        let mut loaded = CoreParams::default();
        let mut applied: u16 = 0;
        let mut ignored: u16 = 0;

        let mut cursor = self.slot_offset(winner.slot) + HEADER_LEN;
        let mut rec = [0u8; RECORD_LEN];
        for _ in 0..winner.record_count {
            store
                .read(cursor, &mut rec)
                .map_err(JournalError::Storage)?;
            cursor += RECORD_LEN;

            let name_raw = &rec[..RECORD_NAME_LEN];
            let name_len = name_raw
                .iter()
                .position(|&b| b == 0)
                .unwrap_or(RECORD_NAME_LEN);
            let ap_val = f32::from_le_bytes([
                rec[RECORD_NAME_LEN],
                rec[RECORD_NAME_LEN + 1],
                rec[RECORD_NAME_LEN + 2],
                rec[RECORD_NAME_LEN + 3],
            ]);

            if let Ok(name) = core::str::from_utf8(&name_raw[..name_len]) {
                if loaded.set_ap_by_name(name, ap_val).is_ok() {
                    applied = applied.saturating_add(1);
                } else {
                    ignored = ignored.saturating_add(1);
                }
            } else {
                ignored = ignored.saturating_add(1);
            }
        }

        *params = loaded;

        Ok(LoadReport {
            slot: winner.slot,
            seq: winner.seq,
            record_count: winner.record_count,
            applied,
            ignored,
        })
    }

    /// 流式校验单个槽的魔数、版本、长度边界与全帧 IEEE CRC32
    fn validate_slot<S: ByteStorage>(
        &self,
        store: &mut S,
        slot: SlotId,
    ) -> Result<Option<SlotSummary>, JournalError<S::Error>> {
        if self.slot_size < HEADER_LEN + CRC_LEN {
            return Ok(None);
        }

        let base = self.slot_offset(slot);
        let mut hdr = [0u8; HEADER_LEN];
        store.read(base, &mut hdr).map_err(JournalError::Storage)?;

        if hdr[0..4] != SLOT_MAGIC {
            return Ok(None);
        }
        let schema_version = u16::from_le_bytes([hdr[4], hdr[5]]);
        if schema_version != SCHEMA_VERSION {
            return Ok(None);
        }
        let seq = u32::from_le_bytes([hdr[6], hdr[7], hdr[8], hdr[9]]);
        let count = u16::from_le_bytes([hdr[10], hdr[11]]);

        let body_len = match (count as usize).checked_mul(RECORD_LEN) {
            Some(n) => n,
            None => return Ok(None),
        };
        let total_len = match body_len.checked_add(HEADER_LEN + CRC_LEN) {
            Some(n) if n <= self.slot_size => n,
            _ => return Ok(None),
        };

        let mut crc_state = crc32_ieee_update(0xFFFF_FFFF, &hdr);
        let mut cursor = base + HEADER_LEN;
        let mut rec = [0u8; RECORD_LEN];
        for _ in 0..count {
            store
                .read(cursor, &mut rec)
                .map_err(JournalError::Storage)?;
            cursor += RECORD_LEN;
            crc_state = crc32_ieee_update(crc_state, &rec);
        }

        let mut crc_buf = [0u8; CRC_LEN];
        store
            .read(base + total_len - CRC_LEN, &mut crc_buf)
            .map_err(JournalError::Storage)?;
        let stored_crc = u32::from_le_bytes(crc_buf);
        let computed_crc = !crc_state;

        if computed_crc != stored_crc {
            return Ok(None);
        }

        Ok(Some(SlotSummary {
            slot,
            schema_version,
            seq,
            record_count: count,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::crc32_ieee;

    #[derive(Debug)]
    struct MemStorage<const N: usize> {
        data: [u8; N],
        /// 若设为 `Some(k)`，在写入累计满 `k` 字节后模拟掉电失败
        fail_after_bytes: Option<usize>,
        written_in_tx: usize,
    }

    impl<const N: usize> MemStorage<N> {
        fn new(fill: u8) -> Self {
            Self {
                data: [fill; N],
                fail_after_bytes: None,
                written_in_tx: 0,
            }
        }

        fn arm_power_cut(&mut self, bytes_before_cut: usize) {
            self.fail_after_bytes = Some(bytes_before_cut);
            self.written_in_tx = 0;
        }

        fn disarm_power_cut(&mut self) {
            self.fail_after_bytes = None;
            self.written_in_tx = 0;
        }
    }

    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    enum MemError {
        OutOfBounds,
        PowerLost,
    }

    impl<const N: usize> ByteStorage for MemStorage<N> {
        type Error = MemError;

        fn read(&mut self, offset: usize, buf: &mut [u8]) -> Result<(), Self::Error> {
            let end = offset.checked_add(buf.len()).ok_or(MemError::OutOfBounds)?;
            if end > N {
                return Err(MemError::OutOfBounds);
            }
            buf.copy_from_slice(&self.data[offset..end]);
            Ok(())
        }

        fn write(&mut self, offset: usize, data: &[u8]) -> Result<(), Self::Error> {
            let end = offset
                .checked_add(data.len())
                .ok_or(MemError::OutOfBounds)?;
            if end > N {
                return Err(MemError::OutOfBounds);
            }
            if let Some(limit) = self.fail_after_bytes {
                let remaining = limit.saturating_sub(self.written_in_tx);
                if data.len() > remaining {
                    // 模拟部分字节已落盘后突然断电
                    self.data[offset..offset + remaining].copy_from_slice(&data[..remaining]);
                    self.written_in_tx += remaining;
                    return Err(MemError::PowerLost);
                }
            }
            self.data[offset..end].copy_from_slice(data);
            self.written_in_tx += data.len();
            Ok(())
        }
    }

    #[test]
    fn save_and_load_roundtrip_preserves_all_params() {
        let mut mem = MemStorage::<16384>::new(0xFF);
        let storage = ParamStorage::default();

        let mut saved = CoreParams::default();
        saved.set_ap_by_name("ATC_RAT_RLL_P", 0.245).unwrap();
        saved.set_ap_by_name("WPNAV_SPEED", 950.0).unwrap(); // 9.5 m/s
        saved.set_ap_by_name("INS_HNTCH_ENABLE", 0.0).unwrap();
        saved.set_ap_by_name("FRAME_CLASS", 7.0).unwrap();
        saved.set_ap_by_name("BATT_LOW_VOLT", 22.2).unwrap();

        let save_rep = storage.save(&mut mem, &saved).unwrap();
        assert_eq!(save_rep.slot, SlotId::A);
        assert_eq!(save_rep.seq, 1);
        assert_eq!(
            save_rep.bytes_written,
            ParamStorage::frame_len(CoreParams::param_count())
        );

        // 交叉核验整帧单次 crc32_ieee 与流式计算结果严格一致
        let stored_crc = u32::from_le_bytes(
            mem.data[save_rep.bytes_written - CRC_LEN..save_rep.bytes_written]
                .try_into()
                .unwrap(),
        );
        assert_eq!(
            stored_crc,
            crc32_ieee(&mem.data[..save_rep.bytes_written - CRC_LEN])
        );

        let mut reloaded = CoreParams::default();
        let load_rep = storage.load(&mut mem, &mut reloaded).unwrap();
        assert_eq!(load_rep.slot, SlotId::A);
        assert_eq!(load_rep.seq, 1);
        assert_eq!(load_rep.applied, CoreParams::param_count() as u16);
        assert_eq!(load_rep.ignored, 0);

        assert!((reloaded.roll_rate_kp - 0.245).abs() < 1e-6);
        assert!((reloaded.wpnav_speed_mps - 9.5).abs() < 1e-5);
        assert!(!reloaded.harmonic_notch_enable);
        assert_eq!(reloaded.frame_class, 7);
        assert!((reloaded.batt_low_volt - 22.2).abs() < 1e-5);
    }

    #[test]
    fn alternating_saves_select_highest_seq() {
        let mut mem = MemStorage::<16384>::new(0x00);
        let storage = ParamStorage::default();

        let expected_slots = [SlotId::A, SlotId::B, SlotId::A, SlotId::B, SlotId::A];
        for (idx, &expected_slot) in expected_slots.iter().enumerate() {
            let seq_expected = (idx as u32) + 1;
            let mut p = CoreParams::default();
            let speed_cm_s = 300.0 + (seq_expected as f32) * 100.0;
            p.set_ap_by_name("WPNAV_SPEED", speed_cm_s).unwrap();

            let rep = storage.save(&mut mem, &p).unwrap();
            assert_eq!(rep.slot, expected_slot);
            assert_eq!(rep.seq, seq_expected);

            let mut out = CoreParams::default();
            let lrep = storage.load(&mut mem, &mut out).unwrap();
            assert_eq!(lrep.slot, expected_slot);
            assert_eq!(lrep.seq, seq_expected);
            assert!((out.wpnav_speed_mps - speed_cm_s * 0.01).abs() < 1e-4);
        }
    }

    #[test]
    fn corrupted_newer_slot_falls_back_to_intact_other_slot() {
        let mut mem = MemStorage::<16384>::new(0xFF);
        let storage = ParamStorage::default();

        let mut v1 = CoreParams::default();
        v1.set_ap_by_name("ATC_RAT_YAW_P", 0.31).unwrap();
        let r1 = storage.save(&mut mem, &v1).unwrap();
        assert_eq!(r1.slot, SlotId::A);

        let mut v2 = CoreParams::default();
        v2.set_ap_by_name("ATC_RAT_YAW_P", 0.62).unwrap();
        let r2 = storage.save(&mut mem, &v2).unwrap();
        assert_eq!(r2.slot, SlotId::B);
        assert_eq!(r2.seq, 2);

        // 破坏 Slot B 中间一个字节（模拟位翻转/写入损坏）
        mem.data[DEFAULT_SLOT_B_OFFSET + HEADER_LEN + 17] ^= 0x40;

        let mut recovered = CoreParams::default();
        let lrep = storage.load(&mut mem, &mut recovered).unwrap();
        assert_eq!(lrep.slot, SlotId::A);
        assert_eq!(lrep.seq, 1);
        assert!((recovered.yaw_rate_kp - 0.31).abs() < 1e-6);

        // 下一次保存必须优先覆盖已损坏的 Slot B，而不覆盖唯一完好的 Slot A
        let mut v3 = CoreParams::default();
        v3.set_ap_by_name("ATC_RAT_YAW_P", 0.44).unwrap();
        let r3 = storage.save(&mut mem, &v3).unwrap();
        assert_eq!(r3.slot, SlotId::B);
        assert_eq!(r3.seq, 2);

        let mut after_heal = CoreParams::default();
        let lrep2 = storage.load(&mut mem, &mut after_heal).unwrap();
        assert_eq!(lrep2.slot, SlotId::B);
        assert_eq!(lrep2.seq, 2);
        assert!((after_heal.yaw_rate_kp - 0.44).abs() < 1e-6);
    }

    #[test]
    fn power_loss_truncation_mid_write_falls_back_to_previous_slot() {
        let frame_len = ParamStorage::frame_len(CoreParams::param_count());
        // 在帧头中途、记录中途、CRC 中途多个断电点逐一验证
        for cut_at in [2usize, 8, HEADER_LEN + 5, HEADER_LEN + 123, frame_len - 2] {
            let mut mem = MemStorage::<16384>::new(0xFF);
            let storage = ParamStorage::default();

            // 先正常写 Slot A (seq=1) 和 Slot B (seq=2)
            let mut p1 = CoreParams::default();
            p1.set_ap_by_name("WPNAV_RADIUS", 350.0).unwrap();
            storage.save(&mut mem, &p1).unwrap();

            let mut p2 = CoreParams::default();
            p2.set_ap_by_name("WPNAV_RADIUS", 650.0).unwrap();
            storage.save(&mut mem, &p2).unwrap();

            // 第 3 次写入目标为 Slot A (seq=3)，但在写入 `cut_at` 字节后突然掉电
            let mut p3 = CoreParams::default();
            p3.set_ap_by_name("WPNAV_RADIUS", 900.0).unwrap();
            mem.arm_power_cut(cut_at);
            let err = storage.save(&mut mem, &p3).unwrap_err();
            assert_eq!(err, JournalError::Storage(MemError::PowerLost));
            mem.disarm_power_cut();

            // 重启后必须无损回退到 Slot B (seq=2)
            let mut restored = CoreParams::default();
            let lrep = storage.load(&mut mem, &mut restored).unwrap();
            assert_eq!(lrep.slot, SlotId::B, "cut_at={cut_at}");
            assert_eq!(lrep.seq, 2, "cut_at={cut_at}");
            assert!(
                (restored.wpnav_radius_m - 6.5).abs() < 1e-5,
                "cut_at={cut_at}"
            );
        }
    }

    #[test]
    fn load_ignores_unknown_legacy_params_and_keeps_defaults_for_missing_params() {
        let mut mem = MemStorage::<16384>::new(0xFF);
        let storage = ParamStorage::default();

        // 手工构造一帧仅含 2 条记录的有效帧：1 条旧版废弃参数 + 1 条现存参数
        let mut frame = [0u8; HEADER_LEN + 2 * RECORD_LEN + CRC_LEN];
        frame[0..4].copy_from_slice(&SLOT_MAGIC);
        frame[4..6].copy_from_slice(&SCHEMA_VERSION.to_le_bytes());
        frame[6..10].copy_from_slice(&42u32.to_le_bytes());
        frame[10..12].copy_from_slice(&2u16.to_le_bytes());

        // Record 0: 未知旧参数 "LEGACY_PARAM_X"
        let r0 = HEADER_LEN;
        frame[r0..r0 + 14].copy_from_slice(b"LEGACY_PARAM_X");
        frame[r0 + 16..r0 + 20].copy_from_slice(&123.45f32.to_le_bytes());

        // Record 1: 已知参数 "WPNAV_SPEED" = 1100.0 cm/s (11.0 m/s)
        let r1 = HEADER_LEN + RECORD_LEN;
        frame[r1..r1 + 11].copy_from_slice(b"WPNAV_SPEED");
        frame[r1 + 16..r1 + 20].copy_from_slice(&1100.0f32.to_le_bytes());

        let crc = crc32_ieee(&frame[..HEADER_LEN + 2 * RECORD_LEN]);
        frame[HEADER_LEN + 2 * RECORD_LEN..].copy_from_slice(&crc.to_le_bytes());

        mem.write(DEFAULT_SLOT_B_OFFSET, &frame).unwrap();

        // 传入一个被改脏的 CoreParams，确认缺失参数会被恢复为默认值而非保留脏值
        let mut params = CoreParams {
            roll_rate_kp: 0.999,
            ..Default::default()
        };

        let rep = storage.load(&mut mem, &mut params).unwrap();
        assert_eq!(rep.slot, SlotId::B);
        assert_eq!(rep.seq, 42);
        assert_eq!(rep.record_count, 2);
        assert_eq!(rep.applied, 1);
        assert_eq!(rep.ignored, 1);
        assert!((params.wpnav_speed_mps - 11.0).abs() < 1e-5);
        assert!((params.roll_rate_kp - CoreParams::default().roll_rate_kp).abs() < 1e-6);
    }

    #[test]
    fn blank_storage_and_undersized_slot_return_expected_errors() {
        let mut mem = MemStorage::<16384>::new(0xFF);
        let storage = ParamStorage::default();
        let mut params = CoreParams {
            roll_rate_kp: 0.222,
            ..Default::default()
        };

        assert_eq!(
            storage.load(&mut mem, &mut params),
            Err(JournalError::NoValidSlot)
        );
        // 失败时不得篡改原参数
        assert!((params.roll_rate_kp - 0.222).abs() < 1e-6);

        let tiny = ParamStorage::new(0, 64, 64);
        assert_eq!(
            tiny.save(&mut mem, &params),
            Err(JournalError::SlotTooSmall)
        );
    }

    #[test]
    fn fram_32k_full_86_param_roundtrip_and_power_loss_recovery() {
        let mut fram = MemStorage::<32_768>::new(0xFF);
        let storage = ParamStorage::for_fram_32k();

        assert_eq!(CoreParams::param_count(), 252);
        assert_eq!(CURRENT_FRAME_LEN, 5056);
        assert_eq!(
            ParamStorage::frame_len(CoreParams::param_count()),
            CURRENT_FRAME_LEN
        );
        const { assert!(CURRENT_FRAME_LEN < DEFAULT_SLOT_SIZE) };
        const { assert!(CURRENT_FRAME_LEN < FRAM_32K_SLOT_SIZE) };

        // 将全部 252 项参数改写为与默认值不同的合法值
        let mut customized = CoreParams::const_default();
        let mut expected_ap = [0.0f32; 252];
        for (idx, meta) in crate::PARAM_TABLE.iter().enumerate() {
            let candidate = if (meta.max - meta.default_ap).abs() > 1e-4 {
                meta.max
            } else {
                meta.min
            };
            customized.set_ap_by_name(meta.ap_name, candidate).unwrap();
            expected_ap[idx] = candidate;
        }

        // 第 1 次写入 Slot A (seq=1)
        let r1 = storage.save(&mut fram, &customized).unwrap();
        assert_eq!(r1.slot, SlotId::A);
        assert_eq!(r1.seq, 1);
        assert_eq!(r1.bytes_written, CURRENT_FRAME_LEN);

        // 全量加载并逐一核验全部 86 项参数（含 v0.4 传感器校准/电池/安全开关/DShot）
        let mut reloaded = CoreParams::const_default();
        let l1 = storage.load(&mut fram, &mut reloaded).unwrap();
        assert_eq!(l1.slot, SlotId::A);
        assert_eq!(l1.seq, 1);
        assert_eq!(l1.record_count, 252);
        assert_eq!(l1.applied, 252);
        assert_eq!(l1.ignored, 0);

        for (idx, &want) in expected_ap.iter().enumerate() {
            let (meta, got) = reloaded.get_ap_by_index(idx).unwrap();
            let tol = 1e-3 * want.abs().max(1.0);
            assert!(
                (got - want).abs() <= tol,
                "FRAM 86-param roundtrip mismatch for {}: got {}, expected {}",
                meta.ap_name,
                got,
                want
            );
        }

        // 模拟向 Slot B (seq=2) 写入到第 70 项参数（传感器校准区）中途突发断电
        let mut updated = customized;
        updated.set_ap_by_name("FENCE_RADIUS", 555.0).unwrap();
        updated.set_ap_by_name("Q_TRANSITION_MS", 9000.0).unwrap();
        updated.set_ap_by_name("INS_ACCOFFS_X", -0.42).unwrap();
        updated.set_ap_by_name("COMPASS_OFS_Z", 215.5).unwrap();
        updated.set_ap_by_name("BATT_VOLT_MULT", 18.25).unwrap();
        updated.set_ap_by_name("BRD_SAFETY_DEFLT", 1.0).unwrap();
        updated.set_ap_by_name("MOT_PWM_TYPE", 6.0).unwrap();
        fram.arm_power_cut(HEADER_LEN + 70 * RECORD_LEN + 7);
        assert_eq!(
            storage.save(&mut fram, &updated),
            Err(JournalError::Storage(MemError::PowerLost))
        );
        fram.disarm_power_cut();

        // 重启恢复必须回退至完好的 Slot A (seq=1)，全部 86 项参数零损
        let mut after_cut = CoreParams::const_default();
        let l2 = storage.load(&mut fram, &mut after_cut).unwrap();
        assert_eq!(l2.slot, SlotId::A);
        assert_eq!(l2.seq, 1);
        assert_eq!(l2.applied, 252);
        assert!((after_cut.fence_radius_m - expected_ap[49]).abs() < 1e-3);
        assert!((after_cut.ins_accoffs_x - expected_ap[64]).abs() < 1e-3);

        // 再次完整保存将覆盖损坏的 Slot B 并推进至 seq=2
        let r2 = storage.save(&mut fram, &updated).unwrap();
        assert_eq!(r2.slot, SlotId::B);
        assert_eq!(r2.seq, 2);

        let mut final_params = CoreParams::const_default();
        let l3 = storage.load(&mut fram, &mut final_params).unwrap();
        assert_eq!(l3.slot, SlotId::B);
        assert_eq!(l3.seq, 2);
        assert_eq!(l3.applied, 252);
        assert!((final_params.fence_radius_m - 555.0).abs() < 1e-3);
        assert!((final_params.q_transition_s - 9.0).abs() < 1e-4);
        assert!((final_params.ins_accoffs_x - (-0.42)).abs() < 1e-4);
        assert!((final_params.compass_ofs_z - 215.5).abs() < 1e-3);
        assert!((final_params.batt_volt_mult - 18.25).abs() < 1e-4);
        assert!(final_params.brd_safety_deflt);
        assert_eq!(final_params.mot_pwm_type, 6);
    }

    #[test]
    fn extended_fram_log_roundtrip_uses_compact_index_records() {
        let storage = ExtendedParamStorage::for_fram_32k();
        let mut fram = MemStorage::<32_768>::new(0xFF);
        let mut params = ExtendedParams::default();
        params.set_ap_by_name("ctl_bw", 100.0).unwrap();
        let save = storage.save(&mut fram, &params).unwrap();
        assert_eq!(save.slot, SlotId::A);
        assert_eq!(save.seq, 1);
        assert_eq!(save.bytes_written, EXTENDED_FRAME_LEN);

        let mut loaded = ExtendedParams::default();
        let report = storage.load(&mut fram, &mut loaded).unwrap();
        assert_eq!(report.applied, EXTENDED_PARAM_COUNT as u16);
        let index = ExtendedParams::<768>::find_index("ctl_bw").unwrap();
        assert!((loaded.get_ap_by_index(index).unwrap().1 - 100.0).abs() < 1e-6);
    }
}
