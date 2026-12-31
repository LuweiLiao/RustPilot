//! `ParamStorage`：核心参数的 `RPP1` A/B 日志（按名称存储）。

use super::storage::{encode_header, newest, next_target};
use super::{
    ByteStorage, JournalError, LoadReport, SaveReport, SlotId, SlotPair, SlotSummary, CRC_LEN,
    DEFAULT_SLOT_A_OFFSET, DEFAULT_SLOT_B_OFFSET, DEFAULT_SLOT_SIZE, FRAM_32K_SLOT_A_OFFSET,
    FRAM_32K_SLOT_B_OFFSET, FRAM_32K_SLOT_SIZE, HEADER_LEN, RECORD_LEN, RECORD_NAME_LEN,
    SCHEMA_VERSION, SLOT_MAGIC,
};
use crate::{crc32_ieee_update, CoreParams};

/// 掉电安全 A/B 双槽参数持久化引擎
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ParamStorage {
    slot_a_offset: usize,
    slot_b_offset: usize,
    slot_size: usize,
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
        let (target_slot, next_seq) = next_target(slots.slot_a, slots.slot_b);

        let base = self.slot_offset(target_slot);
        let mut cursor = base;

        // 1. 构造并写入 12 字节帧头
        let hdr = encode_header(SLOT_MAGIC, SCHEMA_VERSION, next_seq, param_count as u16);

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
        let winner = newest(slots.slot_a, slots.slot_b).ok_or(JournalError::NoValidSlot)?;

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
