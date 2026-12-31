//! `ExtendedParamStorage`：扩展参数的紧凑 `RPE1` A/B 日志（按索引存储）。

use super::storage::{encode_header, newest, next_target};
use super::{
    ByteStorage, JournalError, LoadReport, SaveReport, SlotId, SlotSummary, CRC_LEN,
    EXTENDED_FRAME_LEN, EXTENDED_HEADER_LEN, EXTENDED_MAGIC, EXTENDED_RECORD_LEN,
    EXTENDED_SCHEMA_VERSION, EXTENDED_SLOT_A_OFFSET, EXTENDED_SLOT_B_OFFSET, EXTENDED_SLOT_SIZE,
};
use crate::{crc32_ieee_update, ExtendedParams, EXTENDED_PARAM_COUNT};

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
        let (slot, seq) = next_target(a, b);
        let header = encode_header(
            EXTENDED_MAGIC,
            EXTENDED_SCHEMA_VERSION,
            seq,
            EXTENDED_PARAM_COUNT as u16,
        );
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
        let winner = newest(a, b).ok_or(JournalError::NoValidSlot)?;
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
