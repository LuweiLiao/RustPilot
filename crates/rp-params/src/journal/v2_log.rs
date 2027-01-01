//! RPP2 name-keyed append-only journal.
use super::{ByteStorage, JournalError};
use crate::crc32_ieee;

pub const V2_MAGIC: [u8; 4] = *b"RPP2";
pub const V2_SCHEMA_VERSION: u16 = 2;
pub const V2_HEADER_LEN: usize = 16;
pub const V2_RECORD_LEN: usize = 16;
pub const V2_VALID: u16 = 1;
pub const V2_TOMBSTONE: u16 = 2;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ForeignNvKind {
    Empty,
    ArduPilotFram,
    Other,
}
/// Detect the two-byte AP_Param FRAM signature before touching a board's storage.
pub fn detect_foreign_nv_layout(first_sector: &[u8]) -> ForeignNvKind {
    if first_sector.iter().all(|&b| b == 0 || b == 0xff) {
        ForeignNvKind::Empty
    } else if first_sector.len() >= 2 && first_sector[0] == 0x50 && first_sector[1] == 0x41 {
        ForeignNvKind::ArduPilotFram
    } else {
        ForeignNvKind::Other
    }
}

pub const fn fnv1a_32(name: &str) -> u32 {
    let bytes = name.as_bytes();
    let mut hash = 0x811c9dc5u32;
    let mut i = 0;
    while i < bytes.len() {
        hash ^= bytes[i] as u32;
        hash = hash.wrapping_mul(0x01000193);
        i += 1;
    }
    hash
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct V2Bank {
    pub bank: u8,
    pub bank_seq: u32,
    pub record_count: usize,
}
pub type V2Banks = (Option<V2Bank>, Option<V2Bank>);
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct V2Record {
    pub key_hash: u32,
    pub value_bits: u32,
    pub flags: u16,
    pub group_id: u16,
}

#[derive(Debug)]
pub struct V2Journal {
    pub bank_a_offset: usize,
    pub bank_b_offset: usize,
    pub bank_size: usize,
}
impl V2Journal {
    pub const fn new(bank_a_offset: usize, bank_b_offset: usize, bank_size: usize) -> Self {
        Self {
            bank_a_offset,
            bank_b_offset,
            bank_size,
        }
    }
    pub const fn for_fram_32k() -> Self {
        Self::new(0, 16 * 1024, 16 * 1024)
    }
    fn offset(&self, b: u8) -> usize {
        if b == 0 {
            self.bank_a_offset
        } else {
            self.bank_b_offset
        }
    }
    fn read_header<S: ByteStorage>(
        &self,
        s: &mut S,
        b: u8,
    ) -> Result<Option<V2Bank>, JournalError<S::Error>> {
        let mut h = [0u8; V2_HEADER_LEN];
        s.read(self.offset(b), &mut h)
            .map_err(JournalError::Storage)?;
        if h[0..4] != V2_MAGIC || u16::from_le_bytes([h[8], h[9]]) != V2_SCHEMA_VERSION {
            return Ok(None);
        }
        if crc32_ieee(&h[..12]) != u32::from_le_bytes([h[12], h[13], h[14], h[15]]) {
            return Ok(None);
        }
        let seq = u32::from_le_bytes([h[4], h[5], h[6], h[7]]);
        let count = self.scan_count(s, b)?;
        Ok(Some(V2Bank {
            bank: b,
            bank_seq: seq,
            record_count: count,
        }))
    }
    fn scan_count<S: ByteStorage>(
        &self,
        s: &mut S,
        b: u8,
    ) -> Result<usize, JournalError<S::Error>> {
        let mut n = 0;
        let mut r = [0u8; 16];
        while V2_HEADER_LEN + n * 16 + 16 <= self.bank_size {
            s.read(self.offset(b) + 16 + n * 16, &mut r)
                .map_err(JournalError::Storage)?;
            if r.iter().all(|&x| x == 0xff || x == 0) {
                break;
            }
            if crc32_ieee(&r[..12]) != u32::from_le_bytes([r[12], r[13], r[14], r[15]]) {
                break;
            }
            n += 1;
        }
        Ok(n)
    }
    pub fn inspect<S: ByteStorage>(&self, s: &mut S) -> Result<V2Banks, JournalError<S::Error>> {
        Ok((self.read_header(s, 0)?, self.read_header(s, 1)?))
    }
    fn active<S: ByteStorage>(&self, s: &mut S) -> Result<Option<V2Bank>, JournalError<S::Error>> {
        let (a, b) = self.inspect(s)?;
        Ok(match (a, b) {
            (Some(x), Some(y)) => Some(if x.bank_seq >= y.bank_seq { x } else { y }),
            (x, y) => x.or(y),
        })
    }
    fn write_header<S: ByteStorage>(
        &self,
        s: &mut S,
        b: u8,
        seq: u32,
        flags: u16,
    ) -> Result<(), JournalError<S::Error>> {
        let mut h = [0u8; 16];
        h[..4].copy_from_slice(&V2_MAGIC);
        h[4..8].copy_from_slice(&seq.to_le_bytes());
        h[8..10].copy_from_slice(&V2_SCHEMA_VERSION.to_le_bytes());
        h[10..12].copy_from_slice(&flags.to_le_bytes());
        let crc = crc32_ieee(&h[..12]);
        h[12..].copy_from_slice(&crc.to_le_bytes());
        s.write(self.offset(b), &h).map_err(JournalError::Storage)
    }
    /// Import a valid legacy RPP1 image and immediately append its core values as RPP2 records.
    pub fn migrate_rpp1<S: ByteStorage>(
        &self,
        s: &mut S,
        params: &mut crate::CoreParams,
    ) -> Result<bool, JournalError<S::Error>> {
        let mut magic = [0u8; 4];
        s.read(self.bank_a_offset, &mut magic)
            .map_err(JournalError::Storage)?;
        let (source, found) = if magic == super::SLOT_MAGIC {
            (0u8, true)
        } else {
            s.read(self.bank_b_offset, &mut magic)
                .map_err(JournalError::Storage)?;
            (1u8, magic == super::SLOT_MAGIC)
        };
        if !found {
            return Ok(false);
        }
        let legacy =
            super::ParamStorage::new(self.bank_a_offset, self.bank_b_offset, self.bank_size);
        legacy.load(s, params)?;
        let target = 1u8 - source;
        self.invalidate_header(s, target)?;
        let blank = [0u8; V2_RECORD_LEN];
        let capacity = self.bank_size.saturating_sub(V2_HEADER_LEN) / V2_RECORD_LEN;
        let mut slot = 0usize;
        while slot < capacity {
            s.write(
                self.offset(target) + V2_HEADER_LEN + slot * V2_RECORD_LEN,
                &blank,
            )
            .map_err(JournalError::Storage)?;
            slot += 1;
        }
        let mut count = 0usize;
        for idx in 0..crate::CoreParams::param_count() {
            if let Some((meta, value)) = params.get_ap_by_index(idx) {
                if count >= capacity {
                    return Err(JournalError::SlotTooSmall);
                }
                let mut record = [0u8; V2_RECORD_LEN];
                record[..4].copy_from_slice(&fnv1a_32(meta.ap_name).to_le_bytes());
                record[4..8].copy_from_slice(&value.to_bits().to_le_bytes());
                record[8..10].copy_from_slice(&V2_VALID.to_le_bytes());
                record[10..12].copy_from_slice(&(meta.group_id() as u16).to_le_bytes());
                let crc = crc32_ieee(&record[..12]);
                record[12..].copy_from_slice(&crc.to_le_bytes());
                s.write(
                    self.offset(target) + V2_HEADER_LEN + count * V2_RECORD_LEN,
                    &record,
                )
                .map_err(JournalError::Storage)?;
                count += 1;
            }
        }
        // Commit only after every migrated record is durable. The RPP1 source stays intact.
        self.write_header(s, target, 1, 0)?;
        Ok(true)
    }
    pub fn append<S: ByteStorage>(
        &self,
        s: &mut S,
        key_hash: u32,
        value_bits: u32,
        flags: u16,
        group_id: u16,
    ) -> Result<V2Bank, JournalError<S::Error>> {
        let active = self.active(s)?;
        if active.is_none() {
            let mut first = [0u8; 16];
            let n = self.bank_size.min(first.len());
            s.read(self.bank_a_offset, &mut first[..n])
                .map_err(JournalError::Storage)?;
            if detect_foreign_nv_layout(&first[..n]) == ForeignNvKind::ArduPilotFram {
                return Err(JournalError::ForeignNvLayout);
            }
        }
        let (b, seq, count) = match active {
            Some(x) => (x.bank, x.bank_seq, x.record_count),
            None => {
                self.write_header(s, 0, 1, 0)?;
                (0, 1, 0)
            }
        };
        if V2_HEADER_LEN + (count + 1) * 16 > self.bank_size {
            let target = 1 - b;
            let newseq = seq.wrapping_add(1);
            self.compact_into(s, target, newseq, b)?;
            let compacted = self.active(s)?.ok_or(JournalError::NoValidSlot)?;
            let capacity = self.bank_size.saturating_sub(V2_HEADER_LEN) / V2_RECORD_LEN;
            if compacted.record_count >= capacity {
                return Err(JournalError::SlotTooSmall);
            }
            return self.append(s, key_hash, value_bits, flags, group_id);
        }
        let mut r = [0u8; 16];
        r[..4].copy_from_slice(&key_hash.to_le_bytes());
        r[4..8].copy_from_slice(&value_bits.to_le_bytes());
        r[8..10].copy_from_slice(&flags.to_le_bytes());
        r[10..12].copy_from_slice(&group_id.to_le_bytes());
        let crc = crc32_ieee(&r[..12]);
        r[12..].copy_from_slice(&crc.to_le_bytes());
        s.write(self.offset(b) + 16 + count * 16, &r)
            .map_err(JournalError::Storage)?;
        Ok(V2Bank {
            bank: b,
            bank_seq: seq,
            record_count: count + 1,
        })
    }
    fn invalidate_header<S: ByteStorage>(
        &self,
        s: &mut S,
        bank: u8,
    ) -> Result<(), JournalError<S::Error>> {
        // Clearing the magic first makes the destination unselectable during a power cut.
        s.write(self.offset(bank), &[0u8; 4])
            .map_err(JournalError::Storage)
    }

    fn compact_into<S: ByteStorage>(
        &self,
        s: &mut S,
        target: u8,
        seq: u32,
        source: u8,
    ) -> Result<(), JournalError<S::Error>> {
        let src_count = self.scan_count(s, source)?;
        self.invalidate_header(s, target)?;
        let blank = [0u8; V2_RECORD_LEN];
        let capacity = self.bank_size.saturating_sub(V2_HEADER_LEN) / V2_RECORD_LEN;
        let mut cleared = 0usize;
        while cleared < capacity {
            s.write(
                self.offset(target) + V2_HEADER_LEN + cleared * V2_RECORD_LEN,
                &blank,
            )
            .map_err(JournalError::Storage)?;
            cleared += 1;
        }
        let mut out_count = 0usize;
        let mut i = 0usize;
        let mut current = [0u8; V2_RECORD_LEN];
        let mut newer = [0u8; V2_RECORD_LEN];
        while i < src_count {
            s.read(
                self.offset(source) + V2_HEADER_LEN + i * V2_RECORD_LEN,
                &mut current,
            )
            .map_err(JournalError::Storage)?;
            let key = u32::from_le_bytes([current[0], current[1], current[2], current[3]]);
            // Keep only the newest record for each key. This bounds the compacted bank
            // and makes repeated updates converge instead of recursing forever.
            let mut latest = true;
            let mut j = i + 1;
            while j < src_count {
                s.read(
                    self.offset(source) + V2_HEADER_LEN + j * V2_RECORD_LEN,
                    &mut newer,
                )
                .map_err(JournalError::Storage)?;
                if u32::from_le_bytes([newer[0], newer[1], newer[2], newer[3]]) == key {
                    latest = false;
                    break;
                }
                j += 1;
            }
            let flags = u16::from_le_bytes([current[8], current[9]]);
            if latest && flags & V2_TOMBSTONE == 0 && flags & V2_VALID != 0 {
                if V2_HEADER_LEN + (out_count + 1) * V2_RECORD_LEN > self.bank_size {
                    return Err(JournalError::SlotTooSmall);
                }
                s.write(
                    self.offset(target) + V2_HEADER_LEN + out_count * V2_RECORD_LEN,
                    &current,
                )
                .map_err(JournalError::Storage)?;
                out_count += 1;
            }
            i += 1;
        }
        // The header is the commit point. Until this write verifies, source remains active.
        self.write_header(s, target, seq, 0)
    }
    pub fn load_core_params<S: ByteStorage>(
        &self,
        s: &mut S,
        params: &mut crate::CoreParams,
    ) -> Result<usize, JournalError<S::Error>> {
        let mut applied = 0usize;
        self.for_each(s, |record| {
            if record.flags & V2_VALID == 0 || record.flags & V2_TOMBSTONE != 0 {
                return;
            }
            for meta in crate::PARAM_TABLE.iter() {
                if fnv1a_32(meta.ap_name) == record.key_hash
                    && params
                        .set_ap_by_name(meta.ap_name, f32::from_bits(record.value_bits))
                        .is_ok()
                {
                    applied += 1;
                    break;
                }
            }
        })?;
        Ok(applied)
    }
    pub fn for_each<S: ByteStorage, F: FnMut(V2Record)>(
        &self,
        s: &mut S,
        mut f: F,
    ) -> Result<(), JournalError<S::Error>> {
        if let Some(b) = self.active(s)? {
            let mut r = [0u8; 16];
            for i in 0..b.record_count {
                s.read(self.offset(b.bank) + 16 + i * 16, &mut r)
                    .map_err(JournalError::Storage)?;
                f(V2Record {
                    key_hash: u32::from_le_bytes([r[0], r[1], r[2], r[3]]),
                    value_bits: u32::from_le_bytes([r[4], r[5], r[6], r[7]]),
                    flags: u16::from_le_bytes([r[8], r[9]]),
                    group_id: u16::from_le_bytes([r[10], r[11]]),
                });
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    struct M([u8; 128]);
    impl ByteStorage for M {
        type Error = ();
        fn read(&mut self, o: usize, b: &mut [u8]) -> Result<(), ()> {
            b.copy_from_slice(&self.0[o..o + b.len()]);
            Ok(())
        }
        fn write(&mut self, o: usize, d: &[u8]) -> Result<(), ()> {
            self.0[o..o + d.len()].copy_from_slice(d);
            Ok(())
        }
    }
    #[test]
    fn hash() {
        assert_eq!(fnv1a_32("ATC_RAT_RLL_P"), 2931582787);
    }
    #[test]
    fn append() {
        let mut m = M([0xff; 128]);
        let j = V2Journal::new(0, 64, 64);
        j.append(&mut m, 1, 2, V2_VALID, 3).unwrap();
        let mut n = 0;
        j.for_each(&mut m, |_| n += 1).unwrap();
        assert_eq!(n, 1);
    }
    #[test]
    fn compaction_deduplicates_and_drops_tombstones() {
        let mut m = M([0xff; 128]);
        let j = V2Journal::new(0, 64, 64);
        j.append(&mut m, 1, 10, V2_VALID, 0).unwrap();
        j.append(&mut m, 2, 20, V2_VALID, 0).unwrap();
        j.append(&mut m, 1, 30, V2_VALID, 0).unwrap();
        j.append(&mut m, 2, 0, V2_TOMBSTONE, 0).unwrap();
        j.append(&mut m, 3, 40, V2_VALID, 0).unwrap();
        let mut seen = [(0u32, 0u32); 3];
        let mut n = 0;
        j.for_each(&mut m, |r| {
            if n < seen.len() {
                seen[n] = (r.key_hash, r.value_bits);
            }
            n += 1;
        })
        .unwrap();
        assert_eq!(n, 2);
        assert!(seen[..n].contains(&(1, 30)));
        assert!(seen[..n].contains(&(3, 40)));
    }
}
