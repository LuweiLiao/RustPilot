//! 单一职责：整帧写入 SD 暂存环与片上 RAM 视图、512 字节扇区刷出及缓冲水位统计。

use super::BlackboxStore;
use crate::DataFlashRing;

impl<const RAM_CAP: usize> BlackboxStore<RAM_CAP> {
    /// 原子级写入一条完整 DataFlash 帧至 SD 暂存环与片上 RAM 视图
    pub fn push_record(&mut self, record: &[u8]) -> bool {
        let sd_ok = self.sd_stage.push_record(record);
        let ram_ok = if record.len() <= RAM_CAP.saturating_sub(self.ram_len) {
            self.ram_buf[self.ram_len..self.ram_len + record.len()].copy_from_slice(record);
            self.ram_len += record.len();
            true
        } else {
            self.ram_dropped_bytes = self.ram_dropped_bytes.saturating_add(record.len() as u64);
            false
        };
        self.total_records = self.total_records.saturating_add(1);
        sd_ok || ram_ok
    }

    /// 从 SDMMC 暂存环中弹出一个完整 512 字节扇区供异步落盘。
    ///
    /// 若待刷数据不足 512 字节，返回 `false` 且不消耗缓冲。
    pub fn drain_block_512(&mut self, out: &mut [u8; 512]) -> bool {
        if self.sd_stage.used_bytes() < 512 {
            return false;
        }
        let n = self.sd_stage.drain_into(out);
        n == 512
    }

    /// 停机/上锁收尾刷出不足 512 字节的尾部扇区（尾部补零），无数据返回 `None`
    pub fn flush_partial_block_512(&mut self, out: &mut [u8; 512]) -> Option<usize> {
        if self.sd_stage.used_bytes() == 0 {
            return None;
        }
        out.fill(0);
        let n = self.sd_stage.drain_into(out);
        Some(n)
    }

    /// 在 `RamOnly` 无卡模式下可丢弃已暂存的 SD 扇区，避免暂存环反复报满
    pub fn clear_sd_stage(&mut self) {
        self.sd_stage = DataFlashRing::new();
    }

    pub const fn sd_pending_bytes(&self) -> usize {
        self.sd_stage.used_bytes()
    }

    pub const fn sd_dropped_bytes(&self) -> u64 {
        self.sd_stage.dropped_bytes()
    }

    pub const fn ram_used_bytes(&self) -> usize {
        self.ram_len
    }

    pub const fn ram_capacity(&self) -> usize {
        RAM_CAP
    }

    pub const fn ram_dropped_bytes(&self) -> u64 {
        self.ram_dropped_bytes
    }

    pub fn ram_bytes(&self) -> &[u8] {
        &self.ram_buf[..self.ram_len]
    }

    pub const fn total_records(&self) -> u64 {
        self.total_records
    }
}
