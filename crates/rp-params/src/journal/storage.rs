//! 两种 A/B 日志共用的部分：存储抽象、错误与报告类型、帧头编码与选槽规则。

use super::HEADER_LEN;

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
    /// Existing foreign parameter layout was detected and was left untouched.
    ForeignNvLayout,
}

/// 编码两种日志共用的 12 字节帧头：`magic(4) + schema_version(2) + seq(4) + count(2)`
pub(super) fn encode_header(
    magic: [u8; 4],
    schema_version: u16,
    seq: u32,
    count: u16,
) -> [u8; HEADER_LEN] {
    let mut hdr = [0u8; HEADER_LEN];
    hdr[0..4].copy_from_slice(&magic);
    hdr[4..6].copy_from_slice(&schema_version.to_le_bytes());
    hdr[6..10].copy_from_slice(&seq.to_le_bytes());
    hdr[10..12].copy_from_slice(&count.to_le_bytes());
    hdr
}

/// 选出序号较大的有效槽（序号相同取 A）
pub(super) fn newest(a: Option<SlotSummary>, b: Option<SlotSummary>) -> Option<SlotSummary> {
    match (a, b) {
        (Some(a), Some(b)) => Some(if a.seq >= b.seq { a } else { b }),
        (a, b) => a.or(b),
    }
}

/// 下一次保存的目标槽与序号：写到最新有效槽的另一侧；两槽均无效时从 A、序号 1 开始
pub(super) fn next_target(a: Option<SlotSummary>, b: Option<SlotSummary>) -> (SlotId, u32) {
    match newest(a, b) {
        Some(last) => {
            let slot = match last.slot {
                SlotId::A => SlotId::B,
                SlotId::B => SlotId::A,
            };
            (slot, last.seq.wrapping_add(1))
        }
        None => (SlotId::A, 1),
    }
}

#[cfg(test)]
#[derive(Debug)]
pub(super) struct MemStorage<const N: usize> {
    pub(super) data: [u8; N],
    /// 若设为 `Some(k)`，在写入累计满 `k` 字节后模拟掉电失败
    pub(super) fail_after_bytes: Option<usize>,
    pub(super) written_in_tx: usize,
}

#[cfg(test)]
impl<const N: usize> MemStorage<N> {
    pub(super) fn new(fill: u8) -> Self {
        Self {
            data: [fill; N],
            fail_after_bytes: None,
            written_in_tx: 0,
        }
    }

    pub(super) fn arm_power_cut(&mut self, bytes_before_cut: usize) {
        self.fail_after_bytes = Some(bytes_before_cut);
        self.written_in_tx = 0;
    }

    pub(super) fn disarm_power_cut(&mut self) {
        self.fail_after_bytes = None;
        self.written_in_tx = 0;
    }
}

#[cfg(test)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(super) enum MemError {
    OutOfBounds,
    PowerLost,
}

#[cfg(test)]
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
