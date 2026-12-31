//! 固定容量延迟观测状态环（历史名义状态快照的写入与查询）。

use rp_bus::TimestampUs;
use rp_math::{BodyFrd, Meters, Mps, Mps2, Quat, RadPerSec, Vec3, WorldNed};

/// 单帧带时间戳的名义状态历史快照（供 GNSS/气压/光流等延迟观测量回溯）
#[derive(Copy, Clone, Debug, Default)]
pub struct DelayedStateSnapshot {
    pub timestamp: TimestampUs,
    pub att_b2n: Quat<BodyFrd, WorldNed>,
    pub vel_ned: Vec3<WorldNed, Mps>,
    pub pos_ned: Vec3<WorldNed, Meters>,
    pub gyro_bias: Vec3<BodyFrd, RadPerSec>,
    pub accel_bias: Vec3<BodyFrd, Mps2>,
}

/// 固定容量零堆分配延迟观测状态环形缓冲区
#[derive(Clone, Debug)]
pub struct DelayBuffer<const N: usize> {
    slots: [DelayedStateSnapshot; N],
    write_idx: usize,
    len: usize,
}

impl<const N: usize> DelayBuffer<N> {
    pub fn new() -> Self {
        Self {
            slots: [DelayedStateSnapshot::default(); N],
            write_idx: 0,
            len: 0,
        }
    }

    pub fn clear(&mut self) {
        self.write_idx = 0;
        self.len = 0;
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub const fn capacity(&self) -> usize {
        N
    }

    /// 写入最新状态快照；环满时自动覆写最旧槽位
    pub fn push(&mut self, snap: DelayedStateSnapshot) {
        if N == 0 {
            return;
        }
        self.slots[self.write_idx] = snap;
        self.write_idx = (self.write_idx + 1) % N;
        if self.len < N {
            self.len += 1;
        }
    }

    /// 返回最新一帧状态快照
    pub fn latest(&self) -> Option<DelayedStateSnapshot> {
        if self.len == 0 || N == 0 {
            return None;
        }
        let idx = (self.write_idx + N - 1) % N;
        Some(self.slots[idx])
    }

    /// 查找时间戳最接近 `target_time` 的历史状态快照（用于延迟补偿新息计算）
    pub fn find_closest(&self, target_time: TimestampUs) -> Option<DelayedStateSnapshot> {
        if self.len == 0 || N == 0 {
            return None;
        }
        let mut best_idx = 0usize;
        let mut best_diff = u64::MAX;
        let start = if self.len == N { self.write_idx } else { 0 };
        for offset in 0..self.len {
            let idx = (start + offset) % N;
            let diff = self.slots[idx]
                .timestamp
                .as_u64()
                .abs_diff(target_time.as_u64());
            if diff < best_diff {
                best_diff = diff;
                best_idx = idx;
            }
        }
        Some(self.slots[best_idx])
    }
}

impl<const N: usize> Default for DelayBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}
