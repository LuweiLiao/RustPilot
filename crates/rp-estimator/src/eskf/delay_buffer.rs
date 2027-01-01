//! 固定容量延迟观测状态环（历史名义状态快照的写入、插值回溯与历史校正）。
//!
//! 延迟观测（GNSS 典型滞后 80–200 ms）必须与其采样时刻的名义状态比较才能得到无偏新息
//! $y = z - h(\mathbf{x}(t_{obs}))$。本环以固定周期存储名义状态，查询时在相邻两帧之间做
//! 线性插值（姿态用 SLERP）。每次观测更新产生的误差态修正量 [`StateCorrection`] 会同步
//! 叠加到全部历史快照上（误差在延迟窗口内近似恒定），避免下一帧延迟观测重复计入同一误差。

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

/// 一次观测更新施加在名义状态上的误差态修正量
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct StateCorrection {
    /// 导航系左扰动姿态修正 $\delta\boldsymbol\phi^n$（rad，$q^+ = \exp(\delta\boldsymbol\phi^n) \otimes q$）
    pub dtheta_nav: [f32; 3],
    pub dvel_ned: [f32; 3],
    pub dpos_ned: [f32; 3],
    pub dgyro_bias: [f32; 3],
    pub daccel_bias: [f32; 3],
}

impl StateCorrection {
    /// 所有分量均低于 1e-9 时视为零修正（跳过历史环遍历）
    pub fn is_negligible(&self) -> bool {
        [
            self.dtheta_nav,
            self.dvel_ned,
            self.dpos_ned,
            self.dgyro_bias,
            self.daccel_bias,
        ]
        .iter()
        .all(|v| v.iter().all(|x| libm::fabsf(*x) < 1e-9))
    }
}

#[inline]
fn lerp_vec<F, U>(a: Vec3<F, U>, b: Vec3<F, U>, u: f32) -> Vec3<F, U> {
    a + (b - a) * u
}

#[inline]
fn add_vec<F, U>(a: Vec3<F, U>, d: [f32; 3]) -> Vec3<F, U> {
    a + Vec3::new(d[0], d[1], d[2])
}

#[inline]
fn sub_raw<F, U>(a: Vec3<F, U>, b: Vec3<F, U>) -> [f32; 3] {
    (a - b).raw
}

impl DelayedStateSnapshot {
    /// 计算从 `self` 到 `after` 的误差态修正量（姿态取 $\log(q_{after} \otimes q_{self}^{-1})$）
    pub fn correction_to(&self, after: &Self) -> StateCorrection {
        let rel: Quat<WorldNed, WorldNed> = Quat::compose(after.att_b2n, self.att_b2n.inverse());
        StateCorrection {
            dtheta_nav: rel.log_so3(),
            dvel_ned: sub_raw(after.vel_ned, self.vel_ned),
            dpos_ned: sub_raw(after.pos_ned, self.pos_ned),
            dgyro_bias: sub_raw(after.gyro_bias, self.gyro_bias),
            daccel_bias: sub_raw(after.accel_bias, self.accel_bias),
        }
    }

    /// 将误差态修正量叠加到本快照（姿态左乘 $\exp(\delta\boldsymbol\phi^n)$，导航系误差在延迟窗口内近似恒定）
    pub fn apply_correction(&mut self, c: &StateCorrection) {
        let dq: Quat<WorldNed, WorldNed> = Quat::exp_so3(c.dtheta_nav);
        self.att_b2n = Quat::compose(dq, self.att_b2n);
        self.vel_ned = add_vec(self.vel_ned, c.dvel_ned);
        self.pos_ned = add_vec(self.pos_ned, c.dpos_ned);
        self.gyro_bias = add_vec(self.gyro_bias, c.dgyro_bias);
        self.accel_bias = add_vec(self.accel_bias, c.daccel_bias);
    }

    /// 两帧快照之间按比例 `u ∈ [0, 1]` 插值（姿态 SLERP，其余线性）
    pub fn lerp(&self, other: &Self, u: f32, timestamp: TimestampUs) -> Self {
        let u = u.clamp(0.0, 1.0);
        Self {
            timestamp,
            att_b2n: self.att_b2n.slerp(other.att_b2n, u),
            vel_ned: lerp_vec(self.vel_ned, other.vel_ned, u),
            pos_ned: lerp_vec(self.pos_ned, other.pos_ned, u),
            gyro_bias: lerp_vec(self.gyro_bias, other.gyro_bias, u),
            accel_bias: lerp_vec(self.accel_bias, other.accel_bias, u),
        }
    }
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

    #[inline]
    fn start_idx(&self) -> usize {
        if self.len == N {
            self.write_idx
        } else {
            0
        }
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

    /// 返回最旧一帧状态快照
    pub fn oldest(&self) -> Option<DelayedStateSnapshot> {
        if self.len == 0 || N == 0 {
            return None;
        }
        Some(self.slots[self.start_idx()])
    }

    /// 查找时间戳最接近 `target_time` 的历史状态快照（用于延迟补偿新息计算）
    pub fn find_closest(&self, target_time: TimestampUs) -> Option<DelayedStateSnapshot> {
        if self.len == 0 || N == 0 {
            return None;
        }
        let mut best_idx = 0usize;
        let mut best_diff = u64::MAX;
        let start = self.start_idx();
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

    /// 以当前名义状态 `head` 作为最新端点，在历史环中插值得到 `target` 时刻的名义状态。
    ///
    /// - 环为空、或 `target` 不早于 `head.timestamp` 时直接返回 `head`（安全回退到当前状态）；
    /// - `target` 早于最旧快照（环尚年轻或观测过旧）时返回最旧快照；
    /// - 其余情况在相邻两帧之间线性插值（姿态 SLERP）。
    pub fn interpolate_to(
        &self,
        target: TimestampUs,
        head: DelayedStateSnapshot,
    ) -> DelayedStateSnapshot {
        if target >= head.timestamp || self.len == 0 || N == 0 {
            return head;
        }
        let start = self.start_idx();
        let mut prev = self.slots[start];
        if target <= prev.timestamp {
            return prev;
        }
        for offset in 1..=self.len {
            let next = if offset < self.len {
                self.slots[(start + offset) % N]
            } else {
                head
            };
            if target <= next.timestamp {
                let span = next.timestamp.saturating_sub(prev.timestamp);
                if span == 0 {
                    return next;
                }
                let u = target.saturating_sub(prev.timestamp) as f32 / span as f32;
                return prev.lerp(&next, u, target);
            }
            prev = next;
        }
        head
    }

    /// 将一次观测更新的修正量同步叠加到全部历史快照
    pub fn apply_correction(&mut self, c: &StateCorrection) {
        let start = self.start_idx();
        for offset in 0..self.len {
            self.slots[(start + offset) % N].apply_correction(c);
        }
    }
}

impl<const N: usize> Default for DelayBuffer<N> {
    fn default() -> Self {
        Self::new()
    }
}
