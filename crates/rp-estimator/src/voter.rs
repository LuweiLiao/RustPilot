//! 多 IMU 故障检测与三冗余通道投票器（`no_std`、零堆分配）。
//!
//! 面向 CUAV X7+ 三冗余 IMU 架构（ICM-42688-P + ICM-20689 × 2）：
//! - 持续监控各路 IMU 的采样新鲜度、时间戳冻结、加速度削波（clipping）、非有限值（NaN/Inf）；
//! - 计算两两陀螺与加速度一致性残差，在三路在线时通过 TMR（三模冗余）精确定位单路故障并隔离；
//! - 主 IMU 故障时自动无扰切换（bumpless transfer）至健康备用通道，不让故障毛刺污染输出。

use rp_bus::{ImuSample, TimestampUs};
use rp_math::{BodyFrd, Mps2, RadPerSec, Vec3};

/// 支持的最大冗余 IMU 通道数
pub const MAX_IMUS: usize = 3;

/// 多 IMU 融合输出策略
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum VoterMode {
    /// 优先输出当前主健康通道，故障时无扰切换至备用通道
    #[default]
    PrimaryWithFailover,
    /// 将所有当前健康通道等权平均融合；单路异常时立即剔除
    HealthyAverage,
}

/// 多 IMU 投票器配置参数
#[derive(Copy, Clone, Debug)]
pub struct VoterConfig {
    pub mode: VoterMode,
    /// 采样新鲜度超时阈值（微秒，默认 50 ms）
    pub stale_timeout_us: u64,
    /// 两两陀螺角速率一致性残差门限（rad/s，默认 0.35 rad/s ≈ 20°/s）
    pub gyro_disagreement_rad_s: f32,
    /// 两两加速度一致性残差门限（m/s²，默认 4.0 m/s²）
    pub accel_disagreement_mps2: f32,
    /// 温和偏离触发隔离的连续确认拍数（剧烈故障 > 3× 门限或削波/NaN/超时则立即隔离）
    pub fault_confirm_count: u8,
    /// 已隔离通道重新通过一致性检验后恢复健康所需的连续拍数（防抖动迟滞）
    pub recover_confirm_count: u16,
    /// 通道切换时的无扰平滑过渡拍数（0 表示硬切换；过渡基准为上一拍健康输出，绝不混入故障值）
    pub bumpless_blend_samples: u8,
}

impl Default for VoterConfig {
    fn default() -> Self {
        Self {
            mode: VoterMode::PrimaryWithFailover,
            stale_timeout_us: 50_000,
            gyro_disagreement_rad_s: 0.35,
            accel_disagreement_mps2: 4.0,
            fault_confirm_count: 3,
            recover_confirm_count: 50,
            bumpless_blend_samples: 8,
        }
    }
}

/// 单个 IMU 通道的实时健康诊断状态
#[derive(Copy, Clone, Debug, Default)]
pub struct ImuSlotHealth {
    pub imu_id: u8,
    pub registered: bool,
    pub fresh: bool,
    pub clipped: bool,
    pub isolated: bool,
    pub healthy: bool,
    pub gyro_residual_rad_s: f32,
    pub accel_residual_mps2: f32,
    pub fault_count: u32,
    pub sample_count: u32,
}

/// 投票器单拍融合与故障仲裁输出
#[derive(Copy, Clone, Debug, Default)]
pub struct VoterOutput {
    /// 选通或健康融合后的机体 IMU 样本（`imu_id` 设为 `active_imu`）
    pub sample: ImuSample,
    /// 当前主用活动 IMU 编号（0..MAX_IMUS）
    pub active_imu: u8,
    /// 各通道健康位掩码（bit0 = IMU0, bit1 = IMU1, bit2 = IMU2）
    pub healthy_mask: u8,
    /// 至少存在一路健康 IMU 时为 `true`
    pub healthy: bool,
    /// 累计通道无扰切换次数
    pub switch_count: u32,
    /// 各通道详细健康指标
    pub per_imu: [ImuSlotHealth; MAX_IMUS],
}

#[derive(Copy, Clone, Debug, Default)]
struct ImuSlot {
    latest: ImuSample,
    last_push_time: TimestampUs,
    has_sample: bool,
    duplicate_ts_streak: u8,
    fault_streak: u8,
    recover_streak: u16,
    health: ImuSlotHealth,
}

/// 三冗余多 IMU 故障检测与通道投票器（纯 `no_std`，零堆分配）
#[derive(Clone, Debug)]
pub struct MultiImuVoter {
    config: VoterConfig,
    slots: [ImuSlot; MAX_IMUS],
    active_imu: u8,
    healthy_mask: u8,
    switch_count: u32,
    has_last_good: bool,
    last_good_gyro: Vec3<BodyFrd, RadPerSec>,
    last_good_accel: Vec3<BodyFrd, Mps2>,
    blend_from_gyro: Vec3<BodyFrd, RadPerSec>,
    blend_from_accel: Vec3<BodyFrd, Mps2>,
    blend_remaining: u8,
}

impl MultiImuVoter {
    pub fn new(config: VoterConfig) -> Self {
        let mut slots = [ImuSlot::default(); MAX_IMUS];
        for (i, slot) in slots.iter_mut().enumerate() {
            slot.health.imu_id = i as u8;
        }
        Self {
            config,
            slots,
            active_imu: 0,
            healthy_mask: 0,
            switch_count: 0,
            has_last_good: false,
            last_good_gyro: Vec3::zero(),
            last_good_accel: Vec3::new(0.0, 0.0, -9.80665),
            blend_from_gyro: Vec3::zero(),
            blend_from_accel: Vec3::new(0.0, 0.0, -9.80665),
            blend_remaining: 0,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new(self.config);
    }

    pub fn config(&self) -> VoterConfig {
        self.config
    }

    pub fn active_imu(&self) -> u8 {
        self.active_imu
    }

    pub fn healthy_mask(&self) -> u8 {
        self.healthy_mask
    }

    pub fn switch_count(&self) -> u32 {
        self.switch_count
    }

    /// 注入某一路 IMU 的最新原始采样（`sample.imu_id` 须在 `0..MAX_IMUS` 内）
    pub fn push_sample(&mut self, sample: ImuSample) {
        let idx = sample.imu_id as usize;
        if idx >= MAX_IMUS {
            return;
        }
        let slot = &mut self.slots[idx];
        slot.health.registered = true;
        slot.health.sample_count = slot.health.sample_count.saturating_add(1);

        if slot.has_sample && sample.sample_time <= slot.last_push_time {
            slot.duplicate_ts_streak = slot.duplicate_ts_streak.saturating_add(1);
        } else {
            slot.duplicate_ts_streak = 0;
            slot.last_push_time = sample.sample_time;
        }

        slot.latest = sample;
        slot.has_sample = true;
    }

    /// 执行一次多通道故障检测、三模投票仲裁与无扰输出融合
    pub fn vote(&mut self, now_us: TimestampUs) -> VoterOutput {
        // 1. 单通道基础有效性检验：新鲜度、非冻结、有限值、非削波
        let mut basic_ok = [false; MAX_IMUS];
        for (slot, ok) in self.slots.iter_mut().zip(basic_ok.iter_mut()) {
            slot.health.gyro_residual_rad_s = 0.0;
            slot.health.accel_residual_mps2 = 0.0;

            if !slot.has_sample {
                slot.health.fresh = false;
                slot.health.clipped = false;
                slot.health.healthy = false;
                continue;
            }

            let age_us = now_us.saturating_sub(slot.last_push_time);
            let ts_frozen = slot.duplicate_ts_streak >= self.config.fault_confirm_count.max(1);
            let fresh = age_us <= self.config.stale_timeout_us && !ts_frozen;
            let finite = slot.latest.gyro.is_finite()
                && slot.latest.accel.is_finite()
                && slot.latest.temp_c.is_finite();
            let clipped = slot.latest.accel_clipped;

            slot.health.fresh = fresh;
            slot.health.clipped = clipped;

            if fresh && finite && !clipped {
                *ok = true;
            } else {
                slot.health.healthy = false;
                slot.recover_streak = 0;
                if !finite || clipped {
                    slot.health.fault_count = slot.health.fault_count.saturating_add(1);
                }
            }
        }

        // 2. 计算所有基础有效通道间的两两陀螺与加计残差矩阵
        let mut dg = [[0.0f32; MAX_IMUS]; MAX_IMUS];
        let mut da = [[0.0f32; MAX_IMUS]; MAX_IMUS];
        let mut basic_indices = [0usize; MAX_IMUS];
        let mut basic_count = 0usize;

        for (i, ok) in basic_ok.iter().enumerate() {
            if *ok {
                basic_indices[basic_count] = i;
                basic_count += 1;
            }
        }

        for a in 0..basic_count {
            for b in (a + 1)..basic_count {
                let i = basic_indices[a];
                let j = basic_indices[b];
                let g_diff = (self.slots[i].latest.gyro - self.slots[j].latest.gyro).norm();
                let a_diff = (self.slots[i].latest.accel - self.slots[j].latest.accel).norm();
                dg[i][j] = g_diff;
                dg[j][i] = g_diff;
                da[i][j] = a_diff;
                da[j][i] = a_diff;
            }
        }

        let g_thr = self.config.gyro_disagreement_rad_s.max(0.05);
        let a_thr = self.config.accel_disagreement_mps2.max(0.5);
        let severe_g_thr = g_thr * 3.0;
        let severe_a_thr = a_thr * 3.0;

        // 3. 一致性表决与故障隔离
        if basic_count == 3 {
            // 三模冗余（TMR）：若 j、k 互相一致，而 i 与 j、k 均偏离，则 i 为明确故障通道
            for i in 0..MAX_IMUS {
                let j = (i + 1) % MAX_IMUS;
                let k = (i + 2) % MAX_IMUS;

                let pair_jk_ok = dg[j][k] <= g_thr && da[j][k] <= a_thr;
                let g_res = if dg[i][j] < dg[i][k] {
                    dg[i][j]
                } else {
                    dg[i][k]
                };
                let a_res = if da[i][j] < da[i][k] {
                    da[i][j]
                } else {
                    da[i][k]
                };

                self.slots[i].health.gyro_residual_rad_s = g_res;
                self.slots[i].health.accel_residual_mps2 = a_res;

                let deviates_both = (dg[i][j] > g_thr || da[i][j] > a_thr)
                    && (dg[i][k] > g_thr || da[i][k] > a_thr);
                let severe_both = (dg[i][j] > severe_g_thr || da[i][j] > severe_a_thr)
                    && (dg[i][k] > severe_g_thr || da[i][k] > severe_a_thr);

                if pair_jk_ok && deviates_both {
                    self.slots[i].recover_streak = 0;
                    self.slots[i].fault_streak = self.slots[i].fault_streak.saturating_add(1);
                    if (severe_both
                        || self.slots[i].fault_streak >= self.config.fault_confirm_count)
                        && !self.slots[i].health.isolated
                    {
                        self.slots[i].health.isolated = true;
                        self.slots[i].health.fault_count =
                            self.slots[i].health.fault_count.saturating_add(1);
                    }
                } else if g_res <= g_thr && a_res <= a_thr {
                    self.slots[i].fault_streak = 0;
                    if self.slots[i].health.isolated {
                        self.slots[i].recover_streak =
                            self.slots[i].recover_streak.saturating_add(1);
                        if self.slots[i].recover_streak >= self.config.recover_confirm_count {
                            self.slots[i].health.isolated = false;
                            self.slots[i].recover_streak = 0;
                        }
                    }
                }
            }
        } else if basic_count == 2 {
            // 双冗余：两路比对；若发生分歧，保留与上一拍健康输出更接近或历史故障更少的一路
            let i = basic_indices[0];
            let j = basic_indices[1];
            let g_diff = dg[i][j];
            let a_diff = da[i][j];
            self.slots[i].health.gyro_residual_rad_s = g_diff;
            self.slots[j].health.gyro_residual_rad_s = g_diff;
            self.slots[i].health.accel_residual_mps2 = a_diff;
            self.slots[j].health.accel_residual_mps2 = a_diff;

            if g_diff <= g_thr && a_diff <= a_thr {
                for idx in [i, j] {
                    self.slots[idx].fault_streak = 0;
                    if self.slots[idx].health.isolated {
                        self.slots[idx].recover_streak =
                            self.slots[idx].recover_streak.saturating_add(1);
                        if self.slots[idx].recover_streak >= self.config.recover_confirm_count {
                            self.slots[idx].health.isolated = false;
                            self.slots[idx].recover_streak = 0;
                        }
                    }
                }
            } else if self.has_last_good {
                // 使用上一拍健康输出作为参考识别突跳通道
                let err_i = (self.slots[i].latest.gyro - self.last_good_gyro).norm();
                let err_j = (self.slots[j].latest.gyro - self.last_good_gyro).norm();
                let suspect = if err_i > err_j * 2.0 + g_thr {
                    Some(i)
                } else if err_j > err_i * 2.0 + g_thr {
                    Some(j)
                } else {
                    None
                };
                if let Some(bad) = suspect {
                    self.slots[bad].recover_streak = 0;
                    self.slots[bad].fault_streak = self.slots[bad].fault_streak.saturating_add(1);
                    let severe = g_diff > severe_g_thr || a_diff > severe_a_thr;
                    if (severe || self.slots[bad].fault_streak >= self.config.fault_confirm_count)
                        && !self.slots[bad].health.isolated
                    {
                        self.slots[bad].health.isolated = true;
                        self.slots[bad].health.fault_count =
                            self.slots[bad].health.fault_count.saturating_add(1);
                    }
                }
            }
        }

        // 4. 更新各路健康标记与位掩码
        let mut mask: u8 = 0;
        for (i, ok) in basic_ok.iter().enumerate() {
            let h = *ok && !self.slots[i].health.isolated;
            self.slots[i].health.healthy = h;
            if h {
                mask |= 1u8 << i;
            }
        }
        self.healthy_mask = mask;

        // 5. 选举活动主通道（当前主通道仍健康则保持不变，避免无谓切换；否则无扰切至最低编号健康通道）
        let prev_active = self.active_imu;
        let cur_ok =
            (prev_active as usize) < MAX_IMUS && self.slots[prev_active as usize].health.healthy;

        if !cur_ok && mask != 0 {
            for i in 0..MAX_IMUS {
                if self.slots[i].health.healthy {
                    self.active_imu = i as u8;
                    if self.has_last_good && self.active_imu != prev_active {
                        self.switch_count = self.switch_count.saturating_add(1);
                        self.blend_from_gyro = self.last_good_gyro;
                        self.blend_from_accel = self.last_good_accel;
                        self.blend_remaining = self.config.bumpless_blend_samples;
                    }
                    break;
                }
            }
        }

        // 6. 生成融合/选通输出样本
        let (mut out_sample, overall_healthy) = if mask != 0 {
            match self.config.mode {
                VoterMode::PrimaryWithFailover => {
                    let mut s = self.slots[self.active_imu as usize].latest;
                    s.imu_id = self.active_imu;
                    (s, true)
                }
                VoterMode::HealthyAverage => {
                    let mut g_sum = Vec3::<BodyFrd, RadPerSec>::zero();
                    let mut a_sum = Vec3::<BodyFrd, Mps2>::zero();
                    let mut t_sum = 0.0f32;
                    let mut count = 0u32;
                    let mut newest_ts = TimestampUs(0);
                    for i in 0..MAX_IMUS {
                        if self.slots[i].health.healthy {
                            g_sum = g_sum + self.slots[i].latest.gyro;
                            a_sum = a_sum + self.slots[i].latest.accel;
                            t_sum += self.slots[i].latest.temp_c;
                            if self.slots[i].latest.sample_time > newest_ts {
                                newest_ts = self.slots[i].latest.sample_time;
                            }
                            count += 1;
                        }
                    }
                    let inv = 1.0 / (count as f32);
                    (
                        ImuSample {
                            imu_id: self.active_imu,
                            sample_time: newest_ts,
                            gyro: g_sum * inv,
                            accel: a_sum * inv,
                            temp_c: t_sum * inv,
                            accel_clipped: false,
                        },
                        true,
                    )
                }
            }
        } else {
            // 全部通道均不健康时的安全降级：保持上一拍健康值（若无则输出零速率与静态重力）
            let fallback = ImuSample {
                imu_id: self.active_imu,
                sample_time: now_us,
                gyro: if self.has_last_good {
                    self.last_good_gyro
                } else {
                    Vec3::zero()
                },
                accel: if self.has_last_good {
                    self.last_good_accel
                } else {
                    Vec3::new(0.0, 0.0, -9.80665)
                },
                temp_c: 25.0,
                accel_clipped: true,
            };
            (fallback, false)
        };

        // 7. 无扰切换平滑过渡（仅基于上一拍健康输出向新健康通道插值，绝不混入故障通道）
        if overall_healthy && self.blend_remaining > 0 {
            let total = (self.config.bumpless_blend_samples as f32) + 1.0;
            let alpha = 1.0 - (self.blend_remaining as f32) / total;
            let one_minus = 1.0 - alpha;
            out_sample.gyro = self.blend_from_gyro * one_minus + out_sample.gyro * alpha;
            out_sample.accel = self.blend_from_accel * one_minus + out_sample.accel * alpha;
            self.blend_remaining -= 1;
        }

        if overall_healthy {
            self.has_last_good = true;
            self.last_good_gyro = out_sample.gyro;
            self.last_good_accel = out_sample.accel;
        }

        VoterOutput {
            sample: out_sample,
            active_imu: self.active_imu,
            healthy_mask: self.healthy_mask,
            healthy: overall_healthy,
            switch_count: self.switch_count,
            per_imu: [
                self.slots[0].health,
                self.slots[1].health,
                self.slots[2].health,
            ],
        }
    }
}

impl Default for MultiImuVoter {
    fn default() -> Self {
        Self::new(VoterConfig::default())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_imu(id: u8, ts_us: u64, gyro: [f32; 3], accel: [f32; 3], clipped: bool) -> ImuSample {
        ImuSample {
            imu_id: id,
            sample_time: TimestampUs(ts_us),
            gyro: Vec3::new(gyro[0], gyro[1], gyro[2]),
            accel: Vec3::new(accel[0], accel[1], accel[2]),
            temp_c: 35.0,
            accel_clipped: clipped,
        }
    }

    #[test]
    fn voter_isolates_faulty_primary_imu_and_fails_over_bumplessly() {
        let mut voter = MultiImuVoter::new(VoterConfig::default());

        // 阶段 1：三路健康运行 20 拍（500 Hz）
        for k in 1..=20u64 {
            let ts = k * 2000;
            voter.push_sample(make_imu(
                0,
                ts,
                [0.10, -0.05, 0.02],
                [0.0, 0.0, -9.81],
                false,
            ));
            voter.push_sample(make_imu(
                1,
                ts,
                [0.105, -0.048, 0.021],
                [0.02, -0.01, -9.80],
                false,
            ));
            voter.push_sample(make_imu(
                2,
                ts,
                [0.098, -0.052, 0.019],
                [-0.02, 0.01, -9.82],
                false,
            ));
            let out = voter.vote(TimestampUs(ts));
            assert!(out.healthy);
            assert_eq!(out.active_imu, 0);
            assert_eq!(out.healthy_mask, 0b111);
        }

        // 阶段 2：向主 IMU0 注入剧烈陀螺偏离故障（+6.0 rad/s）
        for k in 21..=35u64 {
            let ts = k * 2000;
            voter.push_sample(make_imu(
                0,
                ts,
                [6.10, -0.05, 0.02],
                [0.0, 0.0, -9.81],
                false,
            ));
            voter.push_sample(make_imu(
                1,
                ts,
                [0.105, -0.048, 0.021],
                [0.02, -0.01, -9.80],
                false,
            ));
            voter.push_sample(make_imu(
                2,
                ts,
                [0.098, -0.052, 0.019],
                [-0.02, 0.01, -9.82],
                false,
            ));
            let out = voter.vote(TimestampUs(ts));
            assert!(out.healthy);
            assert_eq!(
                out.active_imu, 1,
                "expected immediate switchover to IMU1 at step {k}"
            );
            assert_eq!(out.healthy_mask, 0b110);
            assert!(out.per_imu[0].isolated);
            // 故障毛刺绝对不能污染输出！
            assert!(
                (out.sample.gyro.x() - 0.105).abs() < 0.05,
                "fault leaked into voted gyro_x: {}",
                out.sample.gyro.x()
            );
        }
        assert_eq!(voter.switch_count(), 1);

        // 阶段 3：IMU1 发生超时冻结，自动切至 IMU2
        let stale_ts = 35 * 2000 + 80_000; // 距上一拍 80ms > 50ms 门限
        voter.push_sample(make_imu(
            2,
            stale_ts,
            [0.10, -0.05, 0.02],
            [0.0, 0.0, -9.81],
            false,
        ));
        let out = voter.vote(TimestampUs(stale_ts));
        assert!(out.healthy);
        assert_eq!(out.active_imu, 2);
        assert_eq!(out.healthy_mask, 0b100);
        assert_eq!(voter.switch_count(), 2);
    }

    #[test]
    fn voter_healthy_average_mode_excludes_clipped_imu() {
        let mut voter = MultiImuVoter::new(VoterConfig {
            mode: VoterMode::HealthyAverage,
            bumpless_blend_samples: 0,
            ..Default::default()
        });

        let ts = 2000u64;
        voter.push_sample(make_imu(0, ts, [0.0, 0.0, 0.0], [160.0, 0.0, 0.0], true));
        voter.push_sample(make_imu(1, ts, [0.2, 0.0, 0.0], [0.0, 0.0, -9.80], false));
        voter.push_sample(make_imu(2, ts, [0.4, 0.0, 0.0], [0.0, 0.0, -9.82], false));
        let out = voter.vote(TimestampUs(ts));

        assert!(out.healthy);
        assert_eq!(out.healthy_mask, 0b110);
        assert_eq!(out.active_imu, 1);
        assert!((out.sample.gyro.x() - 0.3).abs() < 1e-5);
        assert!((out.sample.accel.z() - (-9.81)).abs() < 1e-4);
    }
}
