//! 多通道健康评分与带滞回 / 驻留时间的主通道选择器（EK3_AFFINITY 风格，与滤波器类型无关）。
//!
//! 每条通道每个 IMU 周期给出一个瞬时误差分数
//! $$ s_k = \frac{\overline{r}_k}{r_{gate}} + w_{clip}\,\overline{c}_k + \frac{\overline{d}^{g}_k}{d^g_{thr}} + \frac{\overline{d}^{a}_k}{d^a_{thr}} + \mathbb 1_{stuck} $$
//! 其中 $\overline r_k$ 为新息检验比（$\sqrt{NIS}$）的低通值，$\overline c_k$ 为加计削波率，
//! $d^g_k = \min_{j\ne k}\|\boldsymbol\omega_k - \boldsymbol\omega_j\|$ 为陀螺与"最相近的其它 IMU"之间的分歧
//! （单个 IMU 故障时只有故障通道与所有通道都不一致），$d^a_k$ 同理。
//!
//! 切换规则：
//! 1. 硬切换：主通道 $s > s_{unhealthy}$ 连续 `unhealthy_dwell_samples` 拍，立即切到分数最低的健康通道；
//! 2. 软切换：累计相对误差 $A_k \mathrel{+}= (s_{active} - s_k)\,\Delta t$（下限 0），当 $A_k$ 超过阈值且距上次切换
//!    已超过 `min_dwell_s` 时切换；切换后全部累计量清零，防止抖振。

use rp_bus::TimestampUs;

/// 单通道在一个 IMU 周期提交给选择器的观测量
#[derive(Copy, Clone, Debug, Default)]
pub struct LaneSample {
    /// 本周期该通道 IMU 是否有数据
    pub present: bool,
    pub gyro_rad_s: [f32; 3],
    pub accel_mps2: [f32; 3],
    pub imu_healthy: bool,
    /// 最近一次观测融合的新息检验比 $\sqrt{NIS}$
    pub innovation_ratio: f32,
    /// 滤波器名义状态是否有限
    pub state_finite: bool,
}

/// 选择器参数
#[derive(Copy, Clone, Debug)]
pub struct LaneSwitchConfig {
    /// 陀螺 / 加计分歧门限（rad/s，m/s²）
    pub gyro_div_thresh: f32,
    pub accel_div_thresh: f32,
    /// 新息检验比归一化门限（σ）
    pub innov_gate: f32,
    /// 分歧与削波低通时间常数（s）
    pub div_tau_s: f32,
    /// 新息检验比低通时间常数（s）
    pub innov_tau_s: f32,
    pub clip_weight: f32,
    /// 判为不健康的分数阈值
    pub unhealthy_score: f32,
    pub unhealthy_dwell_samples: u16,
    /// 软切换累计相对误差阈值（分数·s）
    pub relative_switch_threshold: f32,
    /// 软切换最小驻留时间（s）
    pub min_dwell_s: f32,
    /// 连续完全相同的采样数达到该值判为冻结
    pub stuck_samples: u16,
}

impl Default for LaneSwitchConfig {
    fn default() -> Self {
        Self {
            gyro_div_thresh: 0.09,
            accel_div_thresh: 1.5,
            innov_gate: 5.0,
            div_tau_s: 0.02,
            innov_tau_s: 1.0,
            clip_weight: 2.0,
            unhealthy_score: 1.0,
            unhealthy_dwell_samples: 8,
            relative_switch_threshold: 1.0,
            min_dwell_s: 2.0,
            stuck_samples: 40,
        }
    }
}

/// 单通道健康评分明细
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct LaneScore {
    pub innovation: f32,
    pub clip_rate: f32,
    pub gyro_divergence: f32,
    pub accel_divergence: f32,
    pub stuck_count: u16,
    pub missing_count: u32,
    /// 总分（越低越好）
    pub score: f32,
    /// 相对主通道的累计误差优势
    pub relative_error: f32,
    pub unhealthy_streak: u16,
    pub healthy: bool,
}

/// 主通道切换时的无扰重置量（新通道减旧通道），下游控制器据此平移设定点
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct LaneResetEvent {
    pub timestamp: TimestampUs,
    pub from_lane: u8,
    pub to_lane: u8,
    pub pos_delta_ned: [f32; 3],
    pub vel_delta_ned: [f32; 3],
    pub yaw_delta_rad: f32,
}

/// 与滤波器无关的通道选择器
#[derive(Clone, Debug)]
pub struct LaneSelector<const N: usize> {
    cfg: LaneSwitchConfig,
    scores: [LaneScore; N],
    prev: [LaneSample; N],
    active: usize,
    switch_count: u32,
    since_switch_s: f32,
}

#[inline]
fn dist3(a: &[f32; 3], b: &[f32; 3]) -> f32 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    libm::sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
}

#[inline]
fn ema(prev: f32, x: f32, alpha: f32) -> f32 {
    prev + alpha * (x - prev)
}

impl<const N: usize> LaneSelector<N> {
    pub fn new(cfg: LaneSwitchConfig) -> Self {
        Self {
            cfg,
            scores: [LaneScore {
                healthy: true,
                ..LaneScore::default()
            }; N],
            prev: [LaneSample::default(); N],
            active: 0,
            switch_count: 0,
            since_switch_s: 0.0,
        }
    }

    pub const fn active(&self) -> usize {
        self.active
    }

    pub const fn switch_count(&self) -> u32 {
        self.switch_count
    }

    pub fn scores(&self) -> &[LaneScore; N] {
        &self.scores
    }

    pub fn config(&self) -> &LaneSwitchConfig {
        &self.cfg
    }

    fn divergences(samples: &[LaneSample; N], k: usize) -> (f32, f32) {
        let mut g = f32::INFINITY;
        let mut a = f32::INFINITY;
        for (j, s) in samples.iter().enumerate() {
            if j != k && s.present && s.imu_healthy {
                g = g.min(dist3(&samples[k].gyro_rad_s, &s.gyro_rad_s));
                a = a.min(dist3(&samples[k].accel_mps2, &s.accel_mps2));
            }
        }
        // 少于两个可比通道时无法判断分歧
        if g.is_finite() && N >= 3 {
            (g, a)
        } else {
            (0.0, 0.0)
        }
    }

    fn update_scores(&mut self, samples: &[LaneSample; N], dt: f32) {
        let c = self.cfg;
        let a_div = (dt / c.div_tau_s).clamp(0.0, 1.0);
        let a_inn = (dt / c.innov_tau_s).clamp(0.0, 1.0);
        let any_changed = (0..N).any(|k| {
            samples[k].present
                && (samples[k].gyro_rad_s != self.prev[k].gyro_rad_s
                    || samples[k].accel_mps2 != self.prev[k].accel_mps2)
        });
        for k in 0..N {
            let s = samples[k];
            let sc = &mut self.scores[k];
            if !s.present {
                sc.missing_count = sc.missing_count.saturating_add(1);
                sc.unhealthy_streak = sc.unhealthy_streak.saturating_add(1);
                sc.healthy = false;
                sc.score = 1e3;
                continue;
            }
            let (gd, ad) = Self::divergences(samples, k);
            sc.gyro_divergence = ema(sc.gyro_divergence, gd, a_div);
            sc.accel_divergence = ema(sc.accel_divergence, ad, a_div);
            let clipped = if s.imu_healthy { 0.0 } else { 1.0 };
            sc.clip_rate = ema(sc.clip_rate, clipped, a_div);
            let ratio = if s.innovation_ratio.is_finite() {
                s.innovation_ratio
            } else {
                10.0
            };
            sc.innovation = ema(sc.innovation, ratio, a_inn);
            let identical =
                s.gyro_rad_s == self.prev[k].gyro_rad_s && s.accel_mps2 == self.prev[k].accel_mps2;
            let others_changed = any_changed
                && (0..N).any(|j| {
                    j != k
                        && samples[j].present
                        && (samples[j].gyro_rad_s != self.prev[j].gyro_rad_s
                            || samples[j].accel_mps2 != self.prev[j].accel_mps2)
                });
            sc.stuck_count = if identical && others_changed {
                sc.stuck_count.saturating_add(1)
            } else if identical {
                sc.stuck_count
            } else {
                0
            };
            let stuck = if sc.stuck_count >= c.stuck_samples {
                1.0 + c.unhealthy_score
            } else {
                0.0
            };
            sc.score = sc.innovation / c.innov_gate
                + c.clip_weight * sc.clip_rate
                + sc.gyro_divergence / c.gyro_div_thresh
                + sc.accel_divergence / c.accel_div_thresh
                + stuck;
            if !s.state_finite || !sc.score.is_finite() {
                sc.score = 1e3;
            }
            let bad = sc.score > c.unhealthy_score;
            sc.unhealthy_streak = if bad {
                sc.unhealthy_streak.saturating_add(1)
            } else {
                0
            };
            sc.healthy = !bad || sc.unhealthy_streak < c.unhealthy_dwell_samples;
        }
        self.prev = *samples;
    }

    /// 提交一个 IMU 周期的各通道观测，返回 `Some((from, to))` 表示发生了主通道切换
    pub fn step(&mut self, samples: &[LaneSample; N], dt_s: f32) -> Option<(usize, usize)> {
        if N == 0 {
            return None;
        }
        let dt = if dt_s.is_finite() && dt_s > 0.0 {
            dt_s.min(0.5)
        } else {
            0.0
        };
        self.update_scores(samples, dt);
        self.since_switch_s += dt;
        let act = self.active;
        let s_act = self.scores[act].score;
        let mut best = act;
        let mut best_score = f32::INFINITY;
        for k in 0..N {
            let sc = &mut self.scores[k];
            if k == act {
                sc.relative_error = 0.0;
                continue;
            }
            let lim = 2.0 * self.cfg.relative_switch_threshold;
            sc.relative_error = (sc.relative_error + (s_act - sc.score) * dt).clamp(0.0, lim);
            if sc.healthy && sc.unhealthy_streak == 0 && sc.score < best_score {
                best = k;
                best_score = sc.score;
            }
        }
        if best == act {
            return None;
        }
        let hard = !self.scores[act].healthy;
        let soft = self.scores[best].relative_error >= self.cfg.relative_switch_threshold
            && self.since_switch_s >= self.cfg.min_dwell_s;
        if !(hard || soft) {
            return None;
        }
        self.active = best;
        self.switch_count = self.switch_count.saturating_add(1);
        self.since_switch_s = 0.0;
        for sc in &mut self.scores {
            sc.relative_error = 0.0;
        }
        Some((act, best))
    }
}
