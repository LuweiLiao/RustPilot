//! 高频互补输出预测器（Output Predictor，PX4-ECL `calculateOutputStates` 同构）。
//!
//! 预测器以每帧 IMU 扣零偏后的增量角 $\Delta\boldsymbol\theta$ 与增量速度 $\Delta\mathbf v$
//! 独立做捷联积分，得到不受观测阶跃影响的连续输出；同时把自身在 EKF 状态时刻的历史输出
//! 与 EKF 状态比较，用互补增益把误差平滑吸收：
//!
//! - 姿态：$\boldsymbol\phi = \log(q_{ekf} \otimes q_{out}(t)^{-1})$，$q_{out} \leftarrow \exp(k_\theta \boldsymbol\phi) \otimes q_{out}$，$k_\theta = \Delta t / \tau_\theta$；
//! - 速度/位置：PI 跟踪 $\delta = e\,k + (\sum e)\,0.1 k^2$，$k = \Delta t / \tau_{vp}$。
//!
//! 修正量同时施加到历史输出环，使得以延迟融合时刻为基准的比较始终一致。误差超过安全阈值
//! （如 EKF 重置或首次锁定）时直接硬对齐到 EKF 状态。

use rp_bus::TimestampUs;
use rp_math::{clamp_f32, BodyFrd, Meters, Mps, Quat, Vec3, WorldNed};

use super::delay_buffer::DelayedStateSnapshot;
use super::math::{mat3_mul_vec3, quat_to_dcm};
use super::GRAVITY_MSS;

/// 输出预测器历史环深度
pub const OUTPUT_HISTORY_SLOTS: usize = 16;

#[derive(Copy, Clone, Debug, Default)]
struct OutputSample {
    timestamp: TimestampUs,
    att: Quat<BodyFrd, WorldNed>,
    vel: [f32; 3],
    pos: [f32; 3],
}

/// 零堆分配互补输出预测器
#[derive(Clone, Debug)]
pub struct OutputPredictor {
    cur: OutputSample,
    hist: [OutputSample; OUTPUT_HISTORY_SLOTS],
    write_idx: usize,
    len: usize,
    tau_att_s: f32,
    tau_vel_pos_s: f32,
    vel_err_integ: [f32; 3],
    pos_err_integ: [f32; 3],
    initialized: bool,
    last_att_err_rad: f32,
    last_vel_err_mps: f32,
    last_pos_err_m: f32,
    hard_reset_count: u32,
}

#[inline]
fn norm3(v: [f32; 3]) -> f32 {
    libm::sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
}

impl OutputPredictor {
    /// 姿态误差超过该值时硬对齐（rad）
    const HARD_RESET_ATT_RAD: f32 = 0.35;
    /// 位置误差超过该值时硬对齐（m）
    const HARD_RESET_POS_M: f32 = 20.0;
    /// 速度误差超过该值时硬对齐（m/s）
    const HARD_RESET_VEL_MPS: f32 = 10.0;

    pub fn new(tau_att_s: f32, tau_vel_pos_s: f32) -> Self {
        Self {
            cur: OutputSample::default(),
            hist: [OutputSample::default(); OUTPUT_HISTORY_SLOTS],
            write_idx: 0,
            len: 0,
            tau_att_s: clamp_f32(tau_att_s, 0.01, 10.0),
            tau_vel_pos_s: clamp_f32(tau_vel_pos_s, 0.01, 10.0),
            vel_err_integ: [0.0; 3],
            pos_err_integ: [0.0; 3],
            initialized: false,
            last_att_err_rad: 0.0,
            last_vel_err_mps: 0.0,
            last_pos_err_m: 0.0,
            hard_reset_count: 0,
        }
    }

    pub const fn is_initialized(&self) -> bool {
        self.initialized
    }

    pub const fn hard_reset_count(&self) -> u32 {
        self.hard_reset_count
    }

    /// 最近一次跟踪修正时的 (姿态误差 rad, 速度误差 m/s, 位置误差 m)
    pub const fn tracking_error(&self) -> (f32, f32, f32) {
        (
            self.last_att_err_rad,
            self.last_vel_err_mps,
            self.last_pos_err_m,
        )
    }

    pub fn attitude(&self) -> Quat<BodyFrd, WorldNed> {
        self.cur.att
    }

    pub fn velocity_ned(&self) -> Vec3<WorldNed, Mps> {
        Vec3::new(self.cur.vel[0], self.cur.vel[1], self.cur.vel[2])
    }

    pub fn position_ned(&self) -> Vec3<WorldNed, Meters> {
        Vec3::new(self.cur.pos[0], self.cur.pos[1], self.cur.pos[2])
    }

    pub const fn timestamp(&self) -> TimestampUs {
        self.cur.timestamp
    }

    /// 硬对齐到 EKF 状态并清空历史与积分项
    pub fn reset_to(&mut self, ekf: &DelayedStateSnapshot) {
        self.cur = OutputSample {
            timestamp: ekf.timestamp,
            att: ekf.att_b2n,
            vel: ekf.vel_ned.raw,
            pos: ekf.pos_ned.raw,
        };
        self.vel_err_integ = [0.0; 3];
        self.pos_err_integ = [0.0; 3];
        self.len = 0;
        self.write_idx = 0;
        self.push_hist();
        self.initialized = true;
    }

    fn push_hist(&mut self) {
        self.hist[self.write_idx] = self.cur;
        self.write_idx = (self.write_idx + 1) % OUTPUT_HISTORY_SLOTS;
        if self.len < OUTPUT_HISTORY_SLOTS {
            self.len += 1;
        }
    }

    /// 用扣零偏后的 IMU 增量做一次捷联积分（梯形位置积分）
    pub fn predict(
        &mut self,
        timestamp: TimestampUs,
        delta_angle_rad: [f32; 3],
        delta_vel_mps: [f32; 3],
        dt_s: f32,
    ) {
        if !self.initialized || !dt_s.is_finite() || dt_s <= 0.0 {
            return;
        }
        let r = quat_to_dcm(&self.cur.att);
        let dv_ned = mat3_mul_vec3(&r, delta_vel_mps);
        let v_old = self.cur.vel;
        for (i, v) in self.cur.vel.iter_mut().enumerate() {
            *v += dv_ned[i];
        }
        self.cur.vel[2] += GRAVITY_MSS * dt_s;
        for ((p, v0), v1) in self.cur.pos.iter_mut().zip(v_old).zip(self.cur.vel) {
            *p += 0.5 * (v0 + v1) * dt_s;
        }
        let da = delta_angle_rad;
        self.cur.att = self
            .cur
            .att
            .integrate_body_rate(Vec3::new(da[0], da[1], da[2]), 1.0);
        self.cur.timestamp = timestamp;
        self.push_hist();
    }

    fn closest_hist(&self, t: TimestampUs) -> OutputSample {
        let start = if self.len == OUTPUT_HISTORY_SLOTS {
            self.write_idx
        } else {
            0
        };
        let mut best = self.cur;
        let mut best_diff = self.cur.timestamp.as_u64().abs_diff(t.as_u64());
        for off in 0..self.len {
            let s = self.hist[(start + off) % OUTPUT_HISTORY_SLOTS];
            let d = s.timestamp.as_u64().abs_diff(t.as_u64());
            if d < best_diff {
                best_diff = d;
                best = s;
            }
        }
        best
    }

    /// 与 EKF 状态（可处于延迟融合时刻）比较，并以互补增益平滑吸收误差
    pub fn correct(&mut self, ekf: &DelayedStateSnapshot, dt_s: f32) {
        if !self.initialized {
            self.reset_to(ekf);
            return;
        }
        let dt = clamp_f32(dt_s, 1e-4, 0.5);
        let then = self.closest_hist(ekf.timestamp);
        let q_err: Quat<WorldNed, WorldNed> = Quat::compose(ekf.att_b2n, then.att.inverse());
        let phi = q_err.log_so3();
        let mut vel_err = [0.0f32; 3];
        let mut pos_err = [0.0f32; 3];
        for i in 0..3 {
            vel_err[i] = ekf.vel_ned.raw[i] - then.vel[i];
            pos_err[i] = ekf.pos_ned.raw[i] - then.pos[i];
        }
        self.last_att_err_rad = norm3(phi);
        self.last_vel_err_mps = norm3(vel_err);
        self.last_pos_err_m = norm3(pos_err);
        if !self.last_att_err_rad.is_finite()
            || self.last_att_err_rad > Self::HARD_RESET_ATT_RAD
            || self.last_vel_err_mps > Self::HARD_RESET_VEL_MPS
            || self.last_pos_err_m > Self::HARD_RESET_POS_M
        {
            self.hard_reset_count = self.hard_reset_count.saturating_add(1);
            self.reset_to(ekf);
            return;
        }

        let k_att = clamp_f32(dt / self.tau_att_s, 0.0, 1.0);
        let dq: Quat<WorldNed, WorldNed> =
            Quat::exp_so3([phi[0] * k_att, phi[1] * k_att, phi[2] * k_att]);
        let k_vp = clamp_f32(dt / self.tau_vel_pos_s, 0.0, 1.0);
        let mut dvel = [0.0f32; 3];
        let mut dpos = [0.0f32; 3];
        for i in 0..3 {
            self.vel_err_integ[i] = clamp_f32(self.vel_err_integ[i] + vel_err[i], -50.0, 50.0);
            self.pos_err_integ[i] = clamp_f32(self.pos_err_integ[i] + pos_err[i], -50.0, 50.0);
            dvel[i] = vel_err[i] * k_vp + self.vel_err_integ[i] * k_vp * k_vp * 0.1;
            dpos[i] = pos_err[i] * k_vp + self.pos_err_integ[i] * k_vp * k_vp * 0.1;
        }
        let apply = |s: &mut OutputSample| {
            s.att = Quat::compose(dq, s.att);
            for i in 0..3 {
                s.vel[i] += dvel[i];
                s.pos[i] += dpos[i];
            }
        };
        apply(&mut self.cur);
        for s in self.hist.iter_mut().take(self.len) {
            apply(s);
        }
    }
}

impl Default for OutputPredictor {
    fn default() -> Self {
        Self::new(0.25, 0.25)
    }
}
