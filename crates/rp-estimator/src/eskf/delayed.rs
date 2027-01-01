//! 时间对齐的延迟观测融合（`fuse_*_at`）与互补输出预测器接线。
//!
//! 滤波器本体运行在当前时刻 $t_k$，延迟观测 $z(t_{obs})$ 的新息以历史名义状态计算：
//! $$ y = z - h\big(\hat{\mathbf x}(t_{obs})\big), \qquad \hat{\mathbf x}(t_{obs}) = \mathrm{interp}(\text{DelayBuffer}, t_{obs}) $$
//! 误差态在 80–200 ms 的延迟窗口内近似恒定（$\delta\mathbf x(t_{obs}) \approx \delta\mathbf x(t_k)$），因此
//! 雅可比 $H$、协方差 $P$ 与增益 $K$ 均取当前时刻值，修正量 $K y$ 直接注入当前状态，并同步叠加到
//! 全部历史快照，保证下一帧延迟观测不会重复计入已修正的误差。
//! 与"以当前状态直接比较滞后观测"的朴素融合相比，该方法消除了 $v\,\Delta t$ / $a\,\Delta t$ 量级的系统性
//! 新息偏差，也就消除了快速机动时的 GNSS 滞后振荡。

use rp_bus::{TimestampUs, VehicleState};
use rp_math::{Meters, Mps, Vec3, WorldNed};

use super::delay_buffer::DelayedStateSnapshot;
use super::output_predictor::OutputPredictor;
use super::{EskfCore, FusionStatus};

impl EskfCore {
    /// 当前名义状态快照
    pub fn current_snapshot(&self) -> DelayedStateSnapshot {
        DelayedStateSnapshot {
            timestamp: self.timestamp,
            att_b2n: self.att_b2n,
            vel_ned: self.vel_ned,
            pos_ned: self.pos_ned,
            gyro_bias: self.gyro_bias,
            accel_bias: self.accel_bias,
        }
    }

    /// 观测时刻 `obs_time` 的插值历史名义状态；环为空或 `obs_time` 不早于当前时刻时回退到当前状态
    pub fn state_at(&self, obs_time: TimestampUs) -> DelayedStateSnapshot {
        self.delay_buf
            .interpolate_to(obs_time, self.current_snapshot())
    }

    /// 把一次观测更新（`before` → 当前）的修正量叠加到全部历史快照
    pub(super) fn commit_history_correction(&mut self, before: &DelayedStateSnapshot) {
        let c = before.correction_to(&self.current_snapshot());
        if !c.is_negligible() {
            self.delay_buf.apply_correction(&c);
        }
    }

    /// 时间对齐的延迟 GNSS 位置/速度融合（`obs_time` 为 GNSS 测量有效时刻）
    pub fn fuse_gnss_pos_vel_at(
        &mut self,
        obs_time: TimestampUs,
        pos_ned: Vec3<WorldNed, Meters>,
        vel_ned: Vec3<WorldNed, Mps>,
        r_pos: f32,
        r_vel: f32,
    ) -> FusionStatus {
        let reference = self.state_at(obs_time);
        self.fuse_gnss_with_reference(&reference, pos_ned, vel_ned, r_pos, r_vel)
    }

    /// 时间对齐的延迟气压高度融合
    pub fn fuse_baro_at(&mut self, obs_time: TimestampUs, alt_m: f32, r_var: f32) -> FusionStatus {
        let reference = self.state_at(obs_time);
        self.fuse_baro_with_reference(&reference, alt_m, r_var)
    }

    /// 时间对齐的延迟磁罗盘融合（新息用观测时刻姿态，雅可比用当前姿态）
    pub fn fuse_mag_at(
        &mut self,
        obs_time: TimestampUs,
        mag_body_ut: [f32; 3],
        declination_rad: f32,
        r_var: f32,
    ) -> FusionStatus {
        let reference = self.state_at(obs_time);
        self.fuse_mag_with_reference(&reference, mag_body_ut, declination_rad, r_var)
    }

    /// 互补输出预测器（高频零滞后、无阶跃的输出状态）
    pub fn output_predictor(&self) -> &OutputPredictor {
        &self.output
    }

    /// 输出预测器给出的平滑 `VehicleState`（姿态/速度/位置取自预测器，其余字段与 [`Self::vehicle_state`] 相同）
    pub fn output_vehicle_state(&self) -> VehicleState {
        let mut s = self.vehicle_state();
        if self.output.is_initialized() {
            s.att_b2n = self.output.attitude();
            s.vel_ned = self.output.velocity_ned();
            s.pos_ned = self.output.position_ned();
        }
        s
    }

    /// 预测步末尾驱动输出预测器：先用扣零偏 IMU 增量积分，再向 EKF 当前状态互补收敛
    pub(super) fn step_output_predictor(&mut self, d_ang: [f32; 3], d_vel: [f32; 3], dt_s: f32) {
        if self.output.is_initialized() {
            self.output.predict(self.timestamp, d_ang, d_vel, dt_s);
        }
        let snap = self.current_snapshot();
        self.output.correct(&snap, dt_s);
    }
}
