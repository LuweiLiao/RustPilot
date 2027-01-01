//! 24 态捷联惯导预测、过程噪声、误差态注入、延迟环维护与准静态重力倾角辅助。

use rp_bus::{ImuFiltered, TimestampUs, VehicleState};
use rp_math::{clamp_f32, BodyFrd, Mps2, RadPerSec, Vec3, WorldNed};

use super::covariance::{self, TransitionBlocks};
use super::{Eskf3Core, EKF3_STATE_DIM as N};
use crate::eskf::math::{mat3_mul_vec3, quat_to_dcm, skew3};
use crate::eskf::{DelayedStateSnapshot, GRAVITY_MSS};
use crate::{FusionStatus, LaneHealth, StateEstimator};

#[inline]
fn clamp_add<F, U>(v: Vec3<F, U>, d: &[f32], lim: f32) -> Vec3<F, U> {
    Vec3::new(
        clamp_f32(v.x() + d[0], -lim, lim),
        clamp_f32(v.y() + d[1], -lim, lim),
        clamp_f32(v.z() + d[2], -lim, lim),
    )
}

impl Eskf3Core {
    /// 以 `ImuFiltered` 驱动一步预测（IMU 不健康时仅做姿态积分并累计削波计数）
    pub fn predict_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        if imu.healthy {
            self.predict_imu_at(imu.sample_time, dt_s, imu.gyro, imu.accel);
        } else {
            self.lane.accel_clipped_count = self.lane.accel_clipped_count.saturating_add(1);
            if imu.gyro.is_finite() && dt_s.is_finite() && dt_s > 0.0 && dt_s <= 0.5 {
                let omega = imu.gyro - self.gyro_bias;
                self.last_gyro_corr = omega;
                self.att_b2n = self.att_b2n.integrate_body_rate(omega, dt_s);
            }
            self.timestamp = imu.sample_time;
        }
        self.vehicle_state()
    }

    /// 带硬件采样时间戳的 24 态预测：名义状态递推 + $P \leftarrow FPF^T + Q$ + 延迟环 + 输出预测器
    pub fn predict_imu_at(
        &mut self,
        timestamp: TimestampUs,
        dt_s: f32,
        gyro_frd: Vec3<BodyFrd, RadPerSec>,
        accel_frd: Vec3<BodyFrd, Mps2>,
    ) {
        if !dt_s.is_finite()
            || dt_s <= 0.0
            || dt_s > 0.5
            || !gyro_frd.is_finite()
            || !accel_frd.is_finite()
        {
            return;
        }
        self.timestamp = timestamp;
        self.stats.imu_predict_count = self.stats.imu_predict_count.saturating_add(1);
        if self.gnss.active && timestamp.saturating_sub(self.gnss.last_fuse_us) > 2_000_000 {
            self.gnss.active = false;
        }

        let omega = gyro_frd - self.gyro_bias;
        let accel = accel_frd - self.accel_bias;
        self.last_gyro_corr = omega;
        self.last_accel_corr = accel;

        let r = quat_to_dcm(&self.att_b2n);
        let a_ned = mat3_mul_vec3(&r, accel.raw);
        let acc = [a_ned[0], a_ned[1], a_ned[2] + GRAVITY_MSS];
        let half_dt2 = 0.5 * dt_s * dt_s;
        let dp = [
            self.vel_ned.x() * dt_s + acc[0] * half_dt2,
            self.vel_ned.y() * dt_s + acc[1] * half_dt2,
            self.vel_ned.z() * dt_s + acc[2] * half_dt2,
        ];
        self.pos_ned = clamp_add(self.pos_ned, &dp, 1e5);
        self.vel_ned = clamp_add(
            self.vel_ned,
            &[acc[0] * dt_s, acc[1] * dt_s, acc[2] * dt_s],
            500.0,
        );
        self.att_b2n = self.att_b2n.integrate_body_rate(omega, dt_s);

        let blk = TransitionBlocks::new(&r, omega.raw, accel.raw, dt_s);
        let q = self.process_noise(dt_s);
        covariance::propagate(&mut self.covariance, &blk, &q);

        if self.config.enable_gravity_aiding && !self.gnss.active {
            self.fuse_gravity(accel, dt_s);
        }
        covariance::enforce_bounds(&mut self.covariance);

        if self.delay_buf.is_empty()
            || timestamp.saturating_sub(self.last_snapshot_us)
                >= self.config.delay_snapshot_period_us
        {
            self.last_snapshot_us = timestamp;
            self.delay_buf.push(self.current_snapshot());
        }

        let d_ang = [omega.x() * dt_s, omega.y() * dt_s, omega.z() * dt_s];
        let d_vel = [accel.x() * dt_s, accel.y() * dt_s, accel.z() * dt_s];
        if self.output.is_initialized() {
            self.output.predict(timestamp, d_ang, d_vel, dt_s);
        }
        let snap = self.current_snapshot();
        self.output.correct(&snap, dt_s);

        self.lane.healthy = self.is_state_finite();
    }

    /// 离散过程噪声对角阵 $Q_d$（扩展态停用时冻结其方差）
    fn process_noise(&self, dt: f32) -> [f32; N] {
        let c = &self.config;
        let e = &self.ext_cfg;
        let sq = |v: f32| v * v;
        let q_v = sq(c.accel_noise_mps2) * dt;
        let mut q = [0.0f32; N];
        for i in 0..3 {
            q[i] = sq(c.gyro_noise_rad_s) * dt;
            q[3 + i] = q_v;
            q[6 + i] = q_v * dt * dt / 3.0 + sq(c.pos_process_noise) * dt;
            q[9 + i] = sq(c.gyro_bias_rw) * dt;
            q[12 + i] = sq(c.accel_bias_rw) * dt;
        }
        if self.extended_enabled {
            q[15] = sq(e.wind_process_noise) * dt;
            q[16] = q[15];
            for i in 0..3 {
                q[17 + i] = sq(e.mag_earth_process_noise) * dt;
                q[20 + i] = sq(e.mag_body_process_noise) * dt;
            }
            let v_h = libm::sqrtf(sq(self.vel_ned.x()) + sq(self.vel_ned.y()));
            q[23] = (sq(e.terrain_process_noise) + sq(e.terrain_gradient * v_h)) * dt;
        }
        q
    }

    /// 标量观测更新：Joseph 协方差更新 + 误差态注入（不做界保护，由调用方在一组观测后统一执行）
    pub(super) fn scalar_update(
        &mut self,
        h_nz: &[(usize, f32)],
        y: f32,
        r_var: f32,
        gate_nis: f32,
    ) -> FusionStatus {
        match covariance::joseph_scalar(&mut self.covariance, h_nz, y, r_var, gate_nis) {
            Ok((nis, dx)) => {
                self.inject(&dx);
                FusionStatus::Accepted { nis }
            }
            Err(status) => status,
        }
    }

    /// 一组观测更新完成后：协方差界保护 + 把修正量同步叠加到延迟历史环
    pub(super) fn finish_update(&mut self, before: &DelayedStateSnapshot) {
        covariance::enforce_bounds(&mut self.covariance);
        let c = before.correction_to(&self.current_snapshot());
        if !c.is_negligible() {
            self.delay_buf.apply_correction(&c);
        }
    }

    fn inject(&mut self, dx: &[f32; N]) {
        let dth = [
            clamp_f32(dx[0], -0.5, 0.5),
            clamp_f32(dx[1], -0.5, 0.5),
            clamp_f32(dx[2], -0.5, 0.5),
        ];
        self.att_b2n = self
            .att_b2n
            .integrate_body_rate(Vec3::new(dth[0], dth[1], dth[2]), 1.0);
        self.vel_ned = clamp_add(self.vel_ned, &dx[3..6], 500.0);
        self.pos_ned = clamp_add(self.pos_ned, &dx[6..9], 1e5);
        self.gyro_bias = clamp_add(self.gyro_bias, &dx[9..12], 0.5);
        self.accel_bias = clamp_add(self.accel_bias, &dx[12..15], 3.0);
        if self.extended_enabled {
            let ext = &mut self.extended;
            for i in 0..2 {
                ext.wind_ne_mps[i] = clamp_f32(ext.wind_ne_mps[i] + dx[15 + i], -80.0, 80.0);
            }
            for i in 0..3 {
                ext.mag_earth_ut[i] = clamp_f32(ext.mag_earth_ut[i] + dx[17 + i], -200.0, 200.0);
                ext.mag_body_ut[i] = clamp_f32(ext.mag_body_ut[i] + dx[20 + i], -200.0, 200.0);
            }
            ext.terrain_height_m = clamp_f32(ext.terrain_height_m + dx[23], -1e4, 1e4);
        }
        if dth.iter().any(|v| libm::fabsf(*v) > 1e-3) {
            covariance::apply_theta_reset(&mut self.covariance, dth);
        }
    }

    /// 准静态重力倾角辅助：$h = R^T[0,0,-g]^T$，$H_\theta = [\mathbf g_b]_\times$
    fn fuse_gravity(&mut self, a_corr: Vec3<BodyFrd, Mps2>, dt_s: f32) {
        let dev = libm::fabsf(a_corr.norm() - GRAVITY_MSS);
        if dev > self.config.gravity_accel_tol_mps2 {
            return;
        }
        let gyro_sq = self.last_gyro_corr.norm_sq();
        let horiz_sq = a_corr.x() * a_corr.x() + a_corr.y() * a_corr.y();
        if gyro_sq > 0.25 && horiz_sq > 1.0 {
            return;
        }
        let r_var =
            self.config.gravity_r_per_sec / dt_s.max(1e-4) + 25.0 * dev * dev + 15.0 * gyro_sq;
        let gate = self.config.gravity_gate_sigma * self.config.gravity_gate_sigma;
        let g_ned: Vec3<WorldNed, Mps2> = Vec3::new(0.0, 0.0, -GRAVITY_MSS);
        let g_b = self.att_b2n.inverse().transform(g_ned).raw;
        let sk = skew3(g_b);
        for axis in 0..3 {
            let h = [(0, sk[axis][0]), (1, sk[axis][1]), (2, sk[axis][2])];
            let _ = self.scalar_update(&h, a_corr.raw[axis] - g_b[axis], r_var, gate);
        }
    }

    pub(super) fn is_state_finite(&self) -> bool {
        self.att_b2n.is_finite()
            && self.vel_ned.is_finite()
            && self.pos_ned.is_finite()
            && self.gyro_bias.is_finite()
            && self.accel_bias.is_finite()
    }
}

impl StateEstimator for Eskf3Core {
    fn reset(&mut self) {
        Eskf3Core::reset(self);
    }

    fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
        self.predict_imu(imu, dt_s)
    }

    fn lane_health(&self) -> LaneHealth {
        self.lane
    }
}
