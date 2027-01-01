//! 捷联惯导预测与稀疏对称协方差传播，以及以 IMU 驱动的 [`StateEstimator`] 实现。

use rp_bus::{ImuFiltered, TimestampUs, VehicleState};
use rp_math::{clamp_f32, BodyFrd, Mps2, RadPerSec, Vec3};

use super::math::{exp_so3, mat3_mul, mat3_mul_vec3, quat_to_dcm, skew3};
use super::{
    DelayedStateSnapshot, EskfCore, COV_LEN, GRAVITY_MSS, IDX_BA, IDX_BG, IDX_POS, IDX_THETA,
    IDX_VEL, STATE_DIM,
};
use crate::{LaneHealth, StateEstimator};

impl EskfCore {
    /// 捷联惯导预测步：四元数/速度/位置递推 + 15×15 误差状态转移矩阵 $F$ 与过程噪声 $Q$ 传播
    pub fn predict_imu(
        &mut self,
        dt_s: f32,
        gyro_frd: Vec3<BodyFrd, RadPerSec>,
        accel_frd: Vec3<BodyFrd, Mps2>,
    ) {
        let dt_us = if dt_s.is_finite() && dt_s > 0.0 {
            (dt_s * 1e6) as u64
        } else {
            0
        };
        let next_ts = TimestampUs(self.timestamp.as_u64().saturating_add(dt_us));
        self.predict_imu_at(next_ts, dt_s, gyro_frd, accel_frd);
    }

    /// 带显式硬件采样时间戳的 IMU 惯导预测步（同步维护延迟观测环）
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

        // 若超过 2 秒未收到 GNSS 融合，自动退出 GNSS 活跃态
        if self.gnss_active && timestamp.saturating_sub(self.gnss_last_fuse_us) > 2_000_000 {
            self.gnss_active = false;
        }

        // 1. 扣除零偏后的机体角速率与比力
        let omega = gyro_frd - self.gyro_bias;
        let accel = accel_frd - self.accel_bias;
        self.last_gyro_corr = omega;

        // 2. 当前旋转矩阵 R = R_{b->n}
        let r = quat_to_dcm(&self.att_b2n);

        // 3. 名义状态递推（中点姿态近似 / 梯形积分）
        let att_next = self.att_b2n.integrate_body_rate(omega, dt_s);
        let a_ned_raw = mat3_mul_vec3(&r, accel.raw);
        let acc_ned = [a_ned_raw[0], a_ned_raw[1], a_ned_raw[2] + GRAVITY_MSS];

        let half_dt2 = 0.5 * dt_s * dt_s;
        self.pos_ned = Vec3::new(
            clamp_f32(
                self.pos_ned.x() + self.vel_ned.x() * dt_s + acc_ned[0] * half_dt2,
                -1e5,
                1e5,
            ),
            clamp_f32(
                self.pos_ned.y() + self.vel_ned.y() * dt_s + acc_ned[1] * half_dt2,
                -1e5,
                1e5,
            ),
            clamp_f32(
                self.pos_ned.z() + self.vel_ned.z() * dt_s + acc_ned[2] * half_dt2,
                -1e5,
                1e5,
            ),
        );
        self.vel_ned = Vec3::new(
            clamp_f32(self.vel_ned.x() + acc_ned[0] * dt_s, -500.0, 500.0),
            clamp_f32(self.vel_ned.y() + acc_ned[1] * dt_s, -500.0, 500.0),
            clamp_f32(self.vel_ned.z() + acc_ned[2] * dt_s, -500.0, 500.0),
        );
        self.att_b2n = att_next;

        // 4. 构造离散误差状态转移矩阵 F 的稀疏非零 3×3 块并计算 P <- F P F^T + Q_d（对称上三角稀疏求解）
        self.propagate_covariance(&r, omega.raw, accel.raw, dt_s);

        // 5. 准静态重力倾角辅助（仅在无 GNSS 速度辅助且比力接近 1g 时启用）
        if self.config.enable_gravity_aiding && !self.gnss_active {
            self.fuse_gravity_internal(accel_frd, dt_s);
        }

        // 统一在预测+重力辅助末尾执行单次协方差对称化与正定界保护（省去 3 次冗余 sqrtf 扫描）
        self.enforce_covariance_bounds();

        // 6. 按设定周期向延迟观测环写入状态快照
        if self.delay_buf.is_empty()
            || timestamp.saturating_sub(self.last_snapshot_us)
                >= self.config.delay_snapshot_period_us
        {
            self.last_snapshot_us = timestamp;
            self.delay_buf.push(DelayedStateSnapshot {
                timestamp,
                att_b2n: self.att_b2n,
                vel_ned: self.vel_ned,
                pos_ned: self.pos_ned,
                gyro_bias: self.gyro_bias,
                accel_bias: self.accel_bias,
            });
        }

        // 7. 高频互补输出预测器：扣零偏 IMU 增量积分 + 向 EKF 状态平滑收敛
        let d_ang = [omega.x() * dt_s, omega.y() * dt_s, omega.z() * dt_s];
        let d_vel = [accel.x() * dt_s, accel.y() * dt_s, accel.z() * dt_s];
        self.step_output_predictor(d_ang, d_vel, dt_s);

        self.lane.healthy = self.is_state_finite();
    }

    /// 稀疏对称块结构计算 `P <- F P F^T + Q_d`：
    /// - Step A 仅计算非恒等的前 9 行（`theta`/`vel`/`pos`），`bg`/`ba` 6 行零拷贝直读；
    /// - Step B 仅计算 15×15 上三角（120 项而非 225 项）并对称镜像，右下 6×6 零乘法直传。
    pub(super) fn propagate_covariance(
        &mut self,
        r: &[[f32; 3]; 3],
        omega: [f32; 3],
        accel: [f32; 3],
        dt: f32,
    ) {
        // F_{00} = Exp(-[omega * dt]_x) 罗德里格斯旋转块
        let f00 = exp_so3([-omega[0] * dt, -omega[1] * dt, -omega[2] * dt]);
        // F_{10} = -R * [accel]_x * dt
        let a_skew = skew3(accel);
        let r_askew = mat3_mul(r, &a_skew);
        let mut f10 = [[0.0f32; 3]; 3];
        let mut f20 = [[0.0f32; 3]; 3];
        let mut f14 = [[0.0f32; 3]; 3];
        let mut f24 = [[0.0f32; 3]; 3];
        let half_dt2 = 0.5 * dt * dt;
        for i in 0..3 {
            for j in 0..3 {
                f10[i][j] = -r_askew[i][j] * dt;
                f20[i][j] = -r_askew[i][j] * half_dt2;
                f14[i][j] = -r[i][j] * dt;
                f24[i][j] = -r[i][j] * half_dt2;
            }
        }

        // Step A: tmp9 = (F * P)[0..9, 0..15]（仅算前 9 行，后 6 行恒等于 self.p[9..15, :]）
        let mut tmp9 = [[0.0f32; STATE_DIM]; 9];
        #[allow(clippy::needless_range_loop)]
        for col in 0..STATE_DIM {
            let p_th0 = self.p[col];
            let p_th1 = self.p[STATE_DIM + col];
            let p_th2 = self.p[2 * STATE_DIM + col];
            let p_ba0 = self.p[IDX_BA * STATE_DIM + col];
            let p_ba1 = self.p[(IDX_BA + 1) * STATE_DIM + col];
            let p_ba2 = self.p[(IDX_BA + 2) * STATE_DIM + col];

            for i in 0..3 {
                // 块行 0 (theta): F00 * P[0..3, col] - dt * P[9..12, col]
                tmp9[IDX_THETA + i][col] =
                    f00[i][0] * p_th0 + f00[i][1] * p_th1 + f00[i][2] * p_th2
                        - dt * self.p[(IDX_BG + i) * STATE_DIM + col];

                // 块行 1 (vel): F10 * P[0..3, col] + P[3..6, col] + F14 * P[12..15, col]
                let p_vi = self.p[(IDX_VEL + i) * STATE_DIM + col];
                tmp9[IDX_VEL + i][col] = p_vi
                    + f10[i][0] * p_th0
                    + f10[i][1] * p_th1
                    + f10[i][2] * p_th2
                    + f14[i][0] * p_ba0
                    + f14[i][1] * p_ba1
                    + f14[i][2] * p_ba2;

                // 块行 2 (pos): F20 * P[0..3, col] + dt * P[3..6, col] + P[6..9, col] + F24 * P[12..15, col]
                tmp9[IDX_POS + i][col] = dt * p_vi
                    + self.p[(IDX_POS + i) * STATE_DIM + col]
                    + f20[i][0] * p_th0
                    + f20[i][1] * p_th1
                    + f20[i][2] * p_th2
                    + f24[i][0] * p_ba0
                    + f24[i][1] * p_ba1
                    + f24[i][2] * p_ba2;
            }
        }

        // Step B: 仅计算对称上三角 P_next = tmp * F^T（row <= col）并镜像填充下三角
        let mut p_next = [0.0f32; COV_LEN];

        // B1: 前 9 行（row in 0..9）覆盖所有列 col >= row
        for (row, t_row) in tmp9.iter().enumerate() {
            let r_off = row * STATE_DIM;
            let t_th0 = t_row[0];
            let t_th1 = t_row[1];
            let t_th2 = t_row[2];
            let t_ba0 = t_row[IDX_BA];
            let t_ba1 = t_row[IDX_BA + 1];
            let t_ba2 = t_row[IDX_BA + 2];

            // 块列 0 (theta, col = 0..3)
            if row < 3 {
                for j in row..3 {
                    let v = t_th0 * f00[j][0] + t_th1 * f00[j][1] + t_th2 * f00[j][2]
                        - dt * t_row[IDX_BG + j];
                    p_next[r_off + j] = v;
                    p_next[j * STATE_DIM + row] = v;
                }
            }
            // 块列 1 (vel, col = 3..6)
            if row < 6 {
                let j_start = row.saturating_sub(IDX_VEL);
                for j in j_start..3 {
                    let col = IDX_VEL + j;
                    let v = t_row[col]
                        + t_th0 * f10[j][0]
                        + t_th1 * f10[j][1]
                        + t_th2 * f10[j][2]
                        + t_ba0 * f14[j][0]
                        + t_ba1 * f14[j][1]
                        + t_ba2 * f14[j][2];
                    p_next[r_off + col] = v;
                    p_next[col * STATE_DIM + row] = v;
                }
            }
            // 块列 2 (pos, col = 6..9)
            let j_start = row.saturating_sub(IDX_POS);
            for j in j_start..3 {
                let col = IDX_POS + j;
                let v = dt * t_row[IDX_VEL + j]
                    + t_row[col]
                    + t_th0 * f20[j][0]
                    + t_th1 * f20[j][1]
                    + t_th2 * f20[j][2]
                    + t_ba0 * f24[j][0]
                    + t_ba1 * f24[j][1]
                    + t_ba2 * f24[j][2];
                p_next[r_off + col] = v;
                p_next[col * STATE_DIM + row] = v;
            }
            // 块列 3 (bg) 与块列 4 (ba)：F^T 为恒等阵，直接拷贝并镜像到下三角
            for col in IDX_BG..STATE_DIM {
                let v = t_row[col];
                p_next[r_off + col] = v;
                p_next[col * STATE_DIM + row] = v;
            }
        }

        // B2: 右下 6×6 块（bg/ba 互协方差）：F_bg/ba 为单位阵，直接零乘法拷贝上三角并镜像
        for row in IDX_BG..STATE_DIM {
            let r_off = row * STATE_DIM;
            for col in row..STATE_DIM {
                let v = self.p[r_off + col];
                p_next[r_off + col] = v;
                p_next[col * STATE_DIM + row] = v;
            }
        }

        // Step C: 加入离散过程噪声 Q_d（各向同性噪声旋转后仍为对角阵）
        let q_th = self.config.gyro_noise_rad_s * self.config.gyro_noise_rad_s * dt;
        let q_v = self.config.accel_noise_mps2 * self.config.accel_noise_mps2 * dt;
        let q_p = (1.0 / 3.0) * q_v * dt * dt
            + self.config.pos_process_noise * self.config.pos_process_noise * dt;
        let q_bg = self.config.gyro_bias_rw * self.config.gyro_bias_rw * dt;
        let q_ba = self.config.accel_bias_rw * self.config.accel_bias_rw * dt;

        for i in 0..3 {
            p_next[(IDX_THETA + i) * STATE_DIM + (IDX_THETA + i)] += q_th;
            p_next[(IDX_VEL + i) * STATE_DIM + (IDX_VEL + i)] += q_v;
            p_next[(IDX_POS + i) * STATE_DIM + (IDX_POS + i)] += q_p;
            p_next[(IDX_BG + i) * STATE_DIM + (IDX_BG + i)] += q_bg;
            p_next[(IDX_BA + i) * STATE_DIM + (IDX_BA + i)] += q_ba;
        }

        self.p = p_next;
    }
}

impl StateEstimator for EskfCore {
    fn reset(&mut self) {
        EskfCore::reset(self);
    }

    fn update_imu(&mut self, imu: &ImuFiltered, dt_s: f32) -> VehicleState {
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

    fn lane_health(&self) -> LaneHealth {
        self.lane
    }
}
