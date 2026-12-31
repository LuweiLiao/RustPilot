//! 辅助观测融合。当前仅有准静态重力矢量倾角辅助。

use rp_math::{BodyFrd, Mps2, Vec3, WorldNed};

use super::math::skew3;
use super::{EskfCore, GRAVITY_MSS, IDX_THETA};

impl EskfCore {
    /// 准静态重力矢量倾角辅助观测：`h(x) = R^T * [0, 0, -g]^T`，`H_theta = [g_b]_x`
    pub(super) fn fuse_gravity_internal(&mut self, accel_frd: Vec3<BodyFrd, Mps2>, dt_s: f32) {
        let a_corr = accel_frd - self.accel_bias;
        let anorm = a_corr.norm();
        let dev = libm::fabsf(anorm - GRAVITY_MSS);
        if dev > self.config.gravity_accel_tol_mps2 {
            return;
        }

        // 高角速率下的水平比力通常来自转弯或持续加速，不能当作重力方向。
        let gyro_norm = self.last_gyro_corr.norm();
        let gyro_norm_sq = gyro_norm * gyro_norm;
        let horizontal_specific_force_sq = a_corr.x() * a_corr.x() + a_corr.y() * a_corr.y();
        if gyro_norm_sq > 0.25 && horizontal_specific_force_sq > 1.0 {
            return;
        }

        // 采样率无关有效方差，并同时按比力偏差和角速率显著增大观测噪声。
        let r_base = self.config.gravity_r_per_sec / dt_s.max(1e-4);
        let r_var = r_base + 25.0 * dev * dev + 15.0 * gyro_norm_sq;
        let gate_sq = self.config.gravity_gate_sigma * self.config.gravity_gate_sigma;

        // 预测机体比力 g_b = R^T * [0, 0, -g]^T
        let expected_ned: Vec3<WorldNed, Mps2> = Vec3::new(0.0, 0.0, -GRAVITY_MSS);
        let g_b = self.att_b2n.inverse().transform(expected_ned).raw;
        let skew_gb = skew3(g_b);

        for axis in 0..3 {
            let y = a_corr.raw[axis] - g_b[axis];
            let nz = [
                (IDX_THETA, skew_gb[axis][0]),
                (IDX_THETA + 1, skew_gb[axis][1]),
                (IDX_THETA + 2, skew_gb[axis][2]),
            ];
            // 推迟到 predict_imu_at 末尾统一做单次协方差界限保护
            let _ = self.scalar_joseph_update_sparse(&nz, y, r_var, gate_sq, false);
        }
    }
}
