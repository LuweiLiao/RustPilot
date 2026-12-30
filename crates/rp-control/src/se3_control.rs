//! 基于单位对偶四元数（Unit Dual Quaternion）的 6-DOF $SE(3)$ 耦合位姿控制器（纯 `no_std`，零堆分配）。
//!
//! 适用场景：
//! - 全驱动 6-DOF 水下机器人（BlueROV2 Heavy 等，8 推进器矢量分配 `Submarine6DofAllocator`）
//! - 全驱动倾转多旋翼 / 万向推力无人机 / 尾座式垂直起降载具
//! - 需要同时在 $SE(3)$ 上无奇异跟踪三维位置与全姿态（含 $\pm 90^\circ$ 垂直悬停、$180^\circ$ 倒飞）的刚体系统
//!
//! 控制律（全局无欧拉角奇点）：
//! 1. 在 $SE(3)$ 流形上计算局部相对对偶四元数误差：$\hat{q}_e = \hat{q}^{-1} \otimes \hat{q}_d$（自动双覆盖最短路径对齐）；
//! 2. 提取姿态李代数误差 $\mathbf{e}_R = \mathrm{Log}_{SO(3)}(q_{r,e})$ 与位置误差（直达体坐标误差
//!    $\mathbf{e}_{p,b} = \mathrm{trans}(\hat{q}_e)$ 或耦合螺旋旋量 $\boldsymbol{\rho} = \mathrm{Log}_{SE(3)}(\hat{q}_e).\rho$）；
//! 3. 结合机体速度误差 $\mathbf{e}_{v,b} = \mathbf{v}_{d,b} - R^T \mathbf{v}_{\text{ned}}$、角速度误差与机体系重力补偿
//!    $R^T [0, 0, -f_g]$，直接输出 6-DOF `ControlWrench`。

use rp_bus::{ImuFiltered, VehicleState};
use rp_math::{clamp_f32, BodyFrd, Dimensionless, DualQuat, Mps, RadPerSec, Vec3, WorldNed};

use crate::{AllocationStatus, ControlWrench};

/// 6-DOF 对偶四元数 $SE(3)$ 控制器配置
#[derive(Copy, Clone, Debug)]
pub struct DualQuatSe3Config {
    /// 机体三轴位置比例增益 `[kx, ky, kz]`（1/s，输出期望机体速度）
    pub pos_kp: [f32; 3],
    /// 机体三轴速度比例增益 `[kvx, kvy, kvz]`（归一化力 / (m/s)）
    pub vel_kp: [f32; 3],
    /// 机体三轴速度积分增益（归一化力 / m）
    pub vel_ki: [f32; 3],
    /// 期望机体速度上限（m/s）
    pub max_vel_mps: f32,
    /// 姿态 $SO(3)$ 李代数角度比例增益 `[kr_x, kr_y, kr_z]`（rad/s per rad）
    pub att_kp: [f32; 3],
    /// 角速率比例增益 `[kw_x, kw_y, kw_z]`（归一化力矩 / (rad/s)）
    pub rate_kp: [f32; 3],
    /// 角速率积分增益
    pub rate_ki: [f32; 3],
    /// 角速率微分阻尼增益
    pub rate_kd: [f32; 3],
    /// 期望角速率限幅（rad/s）
    pub max_rate_rad_s: f32,
    /// 归一化悬停重力补偿幅值（`0.0` = 中性浮力潜器/太空；`~0.5` = 典型推重比 2:1 空中飞行器）
    pub gravity_comp_norm: f32,
    /// D 项一阶低通截止频率（Hz）
    pub d_lpf_hz: f32,
    /// `true` 使用 $\mathfrak{se}(3)$ 螺旋耦合平移旋量 $\boldsymbol{\rho}$；`false` 使用机体系直达平移误差 $\mathbf{e}_{p,b}$
    pub screw_coupling: bool,
}

impl Default for DualQuatSe3Config {
    fn default() -> Self {
        Self {
            pos_kp: [1.2, 1.2, 1.4],
            vel_kp: [0.35, 0.35, 0.40],
            vel_ki: [0.05, 0.05, 0.08],
            max_vel_mps: 5.0,
            att_kp: [4.5, 4.5, 3.5],
            rate_kp: [0.22, 0.22, 0.20],
            rate_ki: [0.04, 0.04, 0.03],
            rate_kd: [0.008, 0.008, 0.004],
            max_rate_rad_s: 5.0,
            gravity_comp_norm: 0.0,
            d_lpf_hz: 25.0,
            screw_coupling: false,
        }
    }
}

/// 6-DOF $SE(3)$ 刚体位姿与前馈旋量目标
#[derive(Copy, Clone, Debug, Default)]
pub struct Pose6DSetpoint {
    /// 期望刚体位姿（单位对偶四元数 `BodyFrd -> WorldNed`）
    pub pose_b2n: DualQuat<BodyFrd, WorldNed>,
    /// 期望前馈机体线速度（m/s）
    pub vel_body_ff: Vec3<BodyFrd, Mps>,
    /// 期望前馈机体角速度（rad/s）
    pub omega_body_ff: Vec3<BodyFrd, RadPerSec>,
    /// 附加自由度（襟翼/机械臂等）
    pub aux: [f32; 4],
}

/// 对偶四元数 6-DOF $SE(3)$ 耦合控制器
#[derive(Clone, Debug)]
pub struct DualQuatSe3Controller {
    pub config: DualQuatSe3Config,
    vel_int: [f32; 3],
    rate_int: [f32; 3],
    prev_gyro: [f32; 3],
    filtered_d: [f32; 3],
    initialized: bool,
}

impl Default for DualQuatSe3Controller {
    fn default() -> Self {
        Self::new(DualQuatSe3Config::default())
    }
}

impl DualQuatSe3Controller {
    pub const fn new(config: DualQuatSe3Config) -> Self {
        Self {
            config,
            vel_int: [0.0; 3],
            rate_int: [0.0; 3],
            prev_gyro: [0.0; 3],
            filtered_d: [0.0; 3],
            initialized: false,
        }
    }

    pub fn reset(&mut self) {
        self.vel_int = [0.0; 3];
        self.rate_int = [0.0; 3];
        self.prev_gyro = [0.0; 3];
        self.filtered_d = [0.0; 3];
        self.initialized = false;
    }

    /// 执行单步 $SE(3)$ 对偶四元数位姿闭环控制，直接输出 6-DOF `ControlWrench`
    ///
    /// 输出约定与 `ControlWrench` / `Submarine6DofAllocator` 完全一致：
    /// - `force_body = [Surge(+前), Sway(+右), Heave(+上 = -FRD_Z)]`
    /// - `torque_body = [Roll(+右倾), Pitch(+抬头), Yaw(+右转)]`
    pub fn update(
        &mut self,
        dt_s: f32,
        target: &Pose6DSetpoint,
        state: &VehicleState,
        imu: &ImuFiltered,
        prev_sat: AllocationStatus,
    ) -> ControlWrench {
        let dt = clamp_f32(dt_s, 1e-4, 0.05);
        let gyro = imu.gyro.raw;

        // D 项一阶低通滤波
        let rc = 1.0 / (core::f32::consts::TAU * self.config.d_lpf_hz.max(5.0));
        let d_alpha = clamp_f32(dt / (rc + dt), 0.001, 1.0);
        for (i, &g) in gyro.iter().enumerate() {
            let raw_d = if self.initialized {
                (g - self.prev_gyro[i]) / dt
            } else {
                0.0
            };
            self.filtered_d[i] += d_alpha * (raw_d - self.filtered_d[i]);
        }
        self.prev_gyro = gyro;
        self.initialized = true;

        // 1. SE(3) 单位对偶四元数相对位姿误差：q_hat_e = q_hat^-1 * q_hat_d
        let cur_pose = state.pose_b2n();
        let rel_pose = cur_pose.relative_to(target.pose_b2n);
        let (att_err, rho_err) = rel_pose.log_se3();
        let pos_err_frd = if self.config.screw_coupling {
            rho_err
        } else {
            rel_pose.translation().raw
        };

        // 2. 位置-速度外内环（机体 FRD 坐标系）
        let vel_body = state.vel_body().raw;
        // 将目标期望前馈速度从目标体帧映射至当前体帧：R_e * v_d
        let vel_ff_body = rel_pose.rotation().transform(target.vel_body_ff).raw;

        // 重力补偿：NED 向上抵抗重力 [0, 0, -g_comp] 旋转至当前机体 FRD 系
        let g_comp_frd = if self.config.gravity_comp_norm.abs() > 1e-6 {
            state
                .att_b2n
                .inverse()
                .transform(Vec3::<WorldNed, Dimensionless>::new(
                    0.0,
                    0.0,
                    -self.config.gravity_comp_norm,
                ))
                .raw
        } else {
            [0.0; 3]
        };

        let vmax = self.config.max_vel_mps.max(0.2);
        let mut force_frd = [0.0f32; 3];
        for i in 0..3 {
            let v_des = clamp_f32(
                self.config.pos_kp[i] * pos_err_frd[i] + vel_ff_body[i],
                -vmax,
                vmax,
            );
            let v_err = v_des - vel_body[i];
            if !prev_sat.thrust_saturated {
                self.vel_int[i] = clamp_f32(
                    self.vel_int[i] + v_err * self.config.vel_ki[i] * dt,
                    -0.4,
                    0.4,
                );
            }
            force_frd[i] = clamp_f32(
                self.config.vel_kp[i] * v_err + self.vel_int[i] + g_comp_frd[i],
                -1.0,
                1.0,
            );
        }

        // 3. 姿态-角速率 $SO(3)$ 李代数控制
        let omega_ff_body = rel_pose.rotation().transform(target.omega_body_ff).raw;
        let wmax = self.config.max_rate_rad_s.max(0.5);
        let sat = [
            prev_sat.roll_saturated,
            prev_sat.pitch_saturated,
            prev_sat.yaw_saturated,
        ];
        let mut torque = [0.0f32; 3];
        for i in 0..3 {
            let w_des = clamp_f32(
                self.config.att_kp[i] * att_err[i] + omega_ff_body[i],
                -wmax,
                wmax,
            );
            let w_err = w_des - gyro[i];
            if !sat[i] {
                self.rate_int[i] = clamp_f32(
                    self.rate_int[i] + w_err * self.config.rate_ki[i] * dt,
                    -0.35,
                    0.35,
                );
            }
            torque[i] = clamp_f32(
                self.config.rate_kp[i] * w_err + self.rate_int[i]
                    - self.config.rate_kd[i] * self.filtered_d[i],
                -1.0,
                1.0,
            );
        }

        // 映射 FRD 力至 ControlWrench ([+前, +右, +上 = -FRD_Z])
        ControlWrench {
            force_body: [force_frd[0], force_frd[1], -force_frd[2]],
            torque_body: torque,
            aux: target.aux,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f32::consts::{FRAC_PI_2, PI};
    use rp_math::{Meters, Mps2, Quat};

    fn run_6dof_closed_loop(screw_coupling: bool) -> (f32, f32) {
        let cfg = DualQuatSe3Config {
            gravity_comp_norm: 0.4,
            screw_coupling,
            ..Default::default()
        };
        let mut ctrl = DualQuatSe3Controller::new(cfg);

        // 目标位姿：三维平移 [4, -3, -5] m + 复合大姿态（+90° 垂直俯仰后接 180° 滚转倒置！）
        let q_pitch90: Quat<BodyFrd, WorldNed> =
            Quat::from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2);
        let q_roll180: Quat<BodyFrd, BodyFrd> = Quat::from_axis_angle([1.0, 0.0, 0.0], PI);
        let target_rot = Quat::compose(q_pitch90, q_roll180);
        let target_pos: Vec3<WorldNed, Meters> = Vec3::new(4.0, -3.0, -5.0);
        let sp = Pose6DSetpoint {
            pose_b2n: DualQuat::from_rotation_translation(target_rot, target_pos),
            ..Default::default()
        };

        // 简化 6-DOF 全驱动刚体模型（质量 2 kg，满推力 49.03 N -> 0.4 恰好抵消重力）
        let mass = 2.0f32;
        let g = 9.80665f32;
        let max_force = mass * g / 0.4; // 49.03325 N
        let inertia = [0.04f32, 0.04, 0.06];
        let max_torque = [3.0f32, 3.0, 2.5];
        let dt = 0.002f32;

        let mut state = VehicleState {
            att_b2n: Quat::identity(),
            pos_ned: Vec3::zero(),
            vel_ned: Vec3::zero(),
            gyro_body: Vec3::zero(),
            attitude_healthy: true,
            position_healthy: true,
            ..Default::default()
        };

        for _ in 0..4000 {
            let imu = ImuFiltered {
                gyro: state.gyro_body,
                accel: Vec3::<BodyFrd, Mps2>::zero(),
                healthy: true,
                ..Default::default()
            };
            let wrench = ctrl.update(dt, &sp, &state, &imu, AllocationStatus::default());
            assert!(wrench.force_body.iter().all(|v| v.is_finite()));
            assert!(wrench.torque_body.iter().all(|v| v.is_finite()));

            // ControlWrench ([+前, +右, +上]) -> FRD 推力 ([+前, +右, +下])
            let f_frd: Vec3<BodyFrd, Dimensionless> = Vec3::new(
                wrench.force_body[0] * max_force,
                wrench.force_body[1] * max_force,
                -wrench.force_body[2] * max_force,
            );
            let f_ned = state.att_b2n.transform(f_frd);
            let acc_ned = [
                f_ned.x() / mass - 0.15 * state.vel_ned.x(),
                f_ned.y() / mass - 0.15 * state.vel_ned.y(),
                f_ned.z() / mass + g - 0.15 * state.vel_ned.z(),
            ];
            state.vel_ned = Vec3::new(
                state.vel_ned.x() + acc_ned[0] * dt,
                state.vel_ned.y() + acc_ned[1] * dt,
                state.vel_ned.z() + acc_ned[2] * dt,
            );
            state.pos_ned = Vec3::new(
                state.pos_ned.x() + state.vel_ned.x() * dt,
                state.pos_ned.y() + state.vel_ned.y() * dt,
                state.pos_ned.z() + state.vel_ned.z() * dt,
            );

            let mut w_next = state.gyro_body.raw;
            for i in 0..3 {
                let alpha = (wrench.torque_body[i] * max_torque[i] - 0.08 * w_next[i]) / inertia[i];
                w_next[i] += alpha * dt;
            }
            state.gyro_body = Vec3::new(w_next[0], w_next[1], w_next[2]);
            state.att_b2n = state.att_b2n.integrate_body_rate(state.gyro_body, dt);
        }

        let pos_err = (state.pos_ned - target_pos).norm();
        let att_err = state.att_b2n.angle_to(target_rot);
        (pos_err, att_err)
    }

    #[test]
    fn dual_quat_se3_controller_converges_through_90deg_pitch_and_180deg_inversion() {
        let (pos_err_direct, att_err_direct) = run_6dof_closed_loop(false);
        assert!(
            pos_err_direct < 0.05 && att_err_direct < 0.02,
            "direct SE(3) error too large: pos={pos_err_direct} m, att={att_err_direct} rad"
        );

        let (pos_err_screw, att_err_screw) = run_6dof_closed_loop(true);
        assert!(
            pos_err_screw < 0.08 && att_err_screw < 0.02,
            "screw-coupled SE(3) error too large: pos={pos_err_screw} m, att={att_err_screw} rad"
        );
    }
}
