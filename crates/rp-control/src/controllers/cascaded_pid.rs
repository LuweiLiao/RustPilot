//! 单一职责：级联姿态-角速率 PID 控制器（角速率环、D 项低通、抗积分饱和、地面怠速保护）。

use rp_bus::{ImuFiltered, VehicleState};
use rp_math::clamp_f32;
use rp_params::CoreParams;

use super::so3_geometric::so3_target_rates;
use crate::{
    AllocationStatus, AttitudeControlMode, AttitudeRateSetpoint, ControlWrench, InnerLoopController,
};

/// 默认 4 kHz 内环 D 项低通滤波截止频率（对应 ArduPilot `ATC_RAT_RLL_FLTD = 20 Hz`）
pub const DEFAULT_PID_D_LPF_HZ: f32 = 20.0;

/// 级联姿态-角速率 PID 控制器（抗积分饱和 + 4 kHz 专用 D 项一阶低通滤波 + 地面怠速防倾覆，零堆分配）
#[derive(Clone, Debug)]
pub struct CascadedPidController {
    rate_integrator: [f32; 3],
    prev_gyro: [f32; 3],
    filtered_d: [f32; 3],
    d_lpf_hz: f32,
    d_lpf_hz_axes: [f32; 3],
    rate_imax: [f32; 3],
    on_ground: bool,
    initialized: bool,
}

impl Default for CascadedPidController {
    fn default() -> Self {
        Self::new()
    }
}

impl CascadedPidController {
    pub const fn new() -> Self {
        Self {
            rate_integrator: [0.0; 3],
            prev_gyro: [0.0; 3],
            filtered_d: [0.0; 3],
            d_lpf_hz: DEFAULT_PID_D_LPF_HZ,
            d_lpf_hz_axes: [DEFAULT_PID_D_LPF_HZ; 3],
            rate_imax: [0.35; 3],
            on_ground: true,
            initialized: false,
        }
    }

    /// 配置 D 项一阶低通滤波器截止频率（Hz，默认 20 Hz；4 kHz 内环必备以抑制高频微分噪声）
    pub fn with_d_lpf_hz(mut self, hz: f32) -> Self {
        self.d_lpf_hz = clamp_f32(hz, 5.0, 200.0);
        self
    }

    /// 运行期在线热更新 D 项一阶低通截止频率（不复位积分器状态）
    pub fn set_d_lpf_hz(&mut self, hz: f32) {
        self.d_lpf_hz = clamp_f32(hz, 5.0, 200.0);
        self.d_lpf_hz_axes = [self.d_lpf_hz; 3];
    }

    pub fn set_on_ground(&mut self, on_ground: bool) {
        self.on_ground = on_ground;
    }
    pub const fn on_ground(&self) -> bool {
        self.on_ground
    }
    pub fn set_d_lpf_hz_axes(&mut self, hz: [f32; 3]) {
        self.d_lpf_hz_axes = [
            clamp_f32(hz[0], 5.0, 200.0),
            clamp_f32(hz[1], 5.0, 200.0),
            clamp_f32(hz[2], 5.0, 200.0),
        ];
    }
    pub fn set_rate_imax(&mut self, imax: [f32; 3]) {
        self.rate_imax = imax.map(|v| clamp_f32(v.abs(), 0.01, 2.0));
    }

    pub const fn d_lpf_hz(&self) -> f32 {
        self.d_lpf_hz
    }

    pub const fn rate_integrator(&self) -> [f32; 3] {
        self.rate_integrator
    }

    /// Update with an explicit ground/air state. The regular trait method keeps
    /// the last state for backwards compatibility with existing callers.
    #[allow(clippy::too_many_arguments)]
    pub fn update_with_ground_state(
        &mut self,
        dt_s: f32,
        target: &AttitudeRateSetpoint,
        state: &VehicleState,
        imu: &ImuFiltered,
        params: &CoreParams,
        prev_sat: AllocationStatus,
        on_ground: bool,
    ) -> ControlWrench {
        self.on_ground = on_ground;
        <Self as InnerLoopController>::update(self, dt_s, target, state, imu, params, prev_sat)
    }
}

impl InnerLoopController for CascadedPidController {
    fn reset(&mut self) {
        self.rate_integrator = [0.0; 3];
        self.prev_gyro = [0.0; 3];
        self.filtered_d = [0.0; 3];
        self.initialized = false;
    }

    fn update(
        &mut self,
        dt_s: f32,
        target: &AttitudeRateSetpoint,
        state: &VehicleState,
        imu: &ImuFiltered,
        params: &CoreParams,
        prev_sat: AllocationStatus,
    ) -> ControlWrench {
        let dt = clamp_f32(dt_s, 1e-4, 0.05);
        let gyro = imu.gyro.raw;
        self.rate_imax = [
            clamp_f32(params.atc_rat_rll_imax.abs(), 0.01, 2.0),
            clamp_f32(params.atc_rat_pit_imax.abs(), 0.01, 2.0),
            clamp_f32(params.atc_rat_yaw_imax.abs(), 0.01, 2.0),
        ];
        self.d_lpf_hz_axes = [
            clamp_f32(params.atc_rat_rll_fltd, 5.0, 200.0),
            clamp_f32(params.atc_rat_pit_fltd, 5.0, 200.0),
            clamp_f32(params.atc_rat_yaw_flte, 5.0, 200.0),
        ];

        // 4 kHz 专用 D 项一阶低通系数 alpha = dt / (RC + dt)
        for (i, &g) in gyro.iter().enumerate() {
            let rc = 1.0 / (2.0 * core::f32::consts::PI * self.d_lpf_hz_axes[i].max(5.0));
            let d_alpha = clamp_f32(dt / (rc + dt), 0.001, 1.0);
            let raw_d = if self.initialized {
                (g - self.prev_gyro[i]) / dt
            } else {
                0.0
            };
            self.filtered_d[i] += d_alpha * (raw_d - self.filtered_d[i]);
        }
        self.prev_gyro = gyro;
        self.initialized = true;

        // 地面怠速抗积分饱和与防打翻保护：当总推力、前飞推力与 6-DOF 力前馈均低于起飞阈值
        // 且不处于全姿态几何模式时，清零角速率积分并抑制姿态力矩输出，避免机身在斜坡地面打翻。
        let has_force_ff = libm::fabsf(target.force_body_ff[0]) > 0.02
            || libm::fabsf(target.force_body_ff[1]) > 0.02
            || libm::fabsf(target.force_body_ff[2]) > 0.02;
        let grounded_idle = self.on_ground
            && target.collective_thrust < 0.05
            && target.forward_thrust < 0.05
            && !has_force_ff
            && !matches!(target.attitude_mode, AttitudeControlMode::GeometricSo3);

        let fx = if target.force_body_ff[0] == 0.0 {
            clamp_f32(target.forward_thrust, 0.0, 1.0)
        } else {
            clamp_f32(target.forward_thrust + target.force_body_ff[0], -1.0, 1.0)
        };
        let fy = clamp_f32(target.force_body_ff[1], -1.0, 1.0);
        let fz = if target.force_body_ff[2] == 0.0 {
            clamp_f32(target.collective_thrust, 0.0, 1.0)
        } else {
            clamp_f32(
                target.collective_thrust + target.force_body_ff[2],
                -1.0,
                1.0,
            )
        };

        if grounded_idle {
            self.rate_integrator = [0.0; 3];
            return ControlWrench {
                force_body: [fx, fy, fz],
                torque_body: [0.0; 3],
                aux: [target.tilt_angle_rad, 0.0, 0.0, 0.0],
            };
        }

        let target_rates = so3_target_rates(target, state, params);

        let kp = [
            params.roll_rate_kp,
            params.pitch_rate_kp,
            params.yaw_rate_kp,
        ];
        let ki = [
            params.roll_rate_ki,
            params.pitch_rate_ki,
            params.yaw_rate_ki,
        ];
        let kd = [
            params.roll_rate_kd,
            params.pitch_rate_kd,
            params.yaw_rate_kd,
        ];
        let sat = [
            prev_sat.roll_saturated,
            prev_sat.pitch_saturated,
            prev_sat.yaw_saturated,
        ];

        let mut torque = [0.0f32; 3];
        for i in 0..3 {
            let err = target_rates[i] - gyro[i];
            if !sat[i] {
                self.rate_integrator[i] = clamp_f32(
                    self.rate_integrator[i] + err * ki[i] * dt,
                    -self.rate_imax[i],
                    self.rate_imax[i],
                );
            }
            torque[i] = clamp_f32(
                kp[i] * err + self.rate_integrator[i] - kd[i] * self.filtered_d[i],
                -1.0,
                1.0,
            );
        }

        ControlWrench {
            force_body: [fx, fy, fz],
            torque_body: torque,
            aux: [target.tilt_angle_rad, 0.0, 0.0, 0.0],
        }
    }
}
