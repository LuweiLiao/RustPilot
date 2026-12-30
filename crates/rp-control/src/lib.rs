#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 全机型统一控制管线：
//! `Guidance / Transition -> InnerLoopController -> ControlWrench -> ControlAllocator -> 16-ch Actuators`

pub mod allocators;
pub mod autotune;
pub mod filters;

pub use allocators::{
    AntennaTrackerAllocator, DriveMode, DynamicAllocator, FixedWingAllocator,
    HelicopterSwashplateAllocator, HexaXAllocator, OctoXAllocator, RoverBoatAllocator,
    Submarine6DofAllocator, VtolQuadPlaneAllocator, VtolTiltrotorAllocator,
};
pub use autotune::{
    AutoTuneConfig, AutoTuneController, AutoTuneGains, AutoTuneOutput, AutoTuneState,
    TunedAxisGains,
};
pub use filters::{BiquadNotch, FftPeakTracker, HarmonicNotchBank, FFT_SIZE};

use rp_bus::{ImuFiltered, VehicleState};
use rp_math::{clamp_f32, wrap_pi, EulerRpy};
use rp_params::CoreParams;

/// 统一姿态/角速率目标（制导层输出 -> 内环控制器输入）
#[derive(Copy, Clone, Debug, Default)]
pub struct AttitudeRateSetpoint {
    pub target_euler: EulerRpy,
    pub target_rate_ff: [f32; 3],
    pub collective_thrust: f32, // [0.0..=1.0]
    pub forward_thrust: f32,    // 固定翼/VTOL 前飞推力 [0.0..=1.0]
    pub tilt_angle_rad: f32,    // 倾转机构目标角度（弧度）
}

/// 机体坐标系广义力与力矩需求（内环控制器输出 -> 控制分配器输入）
#[derive(Copy, Clone, Debug, Default)]
pub struct ControlWrench {
    /// 机体三轴归一化期望力 `[Fx, Fy, Fz]`（常规旋翼主要使用 `Fz` 代表总推力）
    pub force_body: [f32; 3],
    /// 机体三轴归一化期望力矩 `[Roll, Pitch, Yaw]`，范围 `[-1.0..=1.0]`
    pub torque_body: [f32; 3],
    /// 附加自由度（如倾转角参考、襟翼、总距、起落架）
    pub aux: [f32; 4],
}

/// 执行器反馈与健康掩码（供动态效率矩阵 $B(\alpha)$ 与单发重构使用）
#[derive(Copy, Clone, Debug)]
pub struct ActuatorFeedback {
    pub tilt_angles_rad: [f32; 4],
    pub motor_rpm: [f32; 16],
    pub healthy_mask: u16,
}

impl Default for ActuatorFeedback {
    fn default() -> Self {
        Self {
            tilt_angles_rad: [0.0; 4],
            motor_rpm: [0.0; 16],
            healthy_mask: 0xFFFF,
        }
    }
}

/// 控制分配饱和状态标志（反馈给内环执行抗积分饱和 Anti-Windup）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct AllocationStatus {
    pub thrust_saturated: bool,
    pub roll_saturated: bool,
    pub pitch_saturated: bool,
    pub yaw_saturated: bool,
}

/// 内环动力学控制器插槽（支持级联 PID / INDI / ADRC-ESO / DOB 无缝插拔）
pub trait InnerLoopController {
    fn reset(&mut self);
    fn update(
        &mut self,
        dt_s: f32,
        target: &AttitudeRateSetpoint,
        state: &VehicleState,
        imu: &ImuFiltered,
        params: &CoreParams,
        prev_sat: AllocationStatus,
    ) -> ControlWrench;
}

/// 广义控制分配器插槽（支持多旋翼矩阵、动态倾转、气动舵面、斜盘、6-DOF 水下、实时 QP）
pub trait ControlAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus;
}

/// 级联姿态-角速率 PID 控制器（抗积分饱和 + D 项一阶滤波，零堆分配）
#[derive(Clone, Debug, Default)]
pub struct CascadedPidController {
    rate_integrator: [f32; 3],
    prev_gyro: [f32; 3],
    initialized: bool,
}

impl CascadedPidController {
    pub fn new() -> Self {
        Self::default()
    }
}

impl InnerLoopController for CascadedPidController {
    fn reset(&mut self) {
        self.rate_integrator = [0.0; 3];
        self.prev_gyro = [0.0; 3];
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
        let cur = state.att_b2n.to_euler();

        // 外环角度 P -> 目标角速率
        let roll_err = wrap_pi(target.target_euler.roll - cur.roll);
        let pitch_err = wrap_pi(target.target_euler.pitch - cur.pitch);
        let yaw_err = wrap_pi(target.target_euler.yaw - cur.yaw);

        let target_rates = [
            clamp_f32(roll_err * params.roll_angle_kp + target.target_rate_ff[0], -6.0, 6.0),
            clamp_f32(pitch_err * params.pitch_angle_kp + target.target_rate_ff[1], -6.0, 6.0),
            clamp_f32(yaw_err * 3.0 + target.target_rate_ff[2], -4.0, 4.0),
        ];

        let gyro = imu.gyro.raw;
        let kp = [params.roll_rate_kp, params.pitch_rate_kp, params.yaw_rate_kp];
        let ki = [params.roll_rate_ki, params.pitch_rate_ki, 0.02];
        let kd = [params.roll_rate_kd, params.pitch_rate_kd, 0.0];
        let sat = [prev_sat.roll_saturated, prev_sat.pitch_saturated, prev_sat.yaw_saturated];

        let mut torque = [0.0f32; 3];
        for i in 0..3 {
            let err = target_rates[i] - gyro[i];
            if !sat[i] && target.collective_thrust > 0.05 {
                self.rate_integrator[i] =
                    clamp_f32(self.rate_integrator[i] + err * ki[i] * dt, -0.35, 0.35);
            }
            let d_gyro = if self.initialized {
                (gyro[i] - self.prev_gyro[i]) / dt
            } else {
                0.0
            };
            torque[i] = clamp_f32(
                kp[i] * err + self.rate_integrator[i] - kd[i] * d_gyro,
                -1.0,
                1.0,
            );
        }
        self.prev_gyro = gyro;
        self.initialized = true;

        ControlWrench {
            force_body: [
                clamp_f32(target.forward_thrust, 0.0, 1.0),
                0.0,
                clamp_f32(target.collective_thrust, 0.0, 1.0),
            ],
            torque_body: torque,
            aux: [target.tilt_angle_rad, 0.0, 0.0, 0.0],
        }
    }
}

/// 标准四旋翼 X 型分配器（带“保滚转/俯仰优先”的饱和重分配）
#[derive(Copy, Clone, Debug, Default)]
pub struct QuadXAllocator;

impl ControlAllocator for QuadXAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        _feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        let thrust = clamp_f32(wrench.force_body[2], 0.0, 1.0);
        let r = clamp_f32(wrench.torque_body[0], -1.0, 1.0);
        let p = clamp_f32(wrench.torque_body[1], -1.0, 1.0);
        let y = clamp_f32(wrench.torque_body[2], -1.0, 1.0);

        // ArduPilot Quad-X 电机序：M1=FR(CCW), M2=RL(CCW), M3=FL(CW), M4=RR(CW)
        let mix_rp = [
            -r + p, // M1: Front-Right
            r - p,  // M2: Rear-Left
            r + p,  // M3: Front-Left
            -r - p, // M4: Rear-Right
        ];
        let mix_y = [y, y, -y, -y];

        let mut raw = [0.0f32; 4];
        let mut max_v = f32::NEG_INFINITY;
        let mut min_v = f32::INFINITY;
        for i in 0..4 {
            raw[i] = thrust + mix_rp[i] + mix_y[i];
            if raw[i] > max_v {
                max_v = raw[i];
            }
            if raw[i] < min_v {
                min_v = raw[i];
            }
        }

        let mut status = AllocationStatus::default();
        // 饱和去饱和偏移（优先保姿态力矩不畸变）
        let mut shift = 0.0f32;
        if max_v > 1.0 {
            shift = 1.0 - max_v;
            status.thrust_saturated = true;
        } else if min_v < 0.0 {
            shift = -min_v;
            status.thrust_saturated = true;
        }

        for i in 0..4 {
            let shifted = raw[i] + shift;
            if !(0.0..=1.0).contains(&shifted) {
                status.roll_saturated = true;
                status.pitch_saturated = true;
                status.yaw_saturated = true;
            }
            out_actuators[i] = clamp_f32(shifted, 0.0, 1.0);
        }

        status
    }
}

/// 倾转三旋翼基础分配器示例（展示非常规构型如何直接挂载到统一 `ControlAllocator`）
/// M1=前左, M2=前右, M3=尾桨推力, Ch4=尾桨倾转舵角（归一化 [-1..1]）
#[derive(Copy, Clone, Debug)]
pub struct TiltTricopterAllocator {
    pub max_tilt_rad: f32,
}

impl Default for TiltTricopterAllocator {
    fn default() -> Self {
        Self { max_tilt_rad: 0.6 }
    }
}

impl ControlAllocator for TiltTricopterAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        _feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        let t = clamp_f32(wrench.force_body[2], 0.0, 1.0);
        let r = clamp_f32(wrench.torque_body[0], -1.0, 1.0);
        let p = clamp_f32(wrench.torque_body[1], -1.0, 1.0);
        let y = clamp_f32(wrench.torque_body[2], -1.0, 1.0);

        let m_fl = t + 0.866 * r + 0.5 * p;
        let m_fr = t - 0.866 * r + 0.5 * p;
        let m_tail_vertical = clamp_f32(t - p, 0.05, 1.0);
        let tilt_rad = clamp_f32(libm::atan2f(y, m_tail_vertical), -self.max_tilt_rad, self.max_tilt_rad);
        let cos_t = libm::cosf(tilt_rad).max(0.5);
        let m_tail = m_tail_vertical / cos_t;

        let mut status = AllocationStatus::default();
        if m_fl > 1.0 || m_fr > 1.0 || m_tail > 1.0 {
            status.thrust_saturated = true;
        }
        if libm::fabsf(tilt_rad) >= self.max_tilt_rad - 1e-4 {
            status.yaw_saturated = true;
        }

        out_actuators[0] = clamp_f32(m_fl, 0.0, 1.0);
        out_actuators[1] = clamp_f32(m_fr, 0.0, 1.0);
        out_actuators[2] = clamp_f32(m_tail, 0.0, 1.0);
        out_actuators[3] = clamp_f32(tilt_rad / self.max_tilt_rad, -1.0, 1.0);
        status
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quad_x_allocator_preserves_differential_torque_under_ceiling_saturation() {
        let mut alloc = QuadXAllocator;
        let wrench = ControlWrench {
            force_body: [0.0, 0.0, 0.95],
            torque_body: [0.2, 0.0, 0.0],
            aux: [0.0; 4],
        };
        let mut out = [0.0; 16];
        let st = alloc.allocate(&wrench, &ActuatorFeedback::default(), &mut out);
        assert!(st.thrust_saturated);
        // 饱和平移后，左电机 (M2,M3) 与右电机 (M1,M4) 仍保持完整 0.4 滚转差动力矩
        assert!((out[2] - out[0] - 0.4).abs() < 1e-5);
        assert!((out[1] - out[3] - 0.4).abs() < 1e-5);
    }

    #[test]
    fn tilt_tricopter_allocator_generates_tail_servo_tilt_for_yaw() {
        let mut alloc = TiltTricopterAllocator::default();
        let wrench = ControlWrench {
            force_body: [0.0, 0.0, 0.5],
            torque_body: [0.0, 0.0, 0.2],
            aux: [0.0; 4],
        };
        let mut out = [0.0; 16];
        let st = alloc.allocate(&wrench, &ActuatorFeedback::default(), &mut out);
        assert!(!st.yaw_saturated);
        assert!(out[3] > 0.1, "expected positive tail tilt servo deflection");
        assert!(out[2] > 0.5, "expected tail thrust cos(tilt) compensation");
    }
}
