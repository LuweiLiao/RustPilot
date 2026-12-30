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

/// 默认 ArduPilot 兼容电调解锁怠速（`MOT_SPIN_ARM` = 8%，对应 PWM ~1080 μs / DShot ~208）
pub const DEFAULT_MOT_SPIN_ARM: f32 = 0.08;

/// 默认 ArduPilot 兼容空中最小转速（`MOT_SPIN_MIN` = 12%，防止高机动时电机空中停转失步）
pub const DEFAULT_MOT_SPIN_MIN: f32 = 0.12;

/// 默认 4 kHz 内环 D 项低通滤波截止频率（对应 ArduPilot `ATC_RAT_RLL_FLTD = 20 Hz`）
pub const DEFAULT_PID_D_LPF_HZ: f32 = 20.0;

/// 对多旋翼已解锁电机输出施加 ArduPilot 风格的地面怠速与空中最小推力缩放：
/// - 地面怠速（`collective_thrust < 0.05`）：所有电机平滑维持 `spin_arm` 怠速，避免机身在地面因倾斜打翻；
/// - 空中飞行（`collective_thrust >= 0.05`）：将 `[0.0..=1.0]` 线性映射至 `[spin_min..=1.0]`，防止空中停桨失步。
pub fn apply_multicopter_idle_scaling(
    motor_count: usize,
    collective_thrust: f32,
    out_actuators: &mut [f32; 16],
    spin_arm: f32,
    spin_min: f32,
) {
    let n = motor_count.min(16);
    let arm_idle = clamp_f32(spin_arm, 0.0, 0.30);
    let min_fly = clamp_f32(spin_min.max(arm_idle), 0.0, 0.35);
    if collective_thrust < 0.05 {
        for slot in out_actuators.iter_mut().take(n) {
            *slot = arm_idle;
        }
    } else {
        let span = 1.0 - min_fly;
        for slot in out_actuators.iter_mut().take(n) {
            let v = clamp_f32(*slot, 0.0, 1.0);
            *slot = min_fly + v * span;
        }
    }
}

/// 级联姿态-角速率 PID 控制器（抗积分饱和 + 4 kHz 专用 D 项一阶低通滤波 + 地面怠速防倾覆，零堆分配）
#[derive(Clone, Debug)]
pub struct CascadedPidController {
    rate_integrator: [f32; 3],
    prev_gyro: [f32; 3],
    filtered_d: [f32; 3],
    d_lpf_hz: f32,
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
    }

    pub const fn d_lpf_hz(&self) -> f32 {
        self.d_lpf_hz
    }

    pub const fn rate_integrator(&self) -> [f32; 3] {
        self.rate_integrator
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

        // 4 kHz 专用 D 项一阶低通系数 alpha = dt / (RC + dt)
        let rc = 1.0 / (2.0 * core::f32::consts::PI * self.d_lpf_hz.max(5.0));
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

        // 地面怠速抗积分饱和与防打翻保护：当总推力与前飞推力均低于起飞阈值时，
        // 清零角速率积分并抑制姿态力矩输出，避免机身在斜坡地面解锁后剧烈倾覆。
        let grounded_idle = target.collective_thrust < 0.05 && target.forward_thrust < 0.05;
        if grounded_idle {
            self.rate_integrator = [0.0; 3];
            return ControlWrench {
                force_body: [
                    clamp_f32(target.forward_thrust, 0.0, 1.0),
                    0.0,
                    clamp_f32(target.collective_thrust, 0.0, 1.0),
                ],
                torque_body: [0.0; 3],
                aux: [target.tilt_angle_rad, 0.0, 0.0, 0.0],
            };
        }

        let cur = state.att_b2n.to_euler();

        // 外环角度 P -> 目标角速率
        let roll_err = wrap_pi(target.target_euler.roll - cur.roll);
        let pitch_err = wrap_pi(target.target_euler.pitch - cur.pitch);
        let yaw_err = wrap_pi(target.target_euler.yaw - cur.yaw);

        let target_rates = [
            clamp_f32(roll_err * params.roll_angle_kp + target.target_rate_ff[0], -6.0, 6.0),
            clamp_f32(pitch_err * params.pitch_angle_kp + target.target_rate_ff[1], -6.0, 6.0),
            clamp_f32(yaw_err * params.yaw_angle_kp + target.target_rate_ff[2], -4.0, 4.0),
        ];

        let kp = [params.roll_rate_kp, params.pitch_rate_kp, params.yaw_rate_kp];
        let ki = [params.roll_rate_ki, params.pitch_rate_ki, params.yaw_rate_ki];
        let kd = [params.roll_rate_kd, params.pitch_rate_kd, params.yaw_rate_kd];
        let sat = [prev_sat.roll_saturated, prev_sat.pitch_saturated, prev_sat.yaw_saturated];

        let mut torque = [0.0f32; 3];
        for i in 0..3 {
            let err = target_rates[i] - gyro[i];
            if !sat[i] {
                self.rate_integrator[i] =
                    clamp_f32(self.rate_integrator[i] + err * ki[i] * dt, -0.35, 0.35);
            }
            torque[i] = clamp_f32(
                kp[i] * err + self.rate_integrator[i] - kd[i] * self.filtered_d[i],
                -1.0,
                1.0,
            );
        }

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

    #[test]
    fn cascaded_pid_4khz_d_lpf_attenuates_noise_and_guards_ground_idle() {
        use rp_bus::TimestampUs;
        use rp_math::{Quat, Vec3};

        let mut pid = CascadedPidController::new().with_d_lpf_hz(20.0);
        let params = CoreParams::default();
        let state = VehicleState {
            att_b2n: Quat::from_euler(EulerRpy {
                roll: 0.15,
                pitch: -0.1,
                yaw: 0.0,
            }),
            attitude_healthy: true,
            ..Default::default()
        };
        let mut imu = ImuFiltered {
            sample_time: TimestampUs(250),
            gyro: Vec3::zero(),
            accel: Vec3::new(0.0, 0.0, -9.80665),
            ..Default::default()
        };

        // 1. 地面怠速（油门 < 5%）：无论机身是否倾斜，均清零积分并输出零力矩防止地面打翻
        let idle_sp = AttitudeRateSetpoint {
            collective_thrust: 0.02,
            ..Default::default()
        };
        let w_idle = pid.update(
            0.000_25,
            &idle_sp,
            &state,
            &imu,
            &params,
            AllocationStatus::default(),
        );
        assert_eq!(w_idle.torque_body, [0.0; 3]);
        assert_eq!(pid.rate_integrator(), [0.0; 3]);

        // 2. 4 kHz 空中单拍 0.01 rad/s 陀螺毛刺：若无 D 滤波 raw_d = 40 rad/s^2 -> kd*40 = 0.144；
        //    经 20 Hz 一阶低通后首拍 D 项被衰减至 ~3%（< 0.005）
        let level_state = VehicleState {
            att_b2n: Quat::identity(),
            attitude_healthy: true,
            ..Default::default()
        };
        let fly_sp = AttitudeRateSetpoint {
            collective_thrust: 0.5,
            ..Default::default()
        };
        // 先在静止角速率上稳态一拍
        let _ = pid.update(
            0.000_25,
            &fly_sp,
            &level_state,
            &imu,
            &params,
            AllocationStatus::default(),
        );
        imu.gyro = Vec3::new(0.01, 0.0, 0.0);
        let w_spike = pid.update(
            0.000_25,
            &fly_sp,
            &level_state,
            &imu,
            &params,
            AllocationStatus::default(),
        );
        // 含 P(0.00135) + 衰减后的 D(< 0.005)，总力矩幅值远小于未滤波时的 0.145
        assert!(
            w_spike.torque_body[0].abs() < 0.01,
            "4kHz D-term LPF should strongly attenuate single-sample gyro spike, got {}",
            w_spike.torque_body[0]
        );
    }

    #[test]
    fn multicopter_idle_scaling_enforces_spin_arm_and_spin_min() {
        let mut out = [0.0f32; 16];
        out[0..4].copy_from_slice(&[0.0, 0.25, 0.5, 1.0]);

        // 地面怠速 -> 4 电机平齐维持 MOT_SPIN_ARM (0.08)
        let mut ground = out;
        apply_multicopter_idle_scaling(
            4,
            0.01,
            &mut ground,
            DEFAULT_MOT_SPIN_ARM,
            DEFAULT_MOT_SPIN_MIN,
        );
        for v in &ground[0..4] {
            assert!((*v - DEFAULT_MOT_SPIN_ARM).abs() < 1e-6);
        }

        // 空中 -> [0.0..=1.0] 线性映射至 [0.12..=1.0]
        let mut air = out;
        apply_multicopter_idle_scaling(
            4,
            0.40,
            &mut air,
            DEFAULT_MOT_SPIN_ARM,
            DEFAULT_MOT_SPIN_MIN,
        );
        assert!((air[0] - DEFAULT_MOT_SPIN_MIN).abs() < 1e-6);
        assert!((air[3] - 1.0).abs() < 1e-6);
        assert!(air[1] > air[0] && air[2] > air[1] && air[3] > air[2]);
    }
}
