//! 单一职责：倾转旋翼 VTOL 控制分配。

use core::f32::consts::FRAC_PI_2;
use rp_math::clamp_f32;

use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

/// 倾转旋翼 VTOL 分配器（前双倾转电机 + 后升力电机 + 气动舵面 + 连续倾转角 `wrench.aux[0]`）
///
/// 通道布局：
/// - `Ch0`: 前左倾转电机（单极性 `[0..1]`）
/// - `Ch1`: 前右倾转电机（单极性 `[0..1]`）
/// - `Ch2`: 后部升力电机（单极性 `[0..1]`，随倾转角增大自动减载关闭）
/// - `Ch3`: 左倾转舵机（双极性 `[-1..1]`，悬停态叠加差动倾转偏航）
/// - `Ch4`: 右倾转舵机（双极性 `[-1..1]`，悬停态叠加差动倾转偏航）
/// - `Ch5`: 副翼（双极性 `[-1..1]`）
/// - `Ch6`: 升降舵（双极性 `[-1..1]`）
/// - `Ch7`: 方向舵（双极性 `[-1..1]`）
#[derive(Copy, Clone, Debug)]
pub struct VtolTiltrotorAllocator {
    pub max_tilt_rad: f32,
    pub hover_tilt_yaw_gain: f32,
    pub fw_diff_yaw_gain: f32,
}

impl Default for VtolTiltrotorAllocator {
    fn default() -> Self {
        Self {
            max_tilt_rad: FRAC_PI_2,
            hover_tilt_yaw_gain: 0.35,
            fw_diff_yaw_gain: 0.25,
        }
    }
}

impl ControlAllocator for VtolTiltrotorAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        _feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        let max_tilt = self.max_tilt_rad.max(0.1);
        let tilt_rad = clamp_f32(wrench.aux[0], 0.0, max_tilt);
        let blend = clamp_f32(tilt_rad / max_tilt, 0.0, 1.0);
        let (sin_t, cos_t) = libm::sincosf(tilt_rad);

        let thrust_v = clamp_f32(wrench.force_body[2], 0.0, 1.0);
        let thrust_f = clamp_f32(wrench.force_body[0], 0.0, 1.0);
        let r = clamp_f32(wrench.torque_body[0], -1.0, 1.0);
        let p = clamp_f32(wrench.torque_body[1], -1.0, 1.0);
        let y = clamp_f32(wrench.torque_body[2], -1.0, 1.0);

        const SIN60: f32 = 0.866_025_4;
        let m_fl_hover = thrust_v + SIN60 * r + 0.5 * p;
        let m_fr_hover = thrust_v - SIN60 * r + 0.5 * p;
        let m_rear_hover = thrust_v - p;

        let m_fl_raw = cos_t * m_fl_hover + sin_t * (thrust_f + self.fw_diff_yaw_gain * y);
        let m_fr_raw = cos_t * m_fr_hover + sin_t * (thrust_f - self.fw_diff_yaw_gain * y);
        let m_rear_raw = cos_t * m_rear_hover;

        // 倾转角 [0..max_tilt] -> 舵机 [-1..+1]，悬停时通过左右差动倾转提供偏航力矩
        let base_servo = 2.0 * blend - 1.0;
        let diff_tilt = cos_t * self.hover_tilt_yaw_gain * y;
        let tilt_l_raw = base_servo + diff_tilt;
        let tilt_r_raw = base_servo - diff_tilt;

        let mut status = AllocationStatus::default();
        if m_fl_raw > 1.0 || m_fr_raw > 1.0 || m_rear_raw > 1.0 {
            status.thrust_saturated = true;
        }
        if !(-1.0..=1.0).contains(&tilt_l_raw) || !(-1.0..=1.0).contains(&tilt_r_raw) {
            status.yaw_saturated = true;
        }

        out_actuators[0] = clamp_f32(m_fl_raw, 0.0, 1.0);
        out_actuators[1] = clamp_f32(m_fr_raw, 0.0, 1.0);
        out_actuators[2] = clamp_f32(m_rear_raw, 0.0, 1.0);
        out_actuators[3] = clamp_f32(tilt_l_raw, -1.0, 1.0);
        out_actuators[4] = clamp_f32(tilt_r_raw, -1.0, 1.0);
        out_actuators[5] = clamp_f32(r * blend, -1.0, 1.0);
        out_actuators[6] = clamp_f32(p * blend, -1.0, 1.0);
        out_actuators[7] = clamp_f32(y * blend, -1.0, 1.0);
        status
    }
}
