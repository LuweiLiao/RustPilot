//! 单一职责：倾转三旋翼控制分配。

use rp_math::clamp_f32;

use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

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
        let tilt_rad = clamp_f32(
            libm::atan2f(y, m_tail_vertical),
            -self.max_tilt_rad,
            self.max_tilt_rad,
        );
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
