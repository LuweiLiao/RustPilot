//! 单一职责：常规固定翼舵面与油门分配。

use rp_math::clamp_f32;

use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

/// 常规固定翼控制分配器
///
/// 通道布局：
/// - `Ch0`: 左副翼（Aileron L，双极性 `[-1..1]`）
/// - `Ch1`: 升降舵（Elevator，双极性 `[-1..1]`）
/// - `Ch2`: 前飞油门（Throttle，单极性 `[0..1]`）
/// - `Ch3`: 方向舵（Rudder，双极性 `[-1..1]`）
/// - `Ch4`: 右副翼 / 襟副翼（Aileron R / Flaperon，双极性 `[-1..1]`，支持 `wrench.aux[1]` 襟翼混控）
#[derive(Copy, Clone, Debug)]
pub struct FixedWingAllocator {
    pub flaperon_gain: f32,
}

impl Default for FixedWingAllocator {
    fn default() -> Self {
        Self { flaperon_gain: 0.5 }
    }
}

impl ControlAllocator for FixedWingAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        _feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        let raw_r = wrench.torque_body[0];
        let raw_p = wrench.torque_body[1];
        let raw_y = wrench.torque_body[2];
        let raw_t = wrench.force_body[0];
        let flap = clamp_f32(wrench.aux[1], -1.0, 1.0) * clamp_f32(self.flaperon_gain, 0.0, 1.0);

        let ail_l_raw = raw_r + flap;
        let ail_r_raw = -raw_r + flap;

        let mut status = AllocationStatus::default();
        if !(-1.0..=1.0).contains(&ail_l_raw) || !(-1.0..=1.0).contains(&ail_r_raw) {
            status.roll_saturated = true;
        }
        if !(-1.0..=1.0).contains(&raw_p) {
            status.pitch_saturated = true;
        }
        if !(-1.0..=1.0).contains(&raw_y) {
            status.yaw_saturated = true;
        }
        if !(0.0..=1.0).contains(&raw_t) {
            status.thrust_saturated = true;
        }

        out_actuators[0] = clamp_f32(ail_l_raw, -1.0, 1.0);
        out_actuators[1] = clamp_f32(raw_p, -1.0, 1.0);
        out_actuators[2] = clamp_f32(raw_t, 0.0, 1.0);
        out_actuators[3] = clamp_f32(raw_y, -1.0, 1.0);
        out_actuators[4] = clamp_f32(ail_r_raw, -1.0, 1.0);
        status
    }
}
