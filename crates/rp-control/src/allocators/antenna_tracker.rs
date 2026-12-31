//! 单一职责：二轴天线跟踪器舵机分配。

use rp_math::clamp_f32;

use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

/// 二轴天线跟踪器分配器（Ch0 方位 Pan，Ch1 俯仰 Tilt，均为双极性舵机 `[-1..1]`）
#[derive(Copy, Clone, Debug, Default)]
pub struct AntennaTrackerAllocator;

impl ControlAllocator for AntennaTrackerAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        _feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        let raw_pan = wrench.torque_body[2];
        let raw_tilt = wrench.torque_body[1];

        let mut status = AllocationStatus::default();
        if !(-1.0..=1.0).contains(&raw_pan) {
            status.yaw_saturated = true;
        }
        if !(-1.0..=1.0).contains(&raw_tilt) {
            status.pitch_saturated = true;
        }

        out_actuators[0] = clamp_f32(raw_pan, -1.0, 1.0);
        out_actuators[1] = clamp_f32(raw_tilt, -1.0, 1.0);
        status
    }
}
