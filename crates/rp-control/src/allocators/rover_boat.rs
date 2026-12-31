//! 单一职责：无人车 / 无人船驱动分配。

use rp_math::clamp_f32;

use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

/// 无人车/无人船驱动构型
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DriveMode {
    /// 差速履带/双推（Ch0 左推力，Ch1 右推力，双极性 `[-1..1]`）
    SkidSteer,
    /// 阿克曼前轮转向（Ch0 转向舵机，Ch1 驱动油门，双极性 `[-1..1]`）
    Ackermann,
}

/// 无人车 / 无人船控制分配器（同时支持 SkidSteer 差速与 Ackermann 转向）
#[derive(Copy, Clone, Debug)]
pub struct RoverBoatAllocator {
    pub mode: DriveMode,
}

impl Default for RoverBoatAllocator {
    fn default() -> Self {
        Self {
            mode: DriveMode::SkidSteer,
        }
    }
}

impl RoverBoatAllocator {
    pub const fn new(mode: DriveMode) -> Self {
        Self { mode }
    }
}

impl ControlAllocator for RoverBoatAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        _feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        let raw_throttle = wrench.force_body[0];
        let raw_steer = wrench.torque_body[2];
        let throttle = clamp_f32(raw_throttle, -1.0, 1.0);
        let steer = clamp_f32(raw_steer, -1.0, 1.0);

        let mut status = AllocationStatus::default();
        if !(-1.0..=1.0).contains(&raw_throttle) {
            status.thrust_saturated = true;
        }
        if !(-1.0..=1.0).contains(&raw_steer) {
            status.yaw_saturated = true;
        }

        match self.mode {
            DriveMode::SkidSteer => {
                let mut left = throttle + steer;
                let mut right = throttle - steer;
                let peak = libm::fabsf(left).max(libm::fabsf(right));
                if peak > 1.0 {
                    left /= peak;
                    right /= peak;
                    status.thrust_saturated = true;
                }
                out_actuators[0] = clamp_f32(left, -1.0, 1.0);
                out_actuators[1] = clamp_f32(right, -1.0, 1.0);
            }
            DriveMode::Ackermann => {
                out_actuators[0] = steer;
                out_actuators[1] = throttle;
            }
        }
        status
    }
}
