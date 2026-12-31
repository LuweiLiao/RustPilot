//! 单一职责：复合翼 VTOL（4+1 QuadPlane）控制分配。

use rp_math::clamp_f32;

use super::QuadXAllocator;
use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

/// 复合翼 VTOL QuadPlane 分配器（4+1 构型，按 `wrench.aux[0]` 过渡权重 `[0.0=MC..1.0=FW]` 平滑混控）
///
/// 通道布局：
/// - `Ch0..Ch3`: 升力四旋翼电机（Quad-X，单极性 `[0..1]`）
/// - `Ch4`: 副翼（Aileron，双极性 `[-1..1]`）
/// - `Ch5`: 升降舵（Elevator，双极性 `[-1..1]`）
/// - `Ch6`: 前飞推力电机（Pusher Throttle，单极性 `[0..1]`）
/// - `Ch7`: 方向舵（Rudder，双极性 `[-1..1]`）
#[derive(Copy, Clone, Debug, Default)]
pub struct VtolQuadPlaneAllocator {
    quad: QuadXAllocator,
}

impl ControlAllocator for VtolQuadPlaneAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        let fw_blend = clamp_f32(wrench.aux[0], 0.0, 1.0);
        let mc_blend = 1.0 - fw_blend;

        let mut status = AllocationStatus::default();
        if mc_blend > 1e-4 {
            let mc_wrench = ControlWrench {
                force_body: [
                    0.0,
                    0.0,
                    clamp_f32(wrench.force_body[2], 0.0, 1.0) * mc_blend,
                ],
                torque_body: [
                    wrench.torque_body[0] * mc_blend,
                    wrench.torque_body[1] * mc_blend,
                    wrench.torque_body[2] * mc_blend,
                ],
                aux: [0.0; 4],
            };
            status = self.quad.allocate(&mc_wrench, feedback, out_actuators);
        }

        let ail = wrench.torque_body[0] * fw_blend;
        let ele = wrench.torque_body[1] * fw_blend;
        let rud = wrench.torque_body[2] * fw_blend;
        let pusher = wrench.force_body[0];

        if !(-1.0..=1.0).contains(&ail) {
            status.roll_saturated = true;
        }
        if !(-1.0..=1.0).contains(&ele) {
            status.pitch_saturated = true;
        }
        if !(-1.0..=1.0).contains(&rud) {
            status.yaw_saturated = true;
        }
        if !(0.0..=1.0).contains(&pusher) {
            status.thrust_saturated = true;
        }

        out_actuators[4] = clamp_f32(ail, -1.0, 1.0);
        out_actuators[5] = clamp_f32(ele, -1.0, 1.0);
        out_actuators[6] = clamp_f32(pusher, 0.0, 1.0);
        out_actuators[7] = clamp_f32(rud, -1.0, 1.0);
        status
    }
}
