//! 单一职责：四旋翼 X 型控制分配。

use rp_math::clamp_f32;

use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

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
