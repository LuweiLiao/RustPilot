//! 单一职责：水下机器人 8 推进器 6-DOF 矢量分配。

use rp_math::clamp_f32;

use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

/// 水下机器人 BlueROV2 Heavy 8 推进器 6-DOF 矢量控制分配器
///
/// 全部 8 路为双向电调（双极性 `[-1..1]`，1500 us 中立）：
/// - `Ch0..Ch3`: 水平 45° 矢量推进器（T1 FR, T2 FL, T3 RR, T4 RL），正交解耦纵荡 `Fx` / 横荡 `Fy` / 偏航 `Tz`
/// - `Ch4..Ch7`: 垂直 4 推进器（T5 FR, T6 FL, T7 RR, T8 RL），正交解耦垂荡 `Fz` / 横滚 `Tx` / 俯仰 `Ty`
#[derive(Copy, Clone, Debug, Default)]
pub struct Submarine6DofAllocator;

impl ControlAllocator for Submarine6DofAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        _feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        let fx = clamp_f32(wrench.force_body[0], -1.0, 1.0); // Surge (+Forward)
        let fy = clamp_f32(wrench.force_body[1], -1.0, 1.0); // Sway (+Right)
        let fz = clamp_f32(wrench.force_body[2], -1.0, 1.0); // Heave (+Up)
        let tx = clamp_f32(wrench.torque_body[0], -1.0, 1.0); // Roll (+Right wing down)
        let ty = clamp_f32(wrench.torque_body[1], -1.0, 1.0); // Pitch (+Nose up)
        let tz = clamp_f32(wrench.torque_body[2], -1.0, 1.0); // Yaw (+Turn right CW)

        let mut horiz = [
            fx - fy - tz, // T1: Front-Right
            fx + fy + tz, // T2: Front-Left
            fx + fy - tz, // T3: Rear-Right
            fx - fy + tz, // T4: Rear-Left
        ];
        let mut vert = [
            fz - tx + ty, // T5: Vertical Front-Right
            fz + tx + ty, // T6: Vertical Front-Left
            fz - tx - ty, // T7: Vertical Rear-Right
            fz + tx - ty, // T8: Vertical Rear-Left
        ];

        let mut status = AllocationStatus::default();
        let h_peak = horiz.iter().fold(0.0f32, |acc, &v| acc.max(libm::fabsf(v)));
        if h_peak > 1.0 {
            for v in &mut horiz {
                *v /= h_peak;
            }
            status.thrust_saturated = true;
            status.yaw_saturated = true;
        }

        let v_peak = vert.iter().fold(0.0f32, |acc, &v| acc.max(libm::fabsf(v)));
        if v_peak > 1.0 {
            for v in &mut vert {
                *v /= v_peak;
            }
            status.thrust_saturated = true;
            status.roll_saturated = true;
            status.pitch_saturated = true;
        }

        for i in 0..4 {
            out_actuators[i] = clamp_f32(horiz[i], -1.0, 1.0);
            out_actuators[4 + i] = clamp_f32(vert[i], -1.0, 1.0);
        }
        status
    }
}
