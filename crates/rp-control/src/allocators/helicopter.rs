//! 单一职责：单旋翼直升机 120° CCPM 斜盘分配。

use rp_math::clamp_f32;

use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

/// 传统单旋翼直升机 120° CCPM 斜盘控制分配器
///
/// 通道布局：
/// - `Ch0`: 斜盘舵机 1（-60° 前左，双极性 `[-1..1]`）
/// - `Ch1`: 斜盘舵机 2（+60° 前右，双极性 `[-1..1]`）
/// - `Ch2`: 斜盘舵机 3（180° 正后，双极性 `[-1..1]`）
/// - `Ch3`: 尾桨螺距舵机（Tail Pitch，双极性 `[-1..1]`）
/// - `Ch4`: 主旋翼调速器油门（Main Rotor RSC，单极性 `[0..1]`）
#[derive(Copy, Clone, Debug)]
pub struct HelicopterSwashplateAllocator {
    pub governor_throttle: f32,
}

impl Default for HelicopterSwashplateAllocator {
    fn default() -> Self {
        Self {
            governor_throttle: 0.75,
        }
    }
}

impl ControlAllocator for HelicopterSwashplateAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        _feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        // 总距集体推力 [0..1] 映射到 [-1..1]（0.5 对应 0° 零总距）
        let collective = clamp_f32(wrench.force_body[2], 0.0, 1.0) * 2.0 - 1.0;
        let r = clamp_f32(wrench.torque_body[0], -1.0, 1.0);
        let p = clamp_f32(wrench.torque_body[1], -1.0, 1.0);
        let y = clamp_f32(wrench.torque_body[2], -1.0, 1.0);

        const SIN60: f32 = 0.866_025_4;
        let s1_raw = collective + SIN60 * r + 0.5 * p;
        let s2_raw = collective - SIN60 * r + 0.5 * p;
        let s3_raw = collective - p;

        let mut status = AllocationStatus::default();
        if !(-1.0..=1.0).contains(&s1_raw)
            || !(-1.0..=1.0).contains(&s2_raw)
            || !(-1.0..=1.0).contains(&s3_raw)
        {
            status.roll_saturated = true;
            status.pitch_saturated = true;
            status.thrust_saturated = true;
        }

        let rsc = if wrench.force_body[0] > 0.0 {
            wrench.force_body[0]
        } else if wrench.aux[0] > 0.0 {
            wrench.aux[0]
        } else if wrench.force_body[2] > 0.02 {
            self.governor_throttle
        } else {
            0.0
        };

        out_actuators[0] = clamp_f32(s1_raw, -1.0, 1.0);
        out_actuators[1] = clamp_f32(s2_raw, -1.0, 1.0);
        out_actuators[2] = clamp_f32(s3_raw, -1.0, 1.0);
        out_actuators[3] = y;
        out_actuators[4] = clamp_f32(rsc, 0.0, 1.0);
        status
    }
}
