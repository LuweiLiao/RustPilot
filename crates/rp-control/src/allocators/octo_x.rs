//! 单一职责：Octo-X 八旋翼控制分配。

use rp_math::clamp_f32;

use super::allocate_multicopter_desaturated;
use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

/// ArduPilot Octo-X 八旋翼控制分配器（8 电机 + 推力去饱和）
///
/// 电机序严格对齐 ArduPilot `MOTOR_FRAME_OCTA / X`（每 45° 交错 CW/CCW）：
/// - M1(ch0): 22.5° CW, M2(ch1): 202.5° CW, M3(ch2): 67.5° CCW, M4(ch3): 157.5° CCW,
/// - M5(ch4): 337.5° CCW, M6(ch5): 247.5° CCW, M7(ch6): 292.5° CW, M8(ch7): 112.5° CW
#[derive(Copy, Clone, Debug, Default)]
pub struct OctoXAllocator;

impl ControlAllocator for OctoXAllocator {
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

        const S225: f32 = 0.382_683_43; // sin(22.5°)
        const C225: f32 = 0.923_879_5; // cos(22.5°)

        let mix_rp = [
            -S225 * r + C225 * p, // M1: 22.5° (FR inner, CW)
            S225 * r - C225 * p,  // M2: 202.5° (RL inner, CW)
            -C225 * r + S225 * p, // M3: 67.5° (FR outer, CCW)
            -S225 * r - C225 * p, // M4: 157.5° (RR inner, CCW)
            S225 * r + C225 * p,  // M5: 337.5° (FL inner, CCW)
            C225 * r - S225 * p,  // M6: 247.5° (RL outer, CCW)
            C225 * r + S225 * p,  // M7: 292.5° (FL outer, CW)
            -C225 * r - S225 * p, // M8: 112.5° (RR outer, CW)
        ];
        let mix_y = [-y, -y, y, y, y, y, -y, -y];
        allocate_multicopter_desaturated(thrust, mix_rp, mix_y, out_actuators)
    }
}
