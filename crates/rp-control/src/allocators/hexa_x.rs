//! 单一职责：Hexa-X 六旋翼控制分配。

use rp_math::clamp_f32;

use super::allocate_multicopter_desaturated;
use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

/// ArduPilot Hexa-X 六旋翼控制分配器（6 电机 + 推力去饱和）
///
/// 电机序与旋转方向严格对齐 ArduPilot `MOTOR_FRAME_HEXA / X`：
/// - M1(ch0): 右 90° (CW)
/// - M2(ch1): 左 -90° (CCW)
/// - M3(ch2): 前左 -30° (CW)
/// - M4(ch3): 后右 150° (CCW)
/// - M5(ch4): 前右 30° (CCW)
/// - M6(ch5): 后左 -150° (CW)
#[derive(Copy, Clone, Debug, Default)]
pub struct HexaXAllocator;

impl ControlAllocator for HexaXAllocator {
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

        const SIN60: f32 = 0.866_025_4;
        let mix_rp = [
            -r,                   // M1: Right 90°
            r,                    // M2: Left -90°
            0.5 * r + SIN60 * p,  // M3: Front-Left -30°
            -0.5 * r - SIN60 * p, // M4: Rear-Right 150°
            -0.5 * r + SIN60 * p, // M5: Front-Right 30°
            0.5 * r - SIN60 * p,  // M6: Rear-Left -150°
        ];
        // CW = -y, CCW = +y（右手法则下正偏航为机头右转 CW，需增加 CCW 电机反扭）
        let mix_y = [-y, y, -y, y, y, -y];
        allocate_multicopter_desaturated(thrust, mix_rp, mix_y, out_actuators)
    }
}
