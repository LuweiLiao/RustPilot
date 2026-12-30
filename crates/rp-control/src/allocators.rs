//! 全载具广义控制分配器套件（均实现 `ControlAllocator`，零堆分配、零动态派发）。
//!
//! 覆盖 11 种载具构型：
//! - 多旋翼：`QuadXAllocator`、`HexaXAllocator`、`OctoXAllocator`、`TiltTricopterAllocator`
//! - 固定翼与 VTOL：`FixedWingAllocator`、`VtolQuadPlaneAllocator`、`VtolTiltrotorAllocator`
//! - 直升机：`HelicopterSwashplateAllocator`（120° CCPM）
//! - 地面/水面/水下/跟踪器：`RoverBoatAllocator`、`Submarine6DofAllocator`、`AntennaTrackerAllocator`
//! - 静态分发枚举：`DynamicAllocator`（支持按 `VehicleClass` 或 `FRAME_CLASS` 构造，并给出精确 16 通道双极性舵机掩码）

use core::f32::consts::FRAC_PI_2;
use rp_math::clamp_f32;
use rp_vehicles::VehicleClass;

use crate::{
    ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench, QuadXAllocator,
    TiltTricopterAllocator,
};

/// 多旋翼通用推力去饱和分配核心（优先保证 Roll/Pitch 差动力矩不畸变）
fn allocate_multicopter_desaturated<const N: usize>(
    thrust: f32,
    mix_rp: [f32; N],
    mix_y: [f32; N],
    out_actuators: &mut [f32; 16],
) -> AllocationStatus {
    let mut raw = [0.0f32; N];
    let mut max_v = f32::NEG_INFINITY;
    let mut min_v = f32::INFINITY;
    for i in 0..N {
        raw[i] = thrust + mix_rp[i] + mix_y[i];
        if raw[i] > max_v {
            max_v = raw[i];
        }
        if raw[i] < min_v {
            min_v = raw[i];
        }
    }

    let mut status = AllocationStatus::default();
    let mut shift = 0.0f32;
    if max_v > 1.0 {
        shift = 1.0 - max_v;
        status.thrust_saturated = true;
    } else if min_v < 0.0 {
        shift = -min_v;
        status.thrust_saturated = true;
    }

    for i in 0..N {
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
            -r,                  // M1: Right 90°
            r,                   // M2: Left -90°
            0.5 * r + SIN60 * p, // M3: Front-Left -30°
            -0.5 * r - SIN60 * p, // M4: Rear-Right 150°
            -0.5 * r + SIN60 * p, // M5: Front-Right 30°
            0.5 * r - SIN60 * p, // M6: Rear-Left -150°
        ];
        // CW = -y, CCW = +y（右手法则下正偏航为机头右转 CW，需增加 CCW 电机反扭）
        let mix_y = [-y, y, -y, y, y, -y];
        allocate_multicopter_desaturated(thrust, mix_rp, mix_y, out_actuators)
    }
}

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
                force_body: [0.0, 0.0, clamp_f32(wrench.force_body[2], 0.0, 1.0) * mc_blend],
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

/// 倾转旋翼 VTOL 分配器（前双倾转电机 + 后升力电机 + 气动舵面 + 连续倾转角 `wrench.aux[0]`）
///
/// 通道布局：
/// - `Ch0`: 前左倾转电机（单极性 `[0..1]`）
/// - `Ch1`: 前右倾转电机（单极性 `[0..1]`）
/// - `Ch2`: 后部升力电机（单极性 `[0..1]`，随倾转角增大自动减载关闭）
/// - `Ch3`: 左倾转舵机（双极性 `[-1..1]`，悬停态叠加差动倾转偏航）
/// - `Ch4`: 右倾转舵机（双极性 `[-1..1]`，悬停态叠加差动倾转偏航）
/// - `Ch5`: 副翼（双极性 `[-1..1]`）
/// - `Ch6`: 升降舵（双极性 `[-1..1]`）
/// - `Ch7`: 方向舵（双极性 `[-1..1]`）
#[derive(Copy, Clone, Debug)]
pub struct VtolTiltrotorAllocator {
    pub max_tilt_rad: f32,
    pub hover_tilt_yaw_gain: f32,
    pub fw_diff_yaw_gain: f32,
}

impl Default for VtolTiltrotorAllocator {
    fn default() -> Self {
        Self {
            max_tilt_rad: FRAC_PI_2,
            hover_tilt_yaw_gain: 0.35,
            fw_diff_yaw_gain: 0.25,
        }
    }
}

impl ControlAllocator for VtolTiltrotorAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        _feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        let max_tilt = self.max_tilt_rad.max(0.1);
        let tilt_rad = clamp_f32(wrench.aux[0], 0.0, max_tilt);
        let blend = clamp_f32(tilt_rad / max_tilt, 0.0, 1.0);
        let (sin_t, cos_t) = libm::sincosf(tilt_rad);

        let thrust_v = clamp_f32(wrench.force_body[2], 0.0, 1.0);
        let thrust_f = clamp_f32(wrench.force_body[0], 0.0, 1.0);
        let r = clamp_f32(wrench.torque_body[0], -1.0, 1.0);
        let p = clamp_f32(wrench.torque_body[1], -1.0, 1.0);
        let y = clamp_f32(wrench.torque_body[2], -1.0, 1.0);

        const SIN60: f32 = 0.866_025_4;
        let m_fl_hover = thrust_v + SIN60 * r + 0.5 * p;
        let m_fr_hover = thrust_v - SIN60 * r + 0.5 * p;
        let m_rear_hover = thrust_v - p;

        let m_fl_raw = cos_t * m_fl_hover + sin_t * (thrust_f + self.fw_diff_yaw_gain * y);
        let m_fr_raw = cos_t * m_fr_hover + sin_t * (thrust_f - self.fw_diff_yaw_gain * y);
        let m_rear_raw = cos_t * m_rear_hover;

        // 倾转角 [0..max_tilt] -> 舵机 [-1..+1]，悬停时通过左右差动倾转提供偏航力矩
        let base_servo = 2.0 * blend - 1.0;
        let diff_tilt = cos_t * self.hover_tilt_yaw_gain * y;
        let tilt_l_raw = base_servo + diff_tilt;
        let tilt_r_raw = base_servo - diff_tilt;

        let mut status = AllocationStatus::default();
        if m_fl_raw > 1.0 || m_fr_raw > 1.0 || m_rear_raw > 1.0 {
            status.thrust_saturated = true;
        }
        if !(-1.0..=1.0).contains(&tilt_l_raw) || !(-1.0..=1.0).contains(&tilt_r_raw) {
            status.yaw_saturated = true;
        }

        out_actuators[0] = clamp_f32(m_fl_raw, 0.0, 1.0);
        out_actuators[1] = clamp_f32(m_fr_raw, 0.0, 1.0);
        out_actuators[2] = clamp_f32(m_rear_raw, 0.0, 1.0);
        out_actuators[3] = clamp_f32(tilt_l_raw, -1.0, 1.0);
        out_actuators[4] = clamp_f32(tilt_r_raw, -1.0, 1.0);
        out_actuators[5] = clamp_f32(r * blend, -1.0, 1.0);
        out_actuators[6] = clamp_f32(p * blend, -1.0, 1.0);
        out_actuators[7] = clamp_f32(y * blend, -1.0, 1.0);
        status
    }
}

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
        let h_peak = horiz
            .iter()
            .fold(0.0f32, |acc, &v| acc.max(libm::fabsf(v)));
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

/// 静态分发全机型控制分配器枚举（供 1 kHz 实时主环零堆、零虚表调用任意载具分配器）
#[derive(Copy, Clone, Debug)]
pub enum DynamicAllocator {
    QuadX(QuadXAllocator),
    HexaX(HexaXAllocator),
    OctoX(OctoXAllocator),
    TiltTricopter(TiltTricopterAllocator),
    FixedWing(FixedWingAllocator),
    VtolQuadPlane(VtolQuadPlaneAllocator),
    VtolTiltrotor(VtolTiltrotorAllocator),
    Helicopter(HelicopterSwashplateAllocator),
    RoverBoat(RoverBoatAllocator),
    Submarine(Submarine6DofAllocator),
    AntennaTracker(AntennaTrackerAllocator),
}

impl DynamicAllocator {
    /// 按 `VehicleClass` 静态构造对应控制分配器
    pub fn from_vehicle_class(class: VehicleClass) -> Self {
        match class {
            VehicleClass::QuadCopter => Self::QuadX(QuadXAllocator),
            VehicleClass::TiltTricopter => Self::TiltTricopter(TiltTricopterAllocator::default()),
            VehicleClass::Helicopter => Self::Helicopter(HelicopterSwashplateAllocator::default()),
            VehicleClass::FixedWing => Self::FixedWing(FixedWingAllocator::default()),
            VehicleClass::VtolTiltrotor => {
                Self::VtolTiltrotor(VtolTiltrotorAllocator::default())
            }
            VehicleClass::VtolQuadPlane => {
                Self::VtolQuadPlane(VtolQuadPlaneAllocator::default())
            }
            VehicleClass::Rover => Self::RoverBoat(RoverBoatAllocator::new(DriveMode::Ackermann)),
            VehicleClass::Boat => Self::RoverBoat(RoverBoatAllocator::new(DriveMode::SkidSteer)),
            VehicleClass::Submarine => Self::Submarine(Submarine6DofAllocator),
            VehicleClass::AntennaTracker => Self::AntennaTracker(AntennaTrackerAllocator),
        }
    }

    /// 按 ArduPilot `FRAME_CLASS` 编号构造对应控制分配器（额外区分 `2=HexaX`、`3=OctoX`）
    pub fn from_frame_class(frame_class: u8) -> Self {
        match frame_class {
            2 => Self::HexaX(HexaXAllocator),
            3 => Self::OctoX(OctoXAllocator),
            other => Self::from_vehicle_class(VehicleClass::from_frame_class(other)),
        }
    }

    /// 返回需要施加多旋翼地面怠速与空中最小推力缩放的主推进电机数量（固定翼/车船/潜器返回 0）
    pub const fn multicopter_motor_count(&self) -> usize {
        match self {
            Self::QuadX(_) => 4,
            Self::HexaX(_) => 6,
            Self::OctoX(_) => 8,
            Self::TiltTricopter(_) => 3,
            Self::VtolQuadPlane(_) => 4,
            Self::VtolTiltrotor(_) => 3,
            Self::FixedWing(_)
            | Self::Helicopter(_)
            | Self::RoverBoat(_)
            | Self::Submarine(_)
            | Self::AntennaTracker(_) => 0,
        }
    }

    /// 返回 16 通道中哪些通道是双极性舵机/双向电调（`true`: `[-1..1]` -> 1000..2000 us 中立 1500；`false`: `[0..1]` -> 1000..2000 us）
    pub const fn bipolar_servo_mask(&self) -> [bool; 16] {
        match self {
            Self::QuadX(_) | Self::HexaX(_) | Self::OctoX(_) => [false; 16],
            Self::TiltTricopter(_) => [
                false, false, false, true, false, false, false, false, false, false, false, false,
                false, false, false, false,
            ],
            Self::FixedWing(_) => [
                true, true, false, true, true, false, false, false, false, false, false, false,
                false, false, false, false,
            ],
            Self::VtolQuadPlane(_) => [
                false, false, false, false, true, true, false, true, false, false, false, false,
                false, false, false, false,
            ],
            Self::VtolTiltrotor(_) => [
                false, false, false, true, true, true, true, true, false, false, false, false,
                false, false, false, false,
            ],
            Self::Helicopter(_) => [
                true, true, true, true, false, false, false, false, false, false, false, false,
                false, false, false, false,
            ],
            Self::RoverBoat(_) | Self::AntennaTracker(_) => [
                true, true, false, false, false, false, false, false, false, false, false, false,
                false, false, false, false,
            ],
            Self::Submarine(_) => [
                true, true, true, true, true, true, true, true, false, false, false, false, false,
                false, false, false,
            ],
        }
    }
}

impl ControlAllocator for DynamicAllocator {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        match self {
            Self::QuadX(a) => a.allocate(wrench, feedback, out_actuators),
            Self::HexaX(a) => a.allocate(wrench, feedback, out_actuators),
            Self::OctoX(a) => a.allocate(wrench, feedback, out_actuators),
            Self::TiltTricopter(a) => a.allocate(wrench, feedback, out_actuators),
            Self::FixedWing(a) => a.allocate(wrench, feedback, out_actuators),
            Self::VtolQuadPlane(a) => a.allocate(wrench, feedback, out_actuators),
            Self::VtolTiltrotor(a) => a.allocate(wrench, feedback, out_actuators),
            Self::Helicopter(a) => a.allocate(wrench, feedback, out_actuators),
            Self::RoverBoat(a) => a.allocate(wrench, feedback, out_actuators),
            Self::Submarine(a) => a.allocate(wrench, feedback, out_actuators),
            Self::AntennaTracker(a) => a.allocate(wrench, feedback, out_actuators),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hexa_x_allocator_is_orthogonal_and_desaturates() {
        let mut alloc = HexaXAllocator;
        let fb = ActuatorFeedback::default();
        let mut out = [0.0; 16];

        // 悬停 + 正滚转：左侧电机 (M2, M3, M6) 推力高于右侧电机 (M1, M4, M5)
        let w = ControlWrench {
            force_body: [0.0, 0.0, 0.92],
            torque_body: [0.2, 0.0, 0.0],
            aux: [0.0; 4],
        };
        let st = alloc.allocate(&w, &fb, &mut out);
        assert!(st.thrust_saturated);
        assert!((out[1] - out[0] - 0.4).abs() < 1e-5);
        assert!(out[2] > out[4] && out[5] > out[3]);

        // 纯正偏航：CCW 电机 (M2, M4, M5) > CW 电机 (M1, M3, M6)
        let wy = ControlWrench {
            force_body: [0.0, 0.0, 0.5],
            torque_body: [0.0, 0.0, 0.15],
            aux: [0.0; 4],
        };
        alloc.allocate(&wy, &fb, &mut out);
        assert!(out[1] > 0.6 && out[3] > 0.6 && out[4] > 0.6);
        assert!(out[0] < 0.4 && out[2] < 0.4 && out[5] < 0.4);
    }

    #[test]
    fn octo_x_allocator_is_orthogonal_and_desaturates() {
        let mut alloc = OctoXAllocator;
        let fb = ActuatorFeedback::default();
        let mut out = [0.0; 16];

        // 纯俯仰抬头：前部 4 电机 (M1, M3, M5, M7) > 后部 4 电机 (M2, M4, M6, M8)
        let wp = ControlWrench {
            force_body: [0.0, 0.0, 0.5],
            torque_body: [0.0, 0.2, 0.0],
            aux: [0.0; 4],
        };
        let st = alloc.allocate(&wp, &fb, &mut out);
        assert!(!st.thrust_saturated);
        let front_sum = out[0] + out[2] + out[4] + out[6];
        let rear_sum = out[1] + out[3] + out[5] + out[7];
        assert!(front_sum > rear_sum + 0.8);

        // 高油门天花板去饱和保持完整差动
        let wsat = ControlWrench {
            force_body: [0.0, 0.0, 0.98],
            torque_body: [0.2, 0.0, 0.0],
            aux: [0.0; 4],
        };
        let st2 = alloc.allocate(&wsat, &fb, &mut out);
        assert!(st2.thrust_saturated);
        assert!((out[5] - out[2] - 0.369_551_8).abs() < 1e-4);
    }

    #[test]
    fn fixed_wing_allocator_maps_surfaces_throttle_and_flaperon() {
        let mut alloc = FixedWingAllocator::default();
        let mut out = [0.0; 16];
        let w = ControlWrench {
            force_body: [0.7, 0.0, 0.0],
            torque_body: [0.4, -0.3, 0.2],
            aux: [0.0, 0.4, 0.0, 0.0], // flaperon flap = 0.4 * 0.5 = 0.2
        };
        let st = alloc.allocate(&w, &ActuatorFeedback::default(), &mut out);
        assert!(!st.roll_saturated && !st.thrust_saturated);
        assert!((out[0] - 0.6).abs() < 1e-5); // Ail L = +0.4 + 0.2
        assert!((out[1] - (-0.3)).abs() < 1e-5); // Elevator
        assert!((out[2] - 0.7).abs() < 1e-5); // Throttle
        assert!((out[3] - 0.2).abs() < 1e-5); // Rudder
        assert!((out[4] - (-0.2)).abs() < 1e-5); // Ail R = -0.4 + 0.2
    }

    #[test]
    fn vtol_quadplane_blends_smoothly_between_mc_and_fw() {
        let mut alloc = VtolQuadPlaneAllocator::default();
        let fb = ActuatorFeedback::default();
        let mut out_mc = [0.0; 16];
        let mut out_mid = [0.0; 16];
        let mut out_fw = [0.0; 16];

        let base = ControlWrench {
            force_body: [0.6, 0.0, 0.5],
            torque_body: [0.3, 0.2, 0.1],
            aux: [0.0, 0.0, 0.0, 0.0],
        };
        alloc.allocate(&base, &fb, &mut out_mc);
        assert!(out_mc[0] > 0.1 && out_mc[4].abs() < 1e-6);

        let mid = ControlWrench {
            aux: [0.5, 0.0, 0.0, 0.0],
            ..base
        };
        alloc.allocate(&mid, &fb, &mut out_mid);
        assert!(out_mid[0] > 0.0 && out_mid[0] < out_mc[0]);
        assert!((out_mid[4] - 0.15).abs() < 1e-5);

        let fw = ControlWrench {
            aux: [1.0, 0.0, 0.0, 0.0],
            ..base
        };
        alloc.allocate(&fw, &fb, &mut out_fw);
        assert!(out_fw[0].abs() < 1e-6 && out_fw[1].abs() < 1e-6);
        assert!((out_fw[4] - 0.3).abs() < 1e-5);
        assert!((out_fw[5] - 0.2).abs() < 1e-5);
        assert!((out_fw[6] - 0.6).abs() < 1e-5);
        assert!((out_fw[7] - 0.1).abs() < 1e-5);
    }

    #[test]
    fn vtol_tiltrotor_blends_motors_servos_and_surfaces() {
        let mut alloc = VtolTiltrotorAllocator::default();
        let fb = ActuatorFeedback::default();
        let mut out_hover = [0.0; 16];
        let mut out_cruise = [0.0; 16];

        // 纯悬停 (tilt = 0): 后升力电机激活、倾转舵机在 -1 附近并产生差动偏航、气动舵面归零
        let w_hover = ControlWrench {
            force_body: [0.0, 0.0, 0.55],
            torque_body: [0.1, 0.0, 0.4],
            aux: [0.0; 4],
        };
        alloc.allocate(&w_hover, &fb, &mut out_hover);
        assert!(out_hover[2] > 0.5);
        assert!(out_hover[3] > out_hover[4], "hover yaw should tilt left/right differentially");
        assert!(out_hover[5].abs() < 1e-6);

        // 纯前飞 (tilt = PI/2): 后升力电机关闭、两倾转舵机到位 +1.0、副翼/升降舵/方向舵全权激活
        let w_cruise = ControlWrench {
            force_body: [0.65, 0.0, 0.0],
            torque_body: [0.3, -0.2, 0.2],
            aux: [FRAC_PI_2, 0.0, 0.0, 0.0],
        };
        alloc.allocate(&w_cruise, &fb, &mut out_cruise);
        assert!(out_cruise[2] < 1e-4);
        assert!((out_cruise[3] - 1.0).abs() < 1e-4 && (out_cruise[4] - 1.0).abs() < 1e-4);
        assert!(out_cruise[0] > out_cruise[1], "differential thrust assists yaw in FW");
        assert!((out_cruise[5] - 0.3).abs() < 1e-4);
        assert!((out_cruise[6] - (-0.2)).abs() < 1e-4);
        assert!((out_cruise[7] - 0.2).abs() < 1e-4);
    }

    #[test]
    fn helicopter_ccpm_swashplate_decouples_collective_roll_pitch() {
        let mut alloc = HelicopterSwashplateAllocator::default();
        let fb = ActuatorFeedback::default();
        let mut out = [0.0; 16];

        // 中位总距 (0.5 -> 0.0) + 纯俯仰 (+0.4) -> 3 个斜盘舵机和为 0（零总距耦合）
        let wp = ControlWrench {
            force_body: [0.0, 0.0, 0.5],
            torque_body: [0.0, 0.4, 0.25],
            aux: [0.0; 4],
        };
        alloc.allocate(&wp, &fb, &mut out);
        assert!((out[0] + out[1] + out[2]).abs() < 1e-5);
        assert!((out[3] - 0.25).abs() < 1e-5);
        assert!((out[4] - 0.75).abs() < 1e-5);

        // 纯滚转：s1 = -s2, s3 = 0
        let wr = ControlWrench {
            force_body: [0.0, 0.0, 0.5],
            torque_body: [0.5, 0.0, 0.0],
            aux: [0.0; 4],
        };
        alloc.allocate(&wr, &fb, &mut out);
        assert!((out[0] + out[1]).abs() < 1e-5);
        assert!(out[0] > 0.4 && out[2].abs() < 1e-5);
    }

    #[test]
    fn rover_boat_supports_skid_steer_and_ackermann() {
        let fb = ActuatorFeedback::default();
        let mut out = [0.0; 16];
        let w = ControlWrench {
            force_body: [0.8, 0.0, 0.0],
            torque_body: [0.0, 0.0, 0.4],
            aux: [0.0; 4],
        };

        let mut skid = RoverBoatAllocator::new(DriveMode::SkidSteer);
        let st = skid.allocate(&w, &fb, &mut out);
        assert!(st.thrust_saturated);
        assert!((out[0] - 1.0).abs() < 1e-5); // normalized 1.2/1.2
        assert!((out[1] - (0.4 / 1.2)).abs() < 1e-5);

        let mut ack = RoverBoatAllocator::new(DriveMode::Ackermann);
        let st2 = ack.allocate(&w, &fb, &mut out);
        assert!(!st2.thrust_saturated);
        assert!((out[0] - 0.4).abs() < 1e-5);
        assert!((out[1] - 0.8).abs() < 1e-5);
    }

    #[test]
    fn submarine_6dof_allocator_decouples_all_six_axes() {
        let mut alloc = Submarine6DofAllocator;
        let fb = ActuatorFeedback::default();
        let mut out = [0.0; 16];

        // 纯横荡 (+Fy 右移)：T2,T3 正推，T1,T4 反推；垂直推进器全为 0
        let sway = ControlWrench {
            force_body: [0.0, 0.5, 0.0],
            torque_body: [0.0; 3],
            aux: [0.0; 4],
        };
        alloc.allocate(&sway, &fb, &mut out);
        assert!((out[0] + 0.5).abs() < 1e-5 && (out[3] + 0.5).abs() < 1e-5);
        assert!((out[1] - 0.5).abs() < 1e-5 && (out[2] - 0.5).abs() < 1e-5);
        assert!(out[4..8].iter().all(|&v| v.abs() < 1e-6));

        // 垂直垂荡 + 滚转 + 俯仰组合测试
        let vert = ControlWrench {
            force_body: [0.0, 0.0, 0.6],
            torque_body: [0.3, 0.3, 0.0],
            aux: [0.0; 4],
        };
        let st = alloc.allocate(&vert, &fb, &mut out);
        assert!(st.thrust_saturated); // T6 = 0.6+0.3+0.3 = 1.2 -> normalized
        assert!((out[5] - 1.0).abs() < 1e-5);
    }

    #[test]
    fn antenna_tracker_and_dynamic_allocator_dispatch_all_vehicle_classes() {
        let classes = [
            VehicleClass::QuadCopter,
            VehicleClass::TiltTricopter,
            VehicleClass::Helicopter,
            VehicleClass::FixedWing,
            VehicleClass::VtolTiltrotor,
            VehicleClass::VtolQuadPlane,
            VehicleClass::Rover,
            VehicleClass::Boat,
            VehicleClass::Submarine,
            VehicleClass::AntennaTracker,
        ];
        let w = ControlWrench {
            force_body: [0.5, 0.1, 0.5],
            torque_body: [0.1, -0.2, 0.3],
            aux: [0.5, 0.0, 0.0, 0.0],
        };
        let fb = ActuatorFeedback::default();
        for class in classes {
            let mut dyn_alloc = DynamicAllocator::from_vehicle_class(class);
            let mask = dyn_alloc.bipolar_servo_mask();
            let mut out = [0.0; 16];
            let _ = dyn_alloc.allocate(&w, &fb, &mut out);
            for i in 0..16 {
                assert!(out[i].is_finite());
                if mask[i] {
                    assert!((-1.0..=1.0).contains(&out[i]));
                } else {
                    assert!((0.0..=1.0).contains(&out[i]));
                }
            }
        }

        // 验证 FRAME_CLASS=2/3 分别派发至 HexaX 与 OctoX
        assert!(matches!(
            DynamicAllocator::from_frame_class(2),
            DynamicAllocator::HexaX(_)
        ));
        assert!(matches!(
            DynamicAllocator::from_frame_class(3),
            DynamicAllocator::OctoX(_)
        ));

        // 天线跟踪器直接验证 Pan/Tilt 输出
        let mut tracker = DynamicAllocator::from_vehicle_class(VehicleClass::AntennaTracker);
        let mut out = [0.0; 16];
        tracker.allocate(&w, &fb, &mut out);
        assert!((out[0] - 0.3).abs() < 1e-5);
        assert!((out[1] - (-0.2)).abs() < 1e-5);
    }
}
