//! 全载具广义控制分配器套件（均实现 `ControlAllocator`，零堆分配、零动态派发）。
//!
//! 覆盖 11 种载具构型：
//! - 多旋翼：`QuadXAllocator`、`HexaXAllocator`、`OctoXAllocator`、`TiltTricopterAllocator`
//! - 固定翼与 VTOL：`FixedWingAllocator`、`VtolQuadPlaneAllocator`、`VtolTiltrotorAllocator`
//! - 直升机：`HelicopterSwashplateAllocator`（120° CCPM）
//! - 地面/水面/水下/跟踪器：`RoverBoatAllocator`、`Submarine6DofAllocator`、`AntennaTrackerAllocator`
//! - 通用效率矩阵：`MatrixAllocator<N>`（阻尼伪逆 + 顺序优先级去饱和 + 电机失效重构）
//! - 静态分发枚举：`DynamicAllocator`（支持按 `VehicleClass` 或 `FRAME_CLASS` 构造，并给出精确 16 通道双极性舵机掩码；
//!   多旋翼电机失效时自动切换到 `MatrixAllocator` 重构，恢复健康后退回原版混控器）
//!
//! 本文件只放静态分发枚举和多旋翼共用的去饱和核心；每种载具一个子模块。

use rp_math::clamp_f32;
use rp_vehicles::VehicleClass;

use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

mod antenna_tracker;
mod fixed_wing;
mod helicopter;
mod hexa_x;
mod matrix;
mod matrix_frames;
mod matrix_solver;
#[cfg(test)]
mod matrix_tests;
mod octo_x;
mod quad_x;
mod rover_boat;
mod servo_map;
#[cfg(test)]
mod servo_map_tests;
mod submarine;
#[cfg(test)]
mod tests;
mod tilt_tricopter;
mod vtol_quadplane;
mod vtol_tiltrotor;

pub use antenna_tracker::AntennaTrackerAllocator;
pub use fixed_wing::FixedWingAllocator;
pub use helicopter::HelicopterSwashplateAllocator;
pub use hexa_x::HexaXAllocator;
pub use matrix::{MatrixAllocator, MatrixFrame, MotorGeometry, DEFAULT_PINV_DAMPING};
pub use matrix_frames::{COAX_OCTO_X, HEXA_X, OCTO_X, QUAD_PLUS, QUAD_X, Y6};
pub use matrix_solver::PinvMode;
pub use octo_x::OctoXAllocator;
pub use quad_x::QuadXAllocator;
pub use rover_boat::{DriveMode, RoverBoatAllocator};
pub use servo_map::{ServoChannelConfig, ServoFunction, ServoFunctionMap, SERVO_CHANNELS};
pub use submarine::Submarine6DofAllocator;
pub use tilt_tricopter::TiltTricopterAllocator;
pub use vtol_quadplane::VtolQuadPlaneAllocator;
pub use vtol_tiltrotor::VtolTiltrotorAllocator;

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

/// 静态分发全机型控制分配器枚举（供 1 kHz 实时主环零堆、零虚表调用任意载具分配器）
// `Matrix` 变体内联缓存 4x8 效率矩阵与伪逆（约 300 字节）；`no_std` 零堆约束下不能装箱，
// 整个枚举只在主环里常驻一份，按值内联是有意为之。
#[allow(clippy::large_enum_variant)]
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
    /// 通用效率矩阵多旋翼（Y6 / 共轴八旋翼 / 自定义，或原版 Quad/Hexa/Octo 电机失效后的重构态）
    Matrix(MatrixAllocator<8>),
}

impl DynamicAllocator {
    /// 按 `VehicleClass` 静态构造对应控制分配器
    pub fn from_vehicle_class(class: VehicleClass) -> Self {
        match class {
            VehicleClass::QuadCopter => Self::QuadX(QuadXAllocator),
            VehicleClass::TiltTricopter => Self::TiltTricopter(TiltTricopterAllocator::default()),
            VehicleClass::Helicopter => Self::Helicopter(HelicopterSwashplateAllocator::default()),
            VehicleClass::FixedWing => Self::FixedWing(FixedWingAllocator::default()),
            VehicleClass::VtolTiltrotor => Self::VtolTiltrotor(VtolTiltrotorAllocator::default()),
            VehicleClass::VtolQuadPlane => Self::VtolQuadPlane(VtolQuadPlaneAllocator::default()),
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

    /// 按 ArduPilot `FRAME_CLASS` + `FRAME_TYPE` 构造：额外支持 `1/0=QuadPlus`、`4=OctaQuad X`、`5=Y6`，
    /// 其余组合与 [`Self::from_frame_class`] 完全一致
    pub fn from_frame_class_and_type(frame_class: u8, frame_type: u8) -> Self {
        match (frame_class, frame_type) {
            (1, 0) => Self::Matrix(MatrixAllocator::quad_plus()),
            (4, _) => Self::Matrix(MatrixAllocator::coax_octo()),
            (5, _) => Self::Matrix(MatrixAllocator::y6()),
            _ => Self::from_frame_class(frame_class),
        }
    }

    /// 原版多旋翼混控器的电机数与对应矩阵机架（非原版多旋翼返回 `None`）
    fn legacy_matrix_frame(&self) -> Option<(usize, MatrixFrame)> {
        match self {
            Self::QuadX(_) => Some((4, MatrixFrame::QuadX)),
            Self::HexaX(_) => Some((6, MatrixFrame::HexaX)),
            Self::OctoX(_) => Some((8, MatrixFrame::OctoX)),
            _ => None,
        }
    }

    /// 电机健康掩码变化时在原版混控器与矩阵重构之间切换（仅在切换节拍重算一次伪逆）
    fn reconfigure_for_health(&mut self, healthy_mask: u16) {
        if let Some((count, frame)) = self.legacy_matrix_frame() {
            let bits = ((1u32 << count) - 1) as u16;
            if healthy_mask & bits != bits {
                *self = Self::Matrix(match frame {
                    MatrixFrame::QuadX => MatrixAllocator::quad_x(),
                    MatrixFrame::HexaX => MatrixAllocator::hexa_x(),
                    _ => MatrixAllocator::octo_x(),
                });
            }
        } else if let Self::Matrix(m) = self {
            let bits = m.motor_bits();
            if healthy_mask & bits == bits {
                match m.frame() {
                    MatrixFrame::QuadX => *self = Self::QuadX(QuadXAllocator),
                    MatrixFrame::HexaX => *self = Self::HexaX(HexaXAllocator),
                    MatrixFrame::OctoX => *self = Self::OctoX(OctoXAllocator),
                    _ => {}
                }
            }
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
            Self::Matrix(m) => m.motor_count(),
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
            Self::QuadX(_) | Self::HexaX(_) | Self::OctoX(_) | Self::Matrix(_) => [false; 16],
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
        self.reconfigure_for_health(feedback.healthy_mask);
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
            Self::Matrix(a) => a.allocate(wrench, feedback, out_actuators),
        }
    }
}
