//! 多旋翼：机型描述、`FRAME_CLASS` 映射与 ArduCopter `custom_mode` 表。

use crate::{FlightMode, VehicleClass, VehicleDescriptor};

/// Quad / Hexa / Octo / OctaQuad / Y6 共用此类别
pub(super) const QUAD_COPTER: VehicleDescriptor = VehicleDescriptor {
    class: VehicleClass::QuadCopter,
    mav_type: 2, // MAV_TYPE_QUADROTOR
    default_mode: FlightMode::Stabilize,
    can_hover: true,
    wing_borne: false,
    airborne: true,
};

pub(super) const TILT_TRICOPTER: VehicleDescriptor = VehicleDescriptor {
    class: VehicleClass::TiltTricopter,
    mav_type: 15, // MAV_TYPE_TRICOPTER
    default_mode: FlightMode::Stabilize,
    can_hover: true,
    wing_borne: false,
    airborne: true,
};

pub(super) const fn from_frame_class(frame_class: u8) -> Option<VehicleClass> {
    match frame_class {
        1..=5 => Some(VehicleClass::QuadCopter),
        7 => Some(VehicleClass::TiltTricopter),
        _ => None,
    }
}

pub(super) const fn to_custom_mode(mode: FlightMode) -> u32 {
    match mode {
        FlightMode::Stabilize | FlightMode::Manual => 0,
        FlightMode::Acro => 1,
        FlightMode::AltHold => 2,
        FlightMode::Auto => 3,
        FlightMode::Guided => 4,
        FlightMode::Loiter => 5,
        FlightMode::Rtl => 6,
        FlightMode::Land => 9,
        FlightMode::Circle => 7,
        FlightMode::Drift => 11,
        FlightMode::Sport => 13,
        FlightMode::AutoTune => 15,
        FlightMode::PosHold => 16,
        FlightMode::Brake => 17,
        FlightMode::Throw => 18,
        FlightMode::GuidedNoGps => 20,
        FlightMode::SmartRtl => 21,
        FlightMode::FlowHold => 22,
        FlightMode::Follow => 23,
        FlightMode::ZigZag => 24,
        FlightMode::SystemId => 25,
        FlightMode::Autorotate => 26,
        FlightMode::Turtle => 27,
        _ => 0,
    }
}

pub(super) const fn from_custom_mode(custom_mode: u32) -> Option<FlightMode> {
    match custom_mode {
        0 => Some(FlightMode::Stabilize),
        1 => Some(FlightMode::Acro),
        2 => Some(FlightMode::AltHold),
        3 => Some(FlightMode::Auto),
        4 => Some(FlightMode::Guided),
        5 => Some(FlightMode::Loiter),
        6 => Some(FlightMode::Rtl),
        9 => Some(FlightMode::Land),
        7 => Some(FlightMode::Circle),
        11 => Some(FlightMode::Drift),
        13 => Some(FlightMode::Sport),
        15 => Some(FlightMode::AutoTune),
        16 => Some(FlightMode::PosHold),
        17 => Some(FlightMode::Brake),
        18 => Some(FlightMode::Throw),
        20 => Some(FlightMode::GuidedNoGps),
        21 => Some(FlightMode::SmartRtl),
        22 => Some(FlightMode::FlowHold),
        23 => Some(FlightMode::Follow),
        24 => Some(FlightMode::ZigZag),
        25 => Some(FlightMode::SystemId),
        26 => Some(FlightMode::Autorotate),
        27 => Some(FlightMode::Turtle),
        _ => None,
    }
}
