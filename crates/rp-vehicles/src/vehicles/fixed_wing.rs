//! 固定翼：机型描述、`FRAME_CLASS` 映射与 ArduPlane `custom_mode` 表。

use super::vtol;
use crate::{FlightMode, VehicleClass, VehicleDescriptor};

pub(super) const FIXED_WING: VehicleDescriptor = VehicleDescriptor {
    class: VehicleClass::FixedWing,
    mav_type: 1, // MAV_TYPE_FIXED_WING
    default_mode: FlightMode::Manual,
    can_hover: false,
    wing_borne: true,
    airborne: true,
};

/// 没有对应编号的模式（目前只有 `AltHold`）使用的回退值
const UNMAPPED_MODE: u32 = 17;

pub(super) const fn from_frame_class(frame_class: u8) -> Option<VehicleClass> {
    match frame_class {
        10 | 20 => Some(VehicleClass::FixedWing),
        _ => None,
    }
}

/// ArduPlane 固件的完整表，固定翼与 VTOL 共用；Q 系列编号见 [`vtol`]。
pub(super) const fn to_custom_mode(mode: FlightMode) -> u32 {
    match mode {
        FlightMode::Manual => 0,
        FlightMode::Stabilize => 2,
        FlightMode::Acro => 4,
        FlightMode::Fbwa => 5,
        FlightMode::Cruise => 7,
        FlightMode::Auto => 10,
        FlightMode::Rtl => 11,
        FlightMode::Loiter => 12,
        FlightMode::Guided => 15,
        FlightMode::Circle => 1,
        FlightMode::Drift => 3,
        FlightMode::Sport => 4,
        FlightMode::AutoTune => 8,
        FlightMode::PosHold => 16,
        FlightMode::Brake => 17,
        FlightMode::Throw => UNMAPPED_MODE,
        FlightMode::AltHold => 6,
        FlightMode::GuidedNoGps => 15,
        FlightMode::SmartRtl => 11,
        FlightMode::FlowHold => 12,
        FlightMode::Follow => UNMAPPED_MODE,
        FlightMode::ZigZag => 10,
        FlightMode::SystemId => 10,
        FlightMode::Autorotate => 24,
        FlightMode::Turtle => 23,
        _ => match vtol::q_mode_number(mode) {
            Some(number) => number,
            None => UNMAPPED_MODE,
        },
    }
}

pub(super) const fn from_custom_mode(custom_mode: u32) -> Option<FlightMode> {
    match custom_mode {
        0 => Some(FlightMode::Manual),
        2 => Some(FlightMode::Stabilize),
        4 => Some(FlightMode::Acro),
        5 => Some(FlightMode::Fbwa),
        6 => Some(FlightMode::AltHold),
        7 => Some(FlightMode::Cruise),
        10 => Some(FlightMode::Auto),
        11 => Some(FlightMode::Rtl),
        12 => Some(FlightMode::Loiter),
        15 => Some(FlightMode::Guided),
        1 => Some(FlightMode::Circle),
        3 => Some(FlightMode::Drift),
        8 => Some(FlightMode::AutoTune),
        16 => Some(FlightMode::PosHold),
        24 => Some(FlightMode::Autorotate),
        23 => Some(FlightMode::Turtle),
        _ => vtol::q_mode_from_number(custom_mode),
    }
}
