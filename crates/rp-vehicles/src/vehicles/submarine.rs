//! 水下机器人：机型描述、`FRAME_CLASS` 映射与 ArduSub `custom_mode` 表。

use crate::{FlightMode, VehicleClass, VehicleDescriptor};

pub(super) const SUBMARINE: VehicleDescriptor = VehicleDescriptor {
    class: VehicleClass::Submarine,
    mav_type: 12, // MAV_TYPE_SUBMARINE
    default_mode: FlightMode::Manual,
    can_hover: false,
    wing_borne: false,
    airborne: false,
};

pub(super) const fn from_frame_class(frame_class: u8) -> Option<VehicleClass> {
    match frame_class {
        40 => Some(VehicleClass::Submarine),
        _ => None,
    }
}

pub(super) const fn to_custom_mode(mode: FlightMode) -> u32 {
    match mode {
        FlightMode::Stabilize => 0,
        FlightMode::Acro => 1,
        FlightMode::AltHold => 2,
        FlightMode::Auto => 3,
        FlightMode::Guided => 4,
        FlightMode::Manual => 19,
        FlightMode::GuidedNoGps => 4,
        FlightMode::Circle => 7,
        FlightMode::PosHold => 16,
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
        19 => Some(FlightMode::Manual),
        7 => Some(FlightMode::Circle),
        16 => Some(FlightMode::PosHold),
        _ => None,
    }
}
