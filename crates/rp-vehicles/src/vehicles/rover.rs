//! 地面车与水面船：机型描述、`FRAME_CLASS` 映射与 ArduRover `custom_mode` 表。

use crate::{FlightMode, VehicleClass, VehicleDescriptor};

pub(super) const ROVER: VehicleDescriptor = VehicleDescriptor {
    class: VehicleClass::Rover,
    mav_type: 10, // MAV_TYPE_GROUND_ROVER
    default_mode: FlightMode::Manual,
    can_hover: false,
    wing_borne: false,
    airborne: false,
};

pub(super) const BOAT: VehicleDescriptor = VehicleDescriptor {
    class: VehicleClass::Boat,
    mav_type: 11, // MAV_TYPE_SURFACE_BOAT
    default_mode: FlightMode::Manual,
    can_hover: false,
    wing_borne: false,
    airborne: false,
};

pub(super) const fn from_frame_class(frame_class: u8) -> Option<VehicleClass> {
    match frame_class {
        30 => Some(VehicleClass::Rover),
        31 => Some(VehicleClass::Boat),
        _ => None,
    }
}

pub(super) const fn to_custom_mode(mode: FlightMode) -> u32 {
    match mode {
        FlightMode::Manual => 0,
        FlightMode::Acro => 1,
        FlightMode::Auto => 10,
        FlightMode::Rtl => 11,
        FlightMode::Guided => 15,
        FlightMode::SmartRtl => 12,
        FlightMode::Circle => 1,
        FlightMode::Loiter => 5,
        FlightMode::Brake => 17,
        FlightMode::Follow => 6,
        _ => 0,
    }
}

pub(super) const fn from_custom_mode(custom_mode: u32) -> Option<FlightMode> {
    match custom_mode {
        0 => Some(FlightMode::Manual),
        1 => Some(FlightMode::Acro),
        10 => Some(FlightMode::Auto),
        11 => Some(FlightMode::Rtl),
        15 => Some(FlightMode::Guided),
        12 => Some(FlightMode::SmartRtl),
        5 => Some(FlightMode::Loiter),
        17 => Some(FlightMode::Brake),
        6 => Some(FlightMode::Follow),
        _ => None,
    }
}
