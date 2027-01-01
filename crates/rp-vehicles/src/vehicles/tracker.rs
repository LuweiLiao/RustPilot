//! 天线跟踪器：机型描述、`FRAME_CLASS` 映射与 Tracker `custom_mode` 表。

use crate::{FlightMode, VehicleClass, VehicleDescriptor};

pub(super) const ANTENNA_TRACKER: VehicleDescriptor = VehicleDescriptor {
    class: VehicleClass::AntennaTracker,
    mav_type: 5, // MAV_TYPE_ANTENNA_TRACKER
    default_mode: FlightMode::Auto,
    can_hover: false,
    wing_borne: false,
    airborne: false,
};

pub(super) const fn from_frame_class(frame_class: u8) -> Option<VehicleClass> {
    match frame_class {
        50 => Some(VehicleClass::AntennaTracker),
        _ => None,
    }
}

pub(super) const fn to_custom_mode(mode: FlightMode) -> u32 {
    match mode {
        FlightMode::Manual => 0,
        FlightMode::Auto => 10,
        FlightMode::PosHold => 16,
        _ => 0,
    }
}

pub(super) const fn from_custom_mode(custom_mode: u32) -> Option<FlightMode> {
    match custom_mode {
        0 => Some(FlightMode::Manual),
        10 => Some(FlightMode::Auto),
        16 => Some(FlightMode::PosHold),
        _ => None,
    }
}
