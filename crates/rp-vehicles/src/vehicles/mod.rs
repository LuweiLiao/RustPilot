//! 按 `VehicleClass` 将查询路由到对应的机型模块。

mod fixed_wing;
mod helicopter;
mod multicopter;
mod rover;
mod submarine;
mod tracker;
mod vtol;

use crate::{FlightMode, VehicleClass, VehicleDescriptor};

pub(crate) const fn descriptor(class: VehicleClass) -> VehicleDescriptor {
    match class {
        VehicleClass::QuadCopter => multicopter::QUAD_COPTER,
        VehicleClass::TiltTricopter => multicopter::TILT_TRICOPTER,
        VehicleClass::Helicopter => helicopter::HELICOPTER,
        VehicleClass::FixedWing => fixed_wing::FIXED_WING,
        VehicleClass::VtolTiltrotor => vtol::VTOL_TILTROTOR,
        VehicleClass::VtolQuadPlane => vtol::VTOL_QUAD_PLANE,
        VehicleClass::Rover => rover::ROVER,
        VehicleClass::Boat => rover::BOAT,
        VehicleClass::Submarine => submarine::SUBMARINE,
        VehicleClass::AntennaTracker => tracker::ANTENNA_TRACKER,
    }
}

pub(crate) const fn to_custom_mode(class: VehicleClass, mode: FlightMode) -> u32 {
    match class {
        VehicleClass::QuadCopter | VehicleClass::TiltTricopter => multicopter::to_custom_mode(mode),
        VehicleClass::Helicopter => helicopter::to_custom_mode(mode),
        VehicleClass::FixedWing | VehicleClass::VtolTiltrotor | VehicleClass::VtolQuadPlane => {
            fixed_wing::to_custom_mode(mode)
        }
        VehicleClass::Rover | VehicleClass::Boat => rover::to_custom_mode(mode),
        VehicleClass::Submarine => submarine::to_custom_mode(mode),
        VehicleClass::AntennaTracker => tracker::to_custom_mode(mode),
    }
}

pub(crate) const fn from_custom_mode(class: VehicleClass, custom_mode: u32) -> Option<FlightMode> {
    match class {
        VehicleClass::QuadCopter | VehicleClass::TiltTricopter => {
            multicopter::from_custom_mode(custom_mode)
        }
        VehicleClass::Helicopter => helicopter::from_custom_mode(custom_mode),
        VehicleClass::FixedWing | VehicleClass::VtolTiltrotor | VehicleClass::VtolQuadPlane => {
            fixed_wing::from_custom_mode(custom_mode)
        }
        VehicleClass::Rover | VehicleClass::Boat => rover::from_custom_mode(custom_mode),
        VehicleClass::Submarine => submarine::from_custom_mode(custom_mode),
        VehicleClass::AntennaTracker => tracker::from_custom_mode(custom_mode),
    }
}

/// 依次询问各机型模块，无人认领时回退为 `QuadCopter`。
pub(crate) const fn from_frame_class(frame_class: u8) -> VehicleClass {
    if let Some(class) = multicopter::from_frame_class(frame_class) {
        class
    } else if let Some(class) = helicopter::from_frame_class(frame_class) {
        class
    } else if let Some(class) = fixed_wing::from_frame_class(frame_class) {
        class
    } else if let Some(class) = vtol::from_frame_class(frame_class) {
        class
    } else if let Some(class) = rover::from_frame_class(frame_class) {
        class
    } else if let Some(class) = submarine::from_frame_class(frame_class) {
        class
    } else if let Some(class) = tracker::from_frame_class(frame_class) {
        class
    } else {
        VehicleClass::QuadCopter
    }
}
