#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 全机型装配清单与 ArduPilot `MAV_TYPE` / `custom_mode` 精确映射表。
//!
//! 覆盖：Copter / Tilt-Tricopter / Heli / Plane / VTOL(QuadPlane/Tiltrotor/Tailsitter) /
//! Rover / Boat / Sub / AntennaTracker。
//!
//! 本文件只做对外导出与薄委托，各机型数据见 `vehicles/`。

mod flight_mode;
mod vehicle_class;
mod vehicles;

#[cfg(test)]
mod tests;

pub use flight_mode::FlightMode;
pub use vehicle_class::{VehicleClass, VehicleDescriptor};

/// 将统一内部模式映射为对应机型的 ArduPilot `custom_mode` 整数编号
pub const fn to_ardupilot_custom_mode(class: VehicleClass, mode: FlightMode) -> u32 {
    vehicles::to_custom_mode(class, mode)
}

/// 将 ArduPilot `custom_mode` 整数编号反向映射为统一内部 `FlightMode`
pub const fn from_ardupilot_custom_mode(
    class: VehicleClass,
    custom_mode: u32,
) -> Option<FlightMode> {
    vehicles::from_custom_mode(class, custom_mode)
}

/// 载具类别对应的 MAVLink `MAV_TYPE`，等同于 [`VehicleClass::mav_type`]
pub const fn mav_type(class: VehicleClass) -> u8 {
    class.mav_type()
}

/// 由 `FRAME_CLASS` 得到载具类别，等同于 [`VehicleClass::from_frame_class`]
pub const fn vehicle_class_from_frame_class(frame_class: u8) -> VehicleClass {
    VehicleClass::from_frame_class(frame_class)
}
