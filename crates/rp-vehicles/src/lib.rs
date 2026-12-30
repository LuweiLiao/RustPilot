#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 全机型装配清单与 ArduPilot `MAV_TYPE` / `custom_mode` 精确映射表。
//!
//! 覆盖：Copter / Tilt-Tricopter / Heli / Plane / VTOL(QuadPlane/Tiltrotor/Tailsitter) /
//! Rover / Boat / Sub / AntennaTracker。

/// 支持的全载具类别
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VehicleClass {
    QuadCopter,
    TiltTricopter,
    Helicopter,
    FixedWing,
    VtolTiltrotor,
    VtolQuadPlane,
    Rover,
    Boat,
    Submarine,
    AntennaTracker,
}

impl VehicleClass {
    /// 对齐 MAVLink `MAV_TYPE` 枚举值，确保 Mission Planner / QGC 原生识别
    pub const fn mav_type(self) -> u8 {
        match self {
            Self::QuadCopter => 2,      // MAV_TYPE_QUADROTOR
            Self::TiltTricopter => 15,  // MAV_TYPE_TRICOPTER
            Self::Helicopter => 4,      // MAV_TYPE_HELICOPTER
            Self::FixedWing => 1,       // MAV_TYPE_FIXED_WING
            Self::VtolTiltrotor => 21,  // MAV_TYPE_VTOL_TILTROTOR
            Self::VtolQuadPlane => 22,  // MAV_TYPE_VTOL_FIXEDROTOR
            Self::Rover => 10,          // MAV_TYPE_GROUND_ROVER
            Self::Boat => 11,           // MAV_TYPE_SURFACE_BOAT
            Self::Submarine => 12,      // MAV_TYPE_SUBMARINE
            Self::AntennaTracker => 5,  // MAV_TYPE_ANTENNA_TRACKER
        }
    }
}

/// 统一内部飞行意图模式（通过映射表对齐各机型 ArduPilot `custom_mode` 编号）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FlightMode {
    Manual,
    Acro,
    Stabilize,
    AltHold,
    Loiter,
    Guided,
    Auto,
    Rtl,
    Land,
    Fbwa,
    Cruise,
    QStabilize,
    QHover,
    QLoiter,
    QRtl,
}

/// 将统一内部模式映射为对应机型的 ArduPilot `custom_mode` 整数编号
pub const fn to_ardupilot_custom_mode(class: VehicleClass, mode: FlightMode) -> u32 {
    match class {
        VehicleClass::QuadCopter | VehicleClass::TiltTricopter | VehicleClass::Helicopter => {
            match mode {
                FlightMode::Stabilize | FlightMode::Manual => 0,
                FlightMode::Acro => 1,
                FlightMode::AltHold => 2,
                FlightMode::Auto => 3,
                FlightMode::Guided => 4,
                FlightMode::Loiter => 5,
                FlightMode::Rtl => 6,
                FlightMode::Land => 9,
                _ => 0,
            }
        }
        VehicleClass::FixedWing | VehicleClass::VtolTiltrotor | VehicleClass::VtolQuadPlane => {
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
                FlightMode::QStabilize => 17,
                FlightMode::QHover => 18,
                FlightMode::QLoiter => 19,
                FlightMode::Land => 20, // QLAND
                FlightMode::QRtl => 21,
                _ => 17,
            }
        }
        VehicleClass::Rover | VehicleClass::Boat => match mode {
            FlightMode::Manual => 0,
            FlightMode::Acro => 1,
            FlightMode::Auto => 10,
            FlightMode::Rtl => 11,
            FlightMode::Guided => 15,
            _ => 0,
        },
        VehicleClass::Submarine => match mode {
            FlightMode::Stabilize => 0,
            FlightMode::Acro => 1,
            FlightMode::AltHold => 2,
            FlightMode::Auto => 3,
            FlightMode::Guided => 4,
            FlightMode::Manual => 19,
            _ => 0,
        },
        VehicleClass::AntennaTracker => match mode {
            FlightMode::Manual => 0,
            FlightMode::Auto => 10,
            _ => 0,
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn custom_mode_numbers_match_ardupilot_spec() {
        assert_eq!(to_ardupilot_custom_mode(VehicleClass::QuadCopter, FlightMode::Loiter), 5);
        assert_eq!(to_ardupilot_custom_mode(VehicleClass::QuadCopter, FlightMode::Rtl), 6);
        assert_eq!(to_ardupilot_custom_mode(VehicleClass::VtolTiltrotor, FlightMode::QHover), 18);
        assert_eq!(to_ardupilot_custom_mode(VehicleClass::VtolTiltrotor, FlightMode::QRtl), 21);
        assert_eq!(to_ardupilot_custom_mode(VehicleClass::FixedWing, FlightMode::Fbwa), 5);
    }
}
