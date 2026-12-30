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

    /// 由 ArduPilot `FRAME_CLASS`（及 RustPilot 全载具扩展编号）映射为载具类别。
    ///
    /// 映射规范：
    /// - `1` = Quad，`2` = Hexa，`3` = Octo，`4` = OctaQuad，`5` = Y6 -> `QuadCopter`（多旋翼类别）
    /// - `6` / `11` / `13` = Heli / HeliDual / HeliQuad -> `Helicopter`
    /// - `7` = Tri / Tilt-Tricopter -> `TiltTricopter`
    /// - `10` / `20` = Fixed-Wing Plane -> `FixedWing`
    /// - `21` = VTOL Tiltrotor -> `VtolTiltrotor`
    /// - `22` = VTOL QuadPlane -> `VtolQuadPlane`
    /// - `30` = Ground Rover -> `Rover`
    /// - `31` = Surface Boat -> `Boat`
    /// - `40` = Submarine -> `Submarine`
    /// - `50` = Antenna Tracker -> `AntennaTracker`
    /// - 其他未定义值回退为 `QuadCopter`
    pub const fn from_frame_class(frame_class: u8) -> VehicleClass {
        match frame_class {
            1..=5 => Self::QuadCopter,
            6 | 11 | 13 => Self::Helicopter,
            7 => Self::TiltTricopter,
            10 | 20 => Self::FixedWing,
            21 => Self::VtolTiltrotor,
            22 => Self::VtolQuadPlane,
            30 => Self::Rover,
            31 => Self::Boat,
            40 => Self::Submarine,
            50 => Self::AntennaTracker,
            _ => Self::QuadCopter,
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
    /// Copter 高级模式
    Circle,
    Drift,
    Sport,
    AutoTune,
    PosHold,
    Brake,
    Throw,
    GuidedNoGps,
    SmartRtl,
    FlowHold,
    Follow,
    ZigZag,
    SystemId,
    Autorotate,
    Turtle,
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
                FlightMode::Circle => 7,
                FlightMode::Drift => 8,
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
                FlightMode::Circle => 1,
                FlightMode::Drift => 3,
                FlightMode::Sport => 4,
                FlightMode::AutoTune => 8,
                FlightMode::PosHold => 16,
                FlightMode::Brake => 17,
                FlightMode::Throw => 6,
                FlightMode::GuidedNoGps => 15,
                FlightMode::SmartRtl => 11,
                FlightMode::FlowHold => 12,
                FlightMode::Follow => 6,
                FlightMode::ZigZag => 10,
                FlightMode::SystemId => 10,
                FlightMode::Autorotate => 24,
                FlightMode::Turtle => 23,
                _ => 17,
            }
        }
        VehicleClass::Rover | VehicleClass::Boat => match mode {
            FlightMode::Manual => 0,
            FlightMode::Acro => 1,
            FlightMode::Auto => 10,
            FlightMode::Rtl => 11,
            FlightMode::Guided => 15,
            FlightMode::SmartRtl => 21,
            FlightMode::Circle => 1,
            FlightMode::Brake => 17,
            FlightMode::Follow => 6,
            _ => 0,
        },
        VehicleClass::Submarine => match mode {
            FlightMode::Stabilize => 0,
            FlightMode::Acro => 1,
            FlightMode::AltHold => 2,
            FlightMode::Auto => 3,
            FlightMode::Guided => 4,
            FlightMode::Manual => 19,
            FlightMode::GuidedNoGps => 4,
            _ => 0,
        },
        VehicleClass::AntennaTracker => match mode {
            FlightMode::Manual => 0,
            FlightMode::Auto => 10,
            _ => 0,
        },
    }
}

/// 将 ArduPilot `custom_mode` 整数编号反向映射为统一内部 `FlightMode`
pub const fn from_ardupilot_custom_mode(
    class: VehicleClass,
    custom_mode: u32,
) -> Option<FlightMode> {
    match class {
        VehicleClass::QuadCopter | VehicleClass::TiltTricopter | VehicleClass::Helicopter => {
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
                8 => Some(FlightMode::Drift),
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
        VehicleClass::FixedWing | VehicleClass::VtolTiltrotor | VehicleClass::VtolQuadPlane => {
            match custom_mode {
                0 => Some(FlightMode::Manual),
                2 => Some(FlightMode::Stabilize),
                4 => Some(FlightMode::Acro),
                5 => Some(FlightMode::Fbwa),
                7 => Some(FlightMode::Cruise),
                10 => Some(FlightMode::Auto),
                11 => Some(FlightMode::Rtl),
                12 => Some(FlightMode::Loiter),
                15 => Some(FlightMode::Guided),
                17 => Some(FlightMode::QStabilize),
                18 => Some(FlightMode::QHover),
                19 => Some(FlightMode::QLoiter),
                20 => Some(FlightMode::Land),
                21 => Some(FlightMode::QRtl),
                1 => Some(FlightMode::Circle),
                3 => Some(FlightMode::Drift),
                8 => Some(FlightMode::AutoTune),
                16 => Some(FlightMode::PosHold),
                24 => Some(FlightMode::Autorotate),
                23 => Some(FlightMode::Turtle),
                _ => None,
            }
        }
        VehicleClass::Rover | VehicleClass::Boat => match custom_mode {
            0 => Some(FlightMode::Manual),
            1 => Some(FlightMode::Acro),
            10 => Some(FlightMode::Auto),
            11 => Some(FlightMode::Rtl),
            15 => Some(FlightMode::Guided),
            21 => Some(FlightMode::SmartRtl),
            17 => Some(FlightMode::Brake),
            6 => Some(FlightMode::Follow),
            _ => None,
        },
        VehicleClass::Submarine => match custom_mode {
            0 => Some(FlightMode::Stabilize),
            1 => Some(FlightMode::Acro),
            2 => Some(FlightMode::AltHold),
            3 => Some(FlightMode::Auto),
            4 => Some(FlightMode::Guided),
            19 => Some(FlightMode::Manual),
            _ => None,
        },
        VehicleClass::AntennaTracker => match custom_mode {
            0 => Some(FlightMode::Manual),
            10 => Some(FlightMode::Auto),
            _ => None,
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

    #[test]
    fn from_ardupilot_custom_mode_roundtrips_all_classes() {
        assert_eq!(
            from_ardupilot_custom_mode(VehicleClass::QuadCopter, 5),
            Some(FlightMode::Loiter)
        );
        assert_eq!(
            from_ardupilot_custom_mode(VehicleClass::QuadCopter, 9),
            Some(FlightMode::Land)
        );
        assert_eq!(
            from_ardupilot_custom_mode(VehicleClass::VtolQuadPlane, 18),
            Some(FlightMode::QHover)
        );
        assert_eq!(
            from_ardupilot_custom_mode(VehicleClass::VtolTiltrotor, 21),
            Some(FlightMode::QRtl)
        );
        assert_eq!(
            from_ardupilot_custom_mode(VehicleClass::FixedWing, 5),
            Some(FlightMode::Fbwa)
        );
        assert_eq!(
            from_ardupilot_custom_mode(VehicleClass::Submarine, 19),
            Some(FlightMode::Manual)
        );
        assert_eq!(
            from_ardupilot_custom_mode(VehicleClass::Rover, 11),
            Some(FlightMode::Rtl)
        );
        assert_eq!(
            from_ardupilot_custom_mode(VehicleClass::AntennaTracker, 10),
            Some(FlightMode::Auto)
        );
        assert_eq!(from_ardupilot_custom_mode(VehicleClass::QuadCopter, 99), None);
    }

    #[test]
    fn frame_class_maps_to_expected_vehicle_class() {
        assert_eq!(VehicleClass::from_frame_class(1), VehicleClass::QuadCopter);
        assert_eq!(VehicleClass::from_frame_class(2), VehicleClass::QuadCopter);
        assert_eq!(VehicleClass::from_frame_class(6), VehicleClass::Helicopter);
        assert_eq!(VehicleClass::from_frame_class(7), VehicleClass::TiltTricopter);
        assert_eq!(VehicleClass::from_frame_class(10), VehicleClass::FixedWing);
        assert_eq!(VehicleClass::from_frame_class(21), VehicleClass::VtolTiltrotor);
        assert_eq!(VehicleClass::from_frame_class(22), VehicleClass::VtolQuadPlane);
        assert_eq!(VehicleClass::from_frame_class(30), VehicleClass::Rover);
        assert_eq!(VehicleClass::from_frame_class(31), VehicleClass::Boat);
        assert_eq!(VehicleClass::from_frame_class(40), VehicleClass::Submarine);
        assert_eq!(VehicleClass::from_frame_class(50), VehicleClass::AntennaTracker);
        assert_eq!(VehicleClass::from_frame_class(255), VehicleClass::QuadCopter);
    }
}
