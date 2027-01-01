//! 映射表回归测试：逐机型穷举正向与反向映射。

use super::*;
use FlightMode as M;
use VehicleClass as C;

const ALL_MODES: [FlightMode; 30] = [
    M::Manual,
    M::Acro,
    M::Stabilize,
    M::AltHold,
    M::Loiter,
    M::Guided,
    M::Auto,
    M::Rtl,
    M::Land,
    M::Fbwa,
    M::Cruise,
    M::QStabilize,
    M::QHover,
    M::QLoiter,
    M::QRtl,
    M::Circle,
    M::Drift,
    M::Sport,
    M::AutoTune,
    M::PosHold,
    M::Brake,
    M::Throw,
    M::GuidedNoGps,
    M::SmartRtl,
    M::FlowHold,
    M::Follow,
    M::ZigZag,
    M::SystemId,
    M::Autorotate,
    M::Turtle,
];

const ALL_CLASSES: [VehicleClass; 10] = [
    C::QuadCopter,
    C::TiltTricopter,
    C::Helicopter,
    C::FixedWing,
    C::VtolTiltrotor,
    C::VtolQuadPlane,
    C::Rover,
    C::Boat,
    C::Submarine,
    C::AntennaTracker,
];

const COPTER: &[(u32, FlightMode)] = &[
    (0, M::Stabilize),
    (1, M::Acro),
    (2, M::AltHold),
    (3, M::Auto),
    (4, M::Guided),
    (5, M::Loiter),
    (6, M::Rtl),
    (7, M::Circle),
    (11, M::Drift),
    (9, M::Land),
    (13, M::Sport),
    (15, M::AutoTune),
    (16, M::PosHold),
    (17, M::Brake),
    (18, M::Throw),
    (20, M::GuidedNoGps),
    (21, M::SmartRtl),
    (22, M::FlowHold),
    (23, M::Follow),
    (24, M::ZigZag),
    (25, M::SystemId),
    (26, M::Autorotate),
    (27, M::Turtle),
];

const PLANE: &[(u32, FlightMode)] = &[
    (0, M::Manual),
    (1, M::Circle),
    (2, M::Stabilize),
    (3, M::Drift),
    (4, M::Acro),
    (5, M::Fbwa),
    (6, M::AltHold),
    (7, M::Cruise),
    (8, M::AutoTune),
    (10, M::Auto),
    (11, M::Rtl),
    (12, M::Loiter),
    (15, M::Guided),
    (16, M::PosHold),
    (17, M::QStabilize),
    (18, M::QHover),
    (19, M::QLoiter),
    (20, M::Land),
    (21, M::QRtl),
    (23, M::Turtle),
    (24, M::Autorotate),
];

/// 只有正向映射、反向会落到别的模式上的项
const PLANE_ALIASES: &[(u32, FlightMode)] = &[
    (4, M::Sport),
    (10, M::ZigZag),
    (10, M::SystemId),
    (11, M::SmartRtl),
    (12, M::FlowHold),
    (15, M::GuidedNoGps),
    (17, M::Brake),
];

const ROVER: &[(u32, FlightMode)] = &[
    (0, M::Manual),
    (1, M::Acro),
    (5, M::Loiter),
    (6, M::Follow),
    (10, M::Auto),
    (11, M::Rtl),
    (15, M::Guided),
    (17, M::Brake),
    (12, M::SmartRtl),
];

const SUB: &[(u32, FlightMode)] = &[
    (0, M::Stabilize),
    (1, M::Acro),
    (2, M::AltHold),
    (3, M::Auto),
    (4, M::Guided),
    (7, M::Circle),
    (16, M::PosHold),
    (19, M::Manual),
];

const TRACKER: &[(u32, FlightMode)] = &[(0, M::Manual), (10, M::Auto), (16, M::PosHold)];

fn assert_table(
    class: VehicleClass,
    table: &[(u32, FlightMode)],
    aliases: &[(u32, FlightMode)],
    fallback: u32,
) {
    for custom in 0..=255u32 {
        let expected = table.iter().find(|(n, _)| *n == custom).map(|&(_, m)| m);
        assert_eq!(
            from_ardupilot_custom_mode(class, custom),
            expected,
            "{class:?} custom_mode {custom}"
        );
    }
    assert_eq!(from_ardupilot_custom_mode(class, u32::MAX), None);
    for mode in ALL_MODES {
        let expected = table
            .iter()
            .chain(aliases)
            .find(|(_, m)| *m == mode)
            .map_or(fallback, |&(n, _)| n);
        assert_eq!(
            to_ardupilot_custom_mode(class, mode),
            expected,
            "{class:?} {mode:?}"
        );
    }
}

#[test]
fn multicopter_table() {
    for class in [C::QuadCopter, C::TiltTricopter] {
        assert_table(class, COPTER, &[(0, M::Manual)], 0);
    }
}

#[test]
fn helicopter_table() {
    assert_table(C::Helicopter, COPTER, &[(0, M::Manual)], 0);
}

#[test]
fn fixed_wing_table() {
    assert_table(C::FixedWing, PLANE, PLANE_ALIASES, 17);
}

#[test]
fn vtol_tables() {
    for class in [C::VtolTiltrotor, C::VtolQuadPlane] {
        assert_table(class, PLANE, PLANE_ALIASES, 17);
    }
}

#[test]
fn rover_and_boat_table() {
    for class in [C::Rover, C::Boat] {
        assert_table(class, ROVER, &[(1, M::Circle)], 0);
    }
}

#[test]
fn submarine_table() {
    assert_table(C::Submarine, SUB, &[(4, M::GuidedNoGps)], 0);
}

#[test]
fn antenna_tracker_table() {
    assert_table(C::AntennaTracker, TRACKER, &[], 0);
}

#[test]
fn frame_class_covers_every_value() {
    for frame in 0..=255u8 {
        let expected = match frame {
            6 | 11 | 13 => C::Helicopter,
            7 => C::TiltTricopter,
            10 | 20 => C::FixedWing,
            21 => C::VtolTiltrotor,
            22 => C::VtolQuadPlane,
            30 => C::Rover,
            31 => C::Boat,
            40 => C::Submarine,
            50 => C::AntennaTracker,
            _ => C::QuadCopter,
        };
        assert_eq!(VehicleClass::from_frame_class(frame), expected, "{frame}");
        assert_eq!(vehicle_class_from_frame_class(frame), expected, "{frame}");
    }
}

#[test]
fn descriptors_match_their_class() {
    let mav_types = [2, 15, 4, 1, 21, 22, 10, 11, 12, 5];
    for (class, expected) in ALL_CLASSES.into_iter().zip(mav_types) {
        let descriptor = class.descriptor();
        assert_eq!(descriptor.class, class);
        assert_eq!(descriptor.mav_type, expected);
        assert_eq!(class.mav_type(), expected);
        assert_eq!(mav_type(class), expected);

        let custom = to_ardupilot_custom_mode(class, descriptor.default_mode);
        assert_eq!(
            from_ardupilot_custom_mode(class, custom),
            Some(descriptor.default_mode),
            "{class:?} default mode must roundtrip"
        );
    }
}

#[test]
fn class_predicates() {
    for class in ALL_CLASSES {
        let multicopter = matches!(class, C::QuadCopter | C::TiltTricopter);
        let vtol = matches!(class, C::VtolTiltrotor | C::VtolQuadPlane);
        let grounded = matches!(class, C::Rover | C::Boat | C::Submarine | C::AntennaTracker);
        assert_eq!(class.is_multicopter(), multicopter, "{class:?}");
        assert_eq!(class.is_vtol(), vtol, "{class:?}");
        assert_eq!(class.is_fixed_wing(), class == C::FixedWing, "{class:?}");
        assert_eq!(class.is_airborne(), !grounded, "{class:?}");
    }
}

#[test]
fn flight_mode_predicates() {
    assert!(M::Stabilize.is_manual_throttle());
    assert!(!M::AltHold.is_manual_throttle());
    assert!(M::Loiter.requires_position());
    assert!(M::QRtl.requires_position());
    assert!(!M::Land.requires_position());
    assert!(!M::Manual.requires_attitude());
    assert!(!M::Acro.requires_attitude());
    assert!(M::Stabilize.requires_attitude());
}

// ---- 拆分前的原有测试 ----
#[test]
fn custom_mode_numbers_match_ardupilot_spec() {
    assert_eq!(
        to_ardupilot_custom_mode(VehicleClass::QuadCopter, FlightMode::Loiter),
        5
    );
    assert_eq!(
        to_ardupilot_custom_mode(VehicleClass::QuadCopter, FlightMode::Rtl),
        6
    );
    assert_eq!(
        to_ardupilot_custom_mode(VehicleClass::VtolTiltrotor, FlightMode::QHover),
        18
    );
    assert_eq!(
        to_ardupilot_custom_mode(VehicleClass::VtolTiltrotor, FlightMode::QRtl),
        21
    );
    assert_eq!(
        to_ardupilot_custom_mode(VehicleClass::FixedWing, FlightMode::Fbwa),
        5
    );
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
    assert_eq!(
        from_ardupilot_custom_mode(VehicleClass::QuadCopter, 99),
        None
    );
}

#[test]
fn frame_class_maps_to_expected_vehicle_class() {
    assert_eq!(VehicleClass::from_frame_class(1), VehicleClass::QuadCopter);
    assert_eq!(VehicleClass::from_frame_class(2), VehicleClass::QuadCopter);
    assert_eq!(VehicleClass::from_frame_class(6), VehicleClass::Helicopter);
    assert_eq!(
        VehicleClass::from_frame_class(7),
        VehicleClass::TiltTricopter
    );
    assert_eq!(VehicleClass::from_frame_class(10), VehicleClass::FixedWing);
    assert_eq!(
        VehicleClass::from_frame_class(21),
        VehicleClass::VtolTiltrotor
    );
    assert_eq!(
        VehicleClass::from_frame_class(22),
        VehicleClass::VtolQuadPlane
    );
    assert_eq!(VehicleClass::from_frame_class(30), VehicleClass::Rover);
    assert_eq!(VehicleClass::from_frame_class(31), VehicleClass::Boat);
    assert_eq!(VehicleClass::from_frame_class(40), VehicleClass::Submarine);
    assert_eq!(
        VehicleClass::from_frame_class(50),
        VehicleClass::AntennaTracker
    );
    assert_eq!(
        VehicleClass::from_frame_class(255),
        VehicleClass::QuadCopter
    );
}
