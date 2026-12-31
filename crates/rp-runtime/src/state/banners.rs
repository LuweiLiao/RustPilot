//! Pre-arm bits and the human readable texts derived from vehicle state.

use rp_estimator::AccelFace;
use rp_vehicles::FlightMode;

pub const PREARM_BIT_ATTITUDE: u8 = 1 << 0;
pub const PREARM_BIT_BATTERY: u8 = 1 << 1;
pub const PREARM_BIT_RC_FAILSAFE: u8 = 1 << 2;
pub const PREARM_BIT_THROTTLE: u8 = 1 << 3;
pub const PREARM_BIT_SAFETY: u8 = 1 << 4;
pub const PREARM_BIT_ESTOP: u8 = 1 << 5;

pub const fn prearm_reason_text(mask: u8) -> &'static str {
    if (mask & PREARM_BIT_SAFETY) != 0 {
        "PreArm: Hardware safety switch"
    } else if (mask & PREARM_BIT_ESTOP) != 0 {
        "PreArm: Emergency stop active"
    } else if (mask & PREARM_BIT_ATTITUDE) != 0 {
        "PreArm: AHRS not healthy"
    } else if (mask & PREARM_BIT_RC_FAILSAFE) != 0 {
        "PreArm: RC not found"
    } else if (mask & PREARM_BIT_THROTTLE) != 0 {
        "PreArm: Throttle not low"
    } else if (mask & PREARM_BIT_BATTERY) != 0 {
        "PreArm: Battery 1 below minimum arming voltage"
    } else {
        "PreArm: Check failed"
    }
}

pub const fn flight_mode_short_name(mode: FlightMode) -> &'static str {
    match mode {
        FlightMode::Manual => "MANUAL",
        FlightMode::Acro => "ACRO",
        FlightMode::Stabilize => "STABILIZE",
        FlightMode::AltHold => "ALTHOLD",
        FlightMode::Loiter => "LOITER",
        FlightMode::Guided => "GUIDED",
        FlightMode::Auto => "AUTO",
        FlightMode::Rtl => "RTL",
        FlightMode::Land => "LAND",
        FlightMode::Fbwa => "FBWA",
        FlightMode::Cruise => "CRUISE",
        FlightMode::QStabilize => "QSTAB",
        FlightMode::QHover => "QHOVER",
        FlightMode::QLoiter => "QLOITER",
        FlightMode::QRtl => "QRTL",
        FlightMode::Circle => "CIRCLE",
        FlightMode::Drift => "DRIFT",
        FlightMode::Sport => "SPORT",
        FlightMode::AutoTune => "AUTOTUNE",
        FlightMode::PosHold => "POSHOLD",
        FlightMode::Brake => "BRAKE",
        FlightMode::Throw => "THROW",
        FlightMode::GuidedNoGps => "GUIDED_NOGPS",
        FlightMode::SmartRtl => "SMART_RTL",
        FlightMode::FlowHold => "FLOWHOLD",
        FlightMode::Follow => "FOLLOW",
        FlightMode::ZigZag => "ZIGZAG",
        FlightMode::SystemId => "SYSTEMID",
        FlightMode::Autorotate => "AUTOROTATE",
        FlightMode::Turtle => "TURTLE",
    }
}

pub const fn mode_change_banner(mode: FlightMode) -> &'static str {
    match mode {
        FlightMode::Manual => "Flight mode: MANUAL",
        FlightMode::Acro => "Flight mode: ACRO",
        FlightMode::Stabilize => "Flight mode: STABILIZE",
        FlightMode::AltHold => "Flight mode: ALTHOLD",
        FlightMode::Loiter => "Flight mode: LOITER",
        FlightMode::Guided => "Flight mode: GUIDED",
        FlightMode::Auto => "Flight mode: AUTO",
        FlightMode::Rtl => "Flight mode: RTL",
        FlightMode::Land => "Flight mode: LAND",
        FlightMode::Fbwa => "Flight mode: FBWA",
        FlightMode::Cruise => "Flight mode: CRUISE",
        FlightMode::QStabilize => "Flight mode: QSTABILIZE",
        FlightMode::QHover => "Flight mode: QHOVER",
        FlightMode::QLoiter => "Flight mode: QLOITER",
        FlightMode::QRtl => "Flight mode: QRTL",
        FlightMode::Circle => "Flight mode: CIRCLE",
        FlightMode::Drift => "Flight mode: DRIFT",
        FlightMode::Sport => "Flight mode: SPORT",
        FlightMode::AutoTune => "Flight mode: AUTOTUNE",
        FlightMode::PosHold => "Flight mode: POSHOLD",
        FlightMode::Brake => "Flight mode: BRAKE",
        FlightMode::Throw => "Flight mode: THROW",
        FlightMode::GuidedNoGps => "Flight mode: GUIDED_NOGPS",
        FlightMode::SmartRtl => "Flight mode: SMART_RTL",
        FlightMode::FlowHold => "Flight mode: FLOWHOLD",
        FlightMode::Follow => "Flight mode: FOLLOW",
        FlightMode::ZigZag => "Flight mode: ZIGZAG",
        FlightMode::SystemId => "Flight mode: SYSTEMID",
        FlightMode::Autorotate => "Flight mode: AUTOROTATE",
        FlightMode::Turtle => "Flight mode: TURTLE",
    }
}

pub const fn frame_class_banner(frame_class: u8) -> &'static str {
    rp_ap_compat::telemetry::frame_class_banner(frame_class)
}

pub const fn face_prompt_text(face: AccelFace) -> &'static str {
    match face {
        AccelFace::Level => "Place vehicle LEVEL and press any key",
        AccelFace::Left => "Place vehicle on its LEFT side and press any key",
        AccelFace::Right => "Place vehicle on its RIGHT side and press any key",
        AccelFace::NoseDown => "Place vehicle NOSE DOWN and press any key",
        AccelFace::NoseUp => "Place vehicle NOSE UP and press any key",
        AccelFace::Back => "Place vehicle on its BACK and press any key",
    }
}

pub const fn heartbeat_sys_state(armed: bool, prearm_ok: bool, cal_active: bool) -> u8 {
    rp_ap_compat::telemetry::heartbeat_sys_state(armed, prearm_ok, cal_active)
}
