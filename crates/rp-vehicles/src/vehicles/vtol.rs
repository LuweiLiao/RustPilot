//! VTOL：机型描述、`FRAME_CLASS` 映射与 QuadPlane Q 系列 `custom_mode` 表。

use crate::{FlightMode, VehicleClass, VehicleDescriptor};

pub(super) const VTOL_TILTROTOR: VehicleDescriptor = VehicleDescriptor {
    class: VehicleClass::VtolTiltrotor,
    mav_type: 21, // MAV_TYPE_VTOL_TILTROTOR
    default_mode: FlightMode::Manual,
    can_hover: true,
    wing_borne: true,
    airborne: true,
};

pub(super) const VTOL_QUAD_PLANE: VehicleDescriptor = VehicleDescriptor {
    class: VehicleClass::VtolQuadPlane,
    mav_type: 22, // MAV_TYPE_VTOL_FIXEDROTOR
    default_mode: FlightMode::Manual,
    can_hover: true,
    wing_borne: true,
    airborne: true,
};

pub(super) const fn from_frame_class(frame_class: u8) -> Option<VehicleClass> {
    match frame_class {
        21 => Some(VehicleClass::VtolTiltrotor),
        22 => Some(VehicleClass::VtolQuadPlane),
        _ => None,
    }
}

/// QuadPlane 专有模式的编号；其余模式走固定翼表。
pub(super) const fn q_mode_number(mode: FlightMode) -> Option<u32> {
    match mode {
        FlightMode::QStabilize => Some(17),
        FlightMode::QHover => Some(18),
        FlightMode::QLoiter => Some(19),
        FlightMode::Land => Some(20), // QLAND
        FlightMode::QRtl => Some(21),
        _ => None,
    }
}

pub(super) const fn q_mode_from_number(custom_mode: u32) -> Option<FlightMode> {
    match custom_mode {
        17 => Some(FlightMode::QStabilize),
        18 => Some(FlightMode::QHover),
        19 => Some(FlightMode::QLoiter),
        20 => Some(FlightMode::Land),
        21 => Some(FlightMode::QRtl),
        _ => None,
    }
}
