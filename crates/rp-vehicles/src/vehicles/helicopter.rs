//! 直升机：机型描述与 `FRAME_CLASS` 映射；`custom_mode` 表沿用 ArduCopter。

use crate::{FlightMode, VehicleClass, VehicleDescriptor};

/// 直升机由 ArduCopter 固件驱动，编号与多旋翼完全一致
pub(super) use super::multicopter::{from_custom_mode, to_custom_mode};

pub(super) const HELICOPTER: VehicleDescriptor = VehicleDescriptor {
    class: VehicleClass::Helicopter,
    mav_type: 4, // MAV_TYPE_HELICOPTER
    default_mode: FlightMode::Stabilize,
    can_hover: true,
    wing_borne: false,
    airborne: true,
};

pub(super) const fn from_frame_class(frame_class: u8) -> Option<VehicleClass> {
    match frame_class {
        6 | 11 | 13 => Some(VehicleClass::Helicopter),
        _ => None,
    }
}
