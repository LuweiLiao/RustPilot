//! 载具类别枚举、能力判断与机型描述结构。

use crate::{vehicles, FlightMode};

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

/// 单个载具类别的静态元数据
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct VehicleDescriptor {
    pub class: VehicleClass,
    /// MAVLink `MAV_TYPE` 枚举值
    pub mav_type: u8,
    /// 上电默认模式
    pub default_mode: FlightMode,
    /// 能否靠旋翼升力悬停
    pub can_hover: bool,
    /// 能否靠机翼升力飞行
    pub wing_borne: bool,
    /// 是否为空中载具
    pub airborne: bool,
}

impl VehicleClass {
    /// 本类别的静态元数据
    pub const fn descriptor(self) -> VehicleDescriptor {
        vehicles::descriptor(self)
    }

    /// 对齐 MAVLink `MAV_TYPE` 枚举值，确保 Mission Planner / QGC 原生识别
    pub const fn mav_type(self) -> u8 {
        self.descriptor().mav_type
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
        vehicles::from_frame_class(frame_class)
    }

    /// 是否为多旋翼（不含直升机与 VTOL）
    pub const fn is_multicopter(self) -> bool {
        matches!(self, Self::QuadCopter | Self::TiltTricopter)
    }

    /// 是否为纯固定翼（不含 VTOL）
    pub const fn is_fixed_wing(self) -> bool {
        matches!(self, Self::FixedWing)
    }

    /// 是否为既能悬停又能机翼飞行的 VTOL
    pub const fn is_vtol(self) -> bool {
        let d = self.descriptor();
        d.can_hover && d.wing_borne
    }

    /// 是否为空中载具
    pub const fn is_airborne(self) -> bool {
        self.descriptor().airborne
    }
}
