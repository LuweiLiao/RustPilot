//! ArduPilot `AP_HAL::Device::DeviceId` 24-bit 传感器硬件标识（HWID / DEVID）编解码工具。
//!
//! 位域与官方 `libraries/AP_HAL/Device.h`、`Tools/scripts/decode_devid.py` 及 Mission Planner 严格一致：
//! - `bits  0..=2`：`bus_type`（`1=I2C`, `2=SPI`, `3=UAVCAN/DroneCAN`, `4=SITL`, `5=SERIAL`）
//! - `bits  3..=7`：`bus`（物理总线编号 `0..=31`）
//! - `bits 8..=15`：`address`（I2C 7-bit 地址或 SPI 片选/实例序号 `0..=255`）
//! - `bits 16..=23`：`devtype`（ArduPilot 官方驱动芯片类型枚举，如 `0x34=ICM42688`, `0x11=RM3100`, `0x0B=MS5611`）

pub const BUS_TYPE_UNKNOWN: u8 = 0;
pub const BUS_TYPE_I2C: u8 = 1;
pub const BUS_TYPE_SPI: u8 = 2;
pub const BUS_TYPE_UAVCAN: u8 = 3;
pub const BUS_TYPE_SITL: u8 = 4;
pub const BUS_TYPE_SERIAL: u8 = 5;

/// ArduPilot 官方 `APJ_BOARD_ID`（`Tools/AP_Bootloader/board_types.txt`）
pub const AP_HW_CUAV_X7_PRO: u16 = 1010;

/// ArduPilot 官方 IMU `DEVTYPE_INS_*`（`AP_InertialSensor_Backend.h`）
pub const DEVTYPE_INS_ICM20689: u8 = 0x28;
pub const DEVTYPE_INS_ICM42688: u8 = 0x34;

/// ArduPilot 官方罗盘 `DEVTYPE_*`（`AP_Compass_Backend.h`）
pub const DEVTYPE_IST8310: u8 = 0x0A;
pub const DEVTYPE_QMC5883L: u8 = 0x0D;
pub const DEVTYPE_RM3100: u8 = 0x11;

/// ArduPilot 官方气压计 `DEVTYPE_BARO_*`（`AP_Baro_Backend.h`）
pub const DEVTYPE_BARO_MS5611: u8 = 0x0B;

/// 组装 24-bit ArduPilot `DeviceId`（精确落在 IEEE-754 `f32` 无损整数范围内 `0..=16_777_215`）
#[inline]
pub const fn make_devid(bus_type: u8, bus: u8, address: u8, devtype: u8) -> u32 {
    ((bus_type as u32) & 0x07)
        | (((bus as u32) & 0x1F) << 3)
        | ((address as u32) << 8)
        | ((devtype as u32) << 16)
}

/// 拆解 24-bit ArduPilot `DeviceId` 为 `(bus_type, bus, address, devtype)`
#[inline]
pub const fn decode_devid(id: u32) -> (u8, u8, u8, u8) {
    (
        (id & 0x07) as u8,
        ((id >> 3) & 0x1F) as u8,
        ((id >> 8) & 0xFF) as u8,
        ((id >> 16) & 0xFF) as u8,
    )
}
