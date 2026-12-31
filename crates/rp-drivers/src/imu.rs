//! IMU 通用契约：重力常数、驱动 trait 与芯片标识。

use crate::{icm20689, icm42688p};
use rp_bus::ImuSample;
use rp_pal::ImuSpiBus;

/// 标准重力加速度常数（m/s²，ISO 80000-3）
pub const GRAVITY_MSS: f32 = 9.80665;

/// 传感器芯片驱动统一契约
pub trait ImuDriver<B: ImuSpiBus> {
    type Error;

    fn probe(&mut self, bus: &mut B) -> Result<u8, Self::Error>;
    fn configure(&mut self, bus: &mut B, sample_rate_hz: u16) -> Result<(), Self::Error>;
    fn read_sample(&mut self, bus: &mut B) -> Result<ImuSample, Self::Error>;
}

/// 支持的 IMU 芯片标识（与 `board.toml` 的 `driver` 字段严格对齐）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ImuChip {
    Icm42688p,
    Icm20689,
    Bmi088,
    Adis16470,
}

impl ImuChip {
    pub const fn who_am_i_expected(self) -> u8 {
        match self {
            Self::Icm42688p => icm42688p::WHO_AM_I_EXPECTED,
            Self::Icm20689 => icm20689::WHO_AM_I_EXPECTED,
            Self::Bmi088 => 0x0F,
            Self::Adis16470 => 0x40,
        }
    }
}
