//! QST QMC5883L I2C 三轴磁力计编解码（`0x0D`, 2G / 8G 量程）。

use crate::{RegInit, SensorRotation};

/// 默认 7-bit I2C 从地址
pub const I2C_ADDR: u8 = 0x0D;
pub const CHIP_ID_EXPECTED: u8 = 0xFF;

pub const REG_DATA_X_LSB: u8 = 0x00;
pub const REG_STATUS: u8 = 0x06;
pub const REG_TEMP_LSB: u8 = 0x07;
pub const REG_CONTROL_1: u8 = 0x09;
pub const REG_CONTROL_2: u8 = 0x0A;
pub const REG_SET_RESET: u8 = 0x0B;
pub const REG_CHIP_ID: u8 = 0x0D;

pub const STATUS_DRDY: u8 = 0x01;
pub const STATUS_OVL: u8 = 0x02;
pub const STATUS_DOR: u8 = 0x04;

pub const CONTROL_1_MODE_CONTINUOUS: u8 = 0x01;
pub const CONTROL_1_ODR_100HZ: u8 = 0x08;
pub const CONTROL_1_RNG_2G: u8 = 0x00;
pub const CONTROL_1_RNG_8G: u8 = 0x10;
pub const CONTROL_1_OSR_512: u8 = 0x00;

pub const CONTROL_2_SOFT_RST: u8 = 0x80;
pub const SET_RESET_DEFAULT: u8 = 0x01;

pub const UT_TO_MGAUSS: f32 = 10.0;

/// QMC5883L 满量程挡位
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum Qmc5883lRange {
    /// ±2 Gauss（`12000 LSB/Gauss = 120 LSB/μT`）
    Gauss2,
    /// ±8 Gauss（`3000 LSB/Gauss = 30 LSB/μT`，无人机抗电机磁干扰推荐）
    #[default]
    Gauss8,
}

impl Qmc5883lRange {
    /// 返回 `LSB / μT` 灵敏度
    #[inline(always)]
    pub const fn lsb_per_ut(self) -> f32 {
        match self {
            Self::Gauss2 => 120.0,
            Self::Gauss8 => 30.0,
        }
    }

    #[inline(always)]
    pub const fn control_1_bits(self) -> u8 {
        match self {
            Self::Gauss2 => CONTROL_1_RNG_2G,
            Self::Gauss8 => CONTROL_1_RNG_8G,
        }
    }
}

/// 100 Hz / OSR=512 / ±2G 连续测量初始化序列
pub const INIT_SEQ_2G_100HZ: &[RegInit] = &[
    RegInit::new(REG_CONTROL_2, CONTROL_2_SOFT_RST, 10),
    RegInit::new(REG_SET_RESET, SET_RESET_DEFAULT, 1),
    RegInit::new(
        REG_CONTROL_1,
        CONTROL_1_OSR_512 | CONTROL_1_RNG_2G | CONTROL_1_ODR_100HZ | CONTROL_1_MODE_CONTINUOUS,
        10,
    ),
];

/// 100 Hz / OSR=512 / ±8G 连续测量初始化序列
pub const INIT_SEQ_8G_100HZ: &[RegInit] = &[
    RegInit::new(REG_CONTROL_2, CONTROL_2_SOFT_RST, 10),
    RegInit::new(REG_SET_RESET, SET_RESET_DEFAULT, 1),
    RegInit::new(
        REG_CONTROL_1,
        CONTROL_1_OSR_512 | CONTROL_1_RNG_8G | CONTROL_1_ODR_100HZ | CONTROL_1_MODE_CONTINUOUS,
        10,
    ),
];

/// 解析从 `REG_DATA_X_LSB (0x00)` 起的 6 字节小端数据 -> 机体 FRD 坐标系微特斯拉（μT）
pub fn parse_raw_6_ut(raw6: &[u8; 6], range: Qmc5883lRange, rotation: SensorRotation) -> [f32; 3] {
    let mx = i16::from_le_bytes([raw6[0], raw6[1]]);
    let my = i16::from_le_bytes([raw6[2], raw6[3]]);
    let mz = i16::from_le_bytes([raw6[4], raw6[5]]);
    let inv_gain = 1.0 / range.lsb_per_ut();
    let v = [
        (mx as f32) * inv_gain,
        (my as f32) * inv_gain,
        (mz as f32) * inv_gain,
    ];
    rotation.apply(v)
}

/// 解析 6 字节原始数据 -> 机体 FRD 坐标系毫高斯（mGauss）
#[inline]
pub fn parse_raw_6_mgauss(
    raw6: &[u8; 6],
    range: Qmc5883lRange,
    rotation: SensorRotation,
) -> [f32; 3] {
    let ut = parse_raw_6_ut(raw6, range, rotation);
    [
        ut[0] * UT_TO_MGAUSS,
        ut[1] * UT_TO_MGAUSS,
        ut[2] * UT_TO_MGAUSS,
    ]
}

#[cfg(test)]
mod tests {
    use crate::mag::qmc5883l;
    use crate::SensorRotation;

    #[test]
    fn qmc5883l_parses_2g_and_8g_scales_with_rotation() {
        let mut raw6 = [0u8; 6];
        raw6[0..2].copy_from_slice(&3600i16.to_le_bytes());
        raw6[2..4].copy_from_slice(&(-1200i16).to_le_bytes());
        raw6[4..6].copy_from_slice(&4800i16.to_le_bytes());

        // 2G (120 LSB/uT): (30, -10, 40) uT
        let ut_2g =
            qmc5883l::parse_raw_6_ut(&raw6, qmc5883l::Qmc5883lRange::Gauss2, SensorRotation::None);
        assert!((ut_2g[0] - 30.0).abs() < 1e-4);
        assert!((ut_2g[1] - (-10.0)).abs() < 1e-4);
        assert!((ut_2g[2] - 40.0).abs() < 1e-4);

        // 8G (30 LSB/uT): (120, -40, 160) uT -> Roll180 -> (120, +40, -160) uT
        let ut_8g = qmc5883l::parse_raw_6_ut(
            &raw6,
            qmc5883l::Qmc5883lRange::Gauss8,
            SensorRotation::Roll180,
        );
        assert!((ut_8g[0] - 120.0).abs() < 1e-4);
        assert!((ut_8g[1] - 40.0).abs() < 1e-4);
        assert!((ut_8g[2] - (-160.0)).abs() < 1e-4);
        assert_eq!(qmc5883l::I2C_ADDR, 0x0D);
    }
}
