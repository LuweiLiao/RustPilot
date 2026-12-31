//! Isentek IST8310 I2C 三轴磁力计编解码（`0x0E`, `WHO_AM_I = 0x10`, `0.3 μT/LSB`）。

use crate::{RegInit, SensorRotation};

/// 默认 7-bit I2C 从地址（CAD1=0, CAD0=1）
pub const I2C_ADDR: u8 = 0x0E;
pub const WHO_AM_I_EXPECTED: u8 = 0x10;

pub const REG_WAI: u8 = 0x00;
pub const REG_STAT1: u8 = 0x02;
pub const REG_DATAXL: u8 = 0x03;
pub const REG_STAT2: u8 = 0x09;
pub const REG_CNTL1: u8 = 0x0A;
pub const REG_CNTL2: u8 = 0x0B;
pub const REG_STR: u8 = 0x0C;
pub const REG_AVGCNTL: u8 = 0x41;
pub const REG_PDCNTL: u8 = 0x42;

pub const STAT1_DRDY: u8 = 0x01;
pub const CNTL1_MODE_SINGLE: u8 = 0x01;
pub const CNTL2_SRST: u8 = 0x01;
/// X/Z 与 Y 轴 16× 硬件平均（ArduPilot 标准配置）
pub const AVGCNTL_Y16_XZ16: u8 = 0x24;
/// 正常脉冲持续时间（数据手册必配）
pub const PDCNTL_PULSE_NORMAL: u8 = 0xC0;

/// 灵敏度：`0.3 μT / LSB`（`3.0 mGauss / LSB`）
pub const SCALE_UT_PER_LSB: f32 = 0.3;
pub const UT_TO_MGAUSS: f32 = 10.0;

/// 标准初始化寄存器序列（软复位 -> 16× 平均 -> 脉冲控制 -> 触发首次测量）
pub const INIT_SEQ: &[RegInit] = &[
    RegInit::new(REG_CNTL2, CNTL2_SRST, 50),
    RegInit::new(REG_AVGCNTL, AVGCNTL_Y16_XZ16, 0),
    RegInit::new(REG_PDCNTL, PDCNTL_PULSE_NORMAL, 0),
    RegInit::new(REG_CNTL1, CNTL1_MODE_SINGLE, 10),
];

/// 解析从 `REG_DATAXL (0x03)` 起的 6 字节小端原始数据 -> 机体 FRD 坐标系微特斯拉（μT）
pub fn parse_raw_6_ut(raw6: &[u8; 6], rotation: SensorRotation) -> [f32; 3] {
    let mx = i16::from_le_bytes([raw6[0], raw6[1]]);
    let my = i16::from_le_bytes([raw6[2], raw6[3]]);
    let mz = i16::from_le_bytes([raw6[4], raw6[5]]);
    // IST8310 silicon axes are left-handed. Flip Z before board rotation.
    let v = [
        (mx as f32) * SCALE_UT_PER_LSB,
        (my as f32) * SCALE_UT_PER_LSB,
        -(mz as f32) * SCALE_UT_PER_LSB,
    ];
    rotation.apply(v)
}

/// 解析 6 字节原始数据 -> 机体 FRD 坐标系毫高斯（mGauss，1 μT = 10 mGauss）
#[inline]
pub fn parse_raw_6_mgauss(raw6: &[u8; 6], rotation: SensorRotation) -> [f32; 3] {
    let ut = parse_raw_6_ut(raw6, rotation);
    [
        ut[0] * UT_TO_MGAUSS,
        ut[1] * UT_TO_MGAUSS,
        ut[2] * UT_TO_MGAUSS,
    ]
}

#[cfg(test)]
mod tests {
    use crate::mag::ist8310;
    use crate::SensorRotation;

    #[test]
    fn ist8310_parses_le_bytes_with_0_3_ut_scale_and_rotation() {
        // mx = +100 (+30 uT), my = -50 (-15 uT), mz = +200 (+60 uT)
        let mut raw6 = [0u8; 6];
        raw6[0..2].copy_from_slice(&100i16.to_le_bytes());
        raw6[2..4].copy_from_slice(&(-50i16).to_le_bytes());
        raw6[4..6].copy_from_slice(&200i16.to_le_bytes());

        let ut = ist8310::parse_raw_6_ut(&raw6, SensorRotation::None);
        assert!((ut[0] - 30.0).abs() < 1e-4);
        assert!((ut[1] - (-15.0)).abs() < 1e-4);
        assert!((ut[2] - (-60.0)).abs() < 1e-4);

        // Yaw90: (x, y, z) -> (-y, x, z) = (+15, +30, +60) uT -> (+150, +300, +600) mGauss
        let mg = ist8310::parse_raw_6_mgauss(&raw6, SensorRotation::Yaw90);
        assert!((mg[0] - 150.0).abs() < 1e-3);
        assert!((mg[1] - 300.0).abs() < 1e-3);
        assert!((mg[2] - (-600.0)).abs() < 1e-3);
        assert_eq!(ist8310::I2C_ADDR, 0x0E);
        let rotated = ist8310::parse_raw_6_ut(&raw6, SensorRotation::Roll180Yaw90);
        assert!((rotated[0] - (-15.0)).abs() < 1e-4);
        assert!((rotated[1] - 30.0).abs() < 1e-4);
        assert!((rotated[2] - 60.0).abs() < 1e-4);
        assert_eq!(ist8310::WHO_AM_I_EXPECTED, 0x10);
        assert!(!ist8310::INIT_SEQ.is_empty());
    }
}
