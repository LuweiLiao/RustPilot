//! PNI RM3100 工业级三轴地磁传感器纯驱动编解码与寄存器定义（`no_std`、零堆分配）。
//!
//! 典型配置（CUAV X7+ SPI1 CS=PF2）：
//! - 周期计数（Cycle Count）：`CCX = CCY = CCZ = 200`（`0x00, 0xC8`）-> 灵敏度 `75 LSB/μT`（`7.5 LSB/mGauss`）
//! - 连续测量模式（CMM = `0x79`：X/Y/Z 全使能 + 全轴完成后置 DRDY + 启动），`TMRC = 0x95`（~75 Hz）
//! - 9 字节结果读取（起始寄存器 `0x24`）：每轴 24-bit 大端二进制补码

use crate::{RegInit, SensorRotation};

// ============================================================================
// 寄存器地址与位掩码（SPI 读操作需置位 bit7 = 0x80）
// ============================================================================

pub const REG_POLL: u8 = 0x00;
pub const REG_CMM: u8 = 0x01;
pub const REG_CCX_MSB: u8 = 0x04;
pub const REG_CCX_LSB: u8 = 0x05;
pub const REG_CCY_MSB: u8 = 0x06;
pub const REG_CCY_LSB: u8 = 0x07;
pub const REG_CCZ_MSB: u8 = 0x08;
pub const REG_CCZ_LSB: u8 = 0x09;
pub const REG_NOS: u8 = 0x0A;
pub const REG_TMRC: u8 = 0x0B;
pub const REG_MX2: u8 = 0x24;
pub const REG_BIST: u8 = 0x33;
pub const REG_STATUS: u8 = 0x34;
pub const REG_HSHAKE: u8 = 0x35;
pub const REG_REVID: u8 = 0x36;

pub const REVID_EXPECTED: u8 = 0x22;
pub const STATUS_DRDY_BIT: u8 = 0x80;

/// 单次轮询 X/Y/Z 三轴
pub const POLL_ALL_AXES: u8 = 0x70;

/// 连续测量模式：CMZ(0x40) | CMY(0x20) | CMX(0x10) | DRDM_ALL(0x08) | START(0x01) = 0x79
pub const CMM_START_ALL_DRDM_ALL: u8 = 0x79;

/// TMRC 连续采样率编码
pub const TMRC_600HZ: u8 = 0x92;
pub const TMRC_300HZ: u8 = 0x93;
pub const TMRC_150HZ: u8 = 0x94;
pub const TMRC_75HZ: u8 = 0x95;
pub const TMRC_37HZ: u8 = 0x96;
pub const TMRC_18HZ: u8 = 0x97;
pub const TMRC_9HZ: u8 = 0x98;

/// 默认周期计数 CC = 200（ArduPilot 与 PNI 手册推荐高精度配置）
pub const DEFAULT_CYCLE_COUNT: u16 = 200;
pub const DEFAULT_CYCLE_COUNT_MSB: u8 = (DEFAULT_CYCLE_COUNT >> 8) as u8;
pub const DEFAULT_CYCLE_COUNT_LSB: u8 = (DEFAULT_CYCLE_COUNT & 0xFF) as u8;

/// CC=200 对应的标准灵敏度（75 LSB/μT，即 1 μT = 10 mGauss）
pub const GAIN_LSB_PER_UT_CC200: f32 = 75.0;
pub const UT_TO_MGAUSS: f32 = 10.0;

/// 标准 CC=200 / 75Hz 连续测量初始化命令表
pub const INIT_SEQ_CC200_75HZ: &[RegInit] = &[
    RegInit::new(REG_CCX_MSB, DEFAULT_CYCLE_COUNT_MSB, 0),
    RegInit::new(REG_CCX_LSB, DEFAULT_CYCLE_COUNT_LSB, 0),
    RegInit::new(REG_CCY_MSB, DEFAULT_CYCLE_COUNT_MSB, 0),
    RegInit::new(REG_CCY_LSB, DEFAULT_CYCLE_COUNT_LSB, 0),
    RegInit::new(REG_CCZ_MSB, DEFAULT_CYCLE_COUNT_MSB, 0),
    RegInit::new(REG_CCZ_LSB, DEFAULT_CYCLE_COUNT_LSB, 0),
    RegInit::new(REG_TMRC, TMRC_75HZ, 0),
    RegInit::new(REG_CMM, CMM_START_ALL_DRDM_ALL, 15),
];

/// 返回给定周期计数对应的灵敏度（LSB / μT，基于 PNI 官方手册表 3-1）
#[inline]
pub fn gain_lsb_per_ut(cycle_count: u16) -> f32 {
    match cycle_count {
        50 => 20.0,
        100 => 38.0,
        200 => GAIN_LSB_PER_UT_CC200,
        cc if cc > 0 => 0.3671 * (cc as f32) + 1.5,
        _ => GAIN_LSB_PER_UT_CC200,
    }
}

/// 将 3 字节大端 24-bit 二进制补码符号扩展为 `i32`
#[inline(always)]
pub const fn sign_extend_24(b2: u8, b1: u8, b0: u8) -> i32 {
    let raw = ((b2 as u32) << 16) | ((b1 as u32) << 8) | (b0 as u32);
    ((raw << 8) as i32) >> 8
}

/// 解析 `REG_MX2 (0x24)` 起的 9 字节原始磁场采样 -> 机体 FRD 坐标系微特斯拉（μT）
pub fn parse_raw_9_ut(raw9: &[u8; 9], cycle_count: u16, rotation: SensorRotation) -> [f32; 3] {
    let mx = sign_extend_24(raw9[0], raw9[1], raw9[2]);
    let my = sign_extend_24(raw9[3], raw9[4], raw9[5]);
    let mz = sign_extend_24(raw9[6], raw9[7], raw9[8]);

    let inv_gain = 1.0 / gain_lsb_per_ut(cycle_count);
    let mag_sensor = [
        (mx as f32) * inv_gain,
        (my as f32) * inv_gain,
        (mz as f32) * inv_gain,
    ];
    rotation.apply(mag_sensor)
}

/// 解析 `REG_MX2 (0x24)` 起的 9 字节原始磁场采样 -> 机体 FRD 坐标系毫高斯（mGauss，1 μT = 10 mGauss）
#[inline]
pub fn parse_raw_9_mgauss(raw9: &[u8; 9], cycle_count: u16, rotation: SensorRotation) -> [f32; 3] {
    let ut = parse_raw_9_ut(raw9, cycle_count, rotation);
    [
        ut[0] * UT_TO_MGAUSS,
        ut[1] * UT_TO_MGAUSS,
        ut[2] * UT_TO_MGAUSS,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pack_i24_be(v: i32) -> [u8; 3] {
        let u = (v as u32) & 0x00FF_FFFF;
        [
            ((u >> 16) & 0xFF) as u8,
            ((u >> 8) & 0xFF) as u8,
            (u & 0xFF) as u8,
        ]
    }

    #[test]
    fn sign_extend_24_handles_boundaries_and_negatives() {
        assert_eq!(sign_extend_24(0x00, 0x00, 0x00), 0);
        assert_eq!(sign_extend_24(0x7F, 0xFF, 0xFF), 8_388_607);
        assert_eq!(sign_extend_24(0x80, 0x00, 0x00), -8_388_608);
        assert_eq!(sign_extend_24(0xFF, 0xFF, 0xFF), -1);
        assert_eq!(sign_extend_24(0xFF, 0xFF, 0xB5), -75);
    }

    #[test]
    fn parse_raw_9_converts_ut_and_mgauss_with_rotation() {
        // CC=200 (75 LSB/uT): mx = +2250 (+30 uT), my = -750 (-10 uT), mz = +3000 (+40 uT)
        let bx = pack_i24_be(2250);
        let by = pack_i24_be(-750);
        let bz = pack_i24_be(3000);
        let raw9 = [
            bx[0], bx[1], bx[2], by[0], by[1], by[2], bz[0], bz[1], bz[2],
        ];

        let ut = parse_raw_9_ut(&raw9, DEFAULT_CYCLE_COUNT, SensorRotation::None);
        assert!((ut[0] - 30.0).abs() < 1e-4);
        assert!((ut[1] + 10.0).abs() < 1e-4);
        assert!((ut[2] - 40.0).abs() < 1e-4);

        // Yaw90: (x, y, z) -> (-y, x, z) = (+10 uT, +30 uT, +40 uT)
        let mg = parse_raw_9_mgauss(&raw9, DEFAULT_CYCLE_COUNT, SensorRotation::Yaw90);
        assert!((mg[0] - 100.0).abs() < 1e-3);
        assert!((mg[1] - 300.0).abs() < 1e-3);
        assert!((mg[2] - 400.0).abs() < 1e-3);
    }
}
