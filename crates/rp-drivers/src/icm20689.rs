//! TDK InvenSense ICM-20689 纯驱动编解码与寄存器定义（`no_std`、零堆分配）。
//!
//! 典型配置（CUAV X7+ 冗余 IMU #1 SPI1 CS=PG6、IMU #2 SPI6 CS=PE15）：
//! - `WHO_AM_I = 0x98`（寄存器 `0x75`）
//! - 量程：加速度 ±16 g（2048 LSB/g），陀螺仪 ±2000 dps（16.4 LSB/dps）
//! - 14 字节突发读起始寄存器：`ACCEL_XOUT_H (0x3B)` -> `ACCEL(6) + TEMP(2) + GYRO(6)`（大端有符号）
//! - 温度换算：`T_C = raw / 326.8 + 25.0`

use rp_bus::ImuSample;
use rp_pal::ImuSpiBus;

use crate::{ImuDriver, RegInit, SensorRotation, GRAVITY_MSS};

// ============================================================================
// 核心寄存器地址与位掩码
// ============================================================================

pub const REG_SMPLRT_DIV: u8 = 0x19;
pub const REG_CONFIG: u8 = 0x1A;
pub const REG_GYRO_CONFIG: u8 = 0x1B;
pub const REG_ACCEL_CONFIG: u8 = 0x1C;
pub const REG_ACCEL_CONFIG2: u8 = 0x1D;
pub const REG_INT_PIN_CFG: u8 = 0x37;
pub const REG_INT_ENABLE: u8 = 0x38;
pub const REG_INT_STATUS: u8 = 0x3A;
pub const REG_ACCEL_XOUT_H: u8 = 0x3B;
pub const REG_TEMP_OUT_H: u8 = 0x41;
pub const REG_GYRO_XOUT_H: u8 = 0x43;
pub const REG_SIGNAL_PATH_RESET: u8 = 0x68;
pub const REG_USER_CTRL: u8 = 0x6A;
pub const REG_PWR_MGMT_1: u8 = 0x6B;
pub const REG_PWR_MGMT_2: u8 = 0x6C;
pub const REG_WHO_AM_I: u8 = 0x75;

pub const WHO_AM_I_EXPECTED: u8 = 0x98;

pub const PWR_MGMT_1_DEVICE_RESET: u8 = 0x80;
pub const PWR_MGMT_1_CLKSEL_PLL: u8 = 0x01;
pub const SIGNAL_PATH_RESET_ALL: u8 = 0x07;
/// `USER_CTRL`: 禁用 I2C 从接口（SPI 模式下必须置位以防误触发 I2C 状态机）
pub const USER_CTRL_I2C_IF_DIS: u8 = 0x10;
/// `GYRO_CONFIG`: FS_SEL = 3 (±2000 dps)
pub const GYRO_FS_2000DPS: u8 = 0x18;
/// `ACCEL_CONFIG`: ACCEL_FS_SEL = 3 (±16 g)
pub const ACCEL_FS_16G: u8 = 0x18;
/// `CONFIG`: DLPF_CFG = 0 (250 Hz 陀螺带宽 @ **8 kHz** 内部采样率)
pub const CONFIG_DLPF_250HZ_8KHZ: u8 = 0x00;
/// `CONFIG`: DLPF_CFG = 1 (176 Hz 陀螺带宽 @ 1 kHz)
pub const CONFIG_DLPF_176HZ: u8 = 0x01;
/// `ACCEL_CONFIG2`: A_DLPF_CFG = 0 (218 Hz 加计带宽 @ 1 kHz，抗高频混叠)
pub const ACCEL_CONFIG2_DLPF_218HZ: u8 = 0x00;
/// `ACCEL_CONFIG2`: A_DLPF_CFG = 2 (99 Hz 加计带宽 @ 1 kHz)
pub const ACCEL_CONFIG2_DLPF_99HZ: u8 = 0x02;

// ============================================================================
// 物理标度常量与削波判定阈值
// ============================================================================

pub const ACCEL_LSB_PER_G_16G: f32 = 2048.0;
pub const GYRO_LSB_PER_DPS_2000: f32 = 16.4;
pub const ACCEL_SCALE_16G_MPS2: f32 = GRAVITY_MSS / ACCEL_LSB_PER_G_16G;
pub const GYRO_SCALE_2000DPS_RAD_S: f32 = (core::f32::consts::PI / 180.0) / GYRO_LSB_PER_DPS_2000;
pub const TEMP_SENSITIVITY_LSB_PER_C: f32 = 326.8;
pub const TEMP_OFFSET_C: f32 = 25.0;

pub const CLIP_RAW_THRESHOLD: u16 = 32700;

/// 标准 1 kHz / ±16g / ±2000dps 初始化寄存器表（含复位与时钟锁定延时）
pub const INIT_SEQ_1KHZ: &[RegInit] = &[
    RegInit::new(REG_PWR_MGMT_1, PWR_MGMT_1_DEVICE_RESET, 100),
    RegInit::new(REG_SIGNAL_PATH_RESET, SIGNAL_PATH_RESET_ALL, 10),
    RegInit::new(REG_PWR_MGMT_1, PWR_MGMT_1_CLKSEL_PLL, 20),
    RegInit::new(REG_USER_CTRL, USER_CTRL_I2C_IF_DIS, 1),
    RegInit::new(REG_PWR_MGMT_2, 0x00, 1),
    RegInit::new(REG_SMPLRT_DIV, 0x00, 0),
    RegInit::new(REG_CONFIG, CONFIG_DLPF_176HZ, 0),
    RegInit::new(REG_GYRO_CONFIG, GYRO_FS_2000DPS, 0),
    RegInit::new(REG_ACCEL_CONFIG, ACCEL_FS_16G, 0),
    RegInit::new(REG_ACCEL_CONFIG2, ACCEL_CONFIG2_DLPF_99HZ, 10),
];

/// 高速 8 kHz 陀螺 (250 Hz DLPF) + 1 kHz 加计 (218 Hz DLPF) 初始化序列（适配 2~4 kHz P1 控制环）
pub const INIT_SEQ_HIGHRATE: &[RegInit] = &[
    RegInit::new(REG_PWR_MGMT_1, PWR_MGMT_1_DEVICE_RESET, 100),
    RegInit::new(REG_SIGNAL_PATH_RESET, SIGNAL_PATH_RESET_ALL, 10),
    RegInit::new(REG_PWR_MGMT_1, PWR_MGMT_1_CLKSEL_PLL, 20),
    RegInit::new(REG_USER_CTRL, USER_CTRL_I2C_IF_DIS, 1),
    RegInit::new(REG_PWR_MGMT_2, 0x00, 1),
    RegInit::new(REG_SMPLRT_DIV, 0x00, 0),
    RegInit::new(REG_CONFIG, CONFIG_DLPF_250HZ_8KHZ, 0),
    RegInit::new(REG_GYRO_CONFIG, GYRO_FS_2000DPS, 0),
    RegInit::new(REG_ACCEL_CONFIG, ACCEL_FS_16G, 0),
    RegInit::new(REG_ACCEL_CONFIG2, ACCEL_CONFIG2_DLPF_218HZ, 10),
];

/// 根据目标采样率计算 `SMPLRT_DIV`（基准内部采样率 1000 Hz）
#[inline]
pub const fn smplrt_div_for_hz(sample_rate_hz: u16) -> u8 {
    if sample_rate_hz == 0 || sample_rate_hz >= 1000 {
        0
    } else {
        let div = (1000 / sample_rate_hz).saturating_sub(1);
        if div > 255 {
            255
        } else {
            div as u8
        }
    }
}

#[inline(always)]
const fn is_raw_clipped(raw: i16) -> bool {
    raw == i16::MIN || raw.unsigned_abs() >= CLIP_RAW_THRESHOLD
}

/// 解析从 `ACCEL_XOUT_H (0x3B)` 起的 14 字节 SPI 突发采样帧。
///
/// 字节布局（大端）：`ACCEL_X[0..2], ACCEL_Y[2..4], ACCEL_Z[4..6], TEMP[6..8], GYRO_X[8..10], GYRO_Y[10..12], GYRO_Z[12..14]`。
///
/// 返回 `(temp_c, gyro_frd, accel_frd, clipped)`。
pub fn parse_burst_14(
    raw14: &[u8; 14],
    rotation: SensorRotation,
) -> (f32, [f32; 3], [f32; 3], bool) {
    let ax_raw = i16::from_be_bytes([raw14[0], raw14[1]]);
    let ay_raw = i16::from_be_bytes([raw14[2], raw14[3]]);
    let az_raw = i16::from_be_bytes([raw14[4], raw14[5]]);
    let t_raw = i16::from_be_bytes([raw14[6], raw14[7]]);
    let gx_raw = i16::from_be_bytes([raw14[8], raw14[9]]);
    let gy_raw = i16::from_be_bytes([raw14[10], raw14[11]]);
    let gz_raw = i16::from_be_bytes([raw14[12], raw14[13]]);

    let temp_c = (t_raw as f32) / TEMP_SENSITIVITY_LSB_PER_C + TEMP_OFFSET_C;
    let clipped = is_raw_clipped(ax_raw) || is_raw_clipped(ay_raw) || is_raw_clipped(az_raw);

    let accel_sensor = [
        (ax_raw as f32) * ACCEL_SCALE_16G_MPS2,
        (ay_raw as f32) * ACCEL_SCALE_16G_MPS2,
        (az_raw as f32) * ACCEL_SCALE_16G_MPS2,
    ];
    let gyro_sensor = [
        (gx_raw as f32) * GYRO_SCALE_2000DPS_RAD_S,
        (gy_raw as f32) * GYRO_SCALE_2000DPS_RAD_S,
        (gz_raw as f32) * GYRO_SCALE_2000DPS_RAD_S,
    ];

    let accel_frd = rotation.apply(accel_sensor);
    let gyro_frd = rotation.apply(gyro_sensor);

    (temp_c, gyro_frd, accel_frd, clipped)
}

/// 基于 `ImuSpiBus` 抽象的 ICM-20689 芯片无关驱动实例
#[derive(Copy, Clone, Debug)]
pub struct Icm20689 {
    pub imu_id: u8,
    pub rotation: SensorRotation,
}

impl Icm20689 {
    pub const fn new(imu_id: u8, rotation: SensorRotation) -> Self {
        Self { imu_id, rotation }
    }
}

impl<B: ImuSpiBus> ImuDriver<B> for Icm20689 {
    type Error = B::Error;

    fn probe(&mut self, bus: &mut B) -> Result<u8, Self::Error> {
        let tx = [REG_WHO_AM_I | 0x80, 0x00];
        let mut rx = [0u8; 2];
        bus.transfer_imu_dma(&tx, &mut rx)?;
        Ok(rx[1])
    }

    fn configure(&mut self, bus: &mut B, sample_rate_hz: u16) -> Result<(), Self::Error> {
        let div = smplrt_div_for_hz(sample_rate_hz);
        let seq = [
            (REG_PWR_MGMT_1, PWR_MGMT_1_CLKSEL_PLL),
            (REG_USER_CTRL, USER_CTRL_I2C_IF_DIS),
            (REG_PWR_MGMT_2, 0x00),
            (REG_SMPLRT_DIV, div),
            (REG_CONFIG, CONFIG_DLPF_176HZ),
            (REG_GYRO_CONFIG, GYRO_FS_2000DPS),
            (REG_ACCEL_CONFIG, ACCEL_FS_16G),
            (REG_ACCEL_CONFIG2, ACCEL_CONFIG2_DLPF_99HZ),
        ];
        let mut rx = [0u8; 2];
        for (reg, val) in seq {
            bus.transfer_imu_dma(&[reg & 0x7F, val], &mut rx)?;
        }
        Ok(())
    }

    fn read_sample(&mut self, bus: &mut B) -> Result<ImuSample, Self::Error> {
        let mut tx = [0u8; 15];
        tx[0] = REG_ACCEL_XOUT_H | 0x80;
        let mut rx = [0u8; 15];
        let ts = bus.transfer_imu_dma(&tx, &mut rx)?;
        let mut raw14 = [0u8; 14];
        raw14.copy_from_slice(&rx[1..15]);
        let (temp_c, gyro_frd, accel_frd, clipped) = parse_burst_14(&raw14, self.rotation);

        let mut sample = ImuSample {
            imu_id: self.imu_id,
            sample_time: ts,
            temp_c,
            accel_clipped: clipped,
            ..ImuSample::default()
        };
        sample.gyro.raw = gyro_frd;
        sample.accel.raw = accel_frd;
        Ok(sample)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pack_i16_be(vals: [i16; 7]) -> [u8; 14] {
        let mut out = [0u8; 14];
        for (i, v) in vals.iter().enumerate() {
            let b = v.to_be_bytes();
            out[2 * i] = b[0];
            out[2 * i + 1] = b[1];
        }
        out
    }

    #[test]
    fn icm20689_burst_parse_matches_datasheet() {
        // ACCEL = (2048, 0, -2048), TEMP = +3268 (+10°C -> 35.0°C), GYRO = (0, +164, -164)
        let raw = pack_i16_be([2048, 0, -2048, 3268, 0, 164, -164]);
        let (temp_c, gyro, accel, clipped) = parse_burst_14(&raw, SensorRotation::Yaw90);

        assert!(!clipped);
        assert!((temp_c - 35.0).abs() < 1e-3, "temp_c={temp_c}");

        // Yaw90: (x, y, z) -> (-y, x, z)
        assert!(accel[0].abs() < 1e-5);
        assert!((accel[1] - GRAVITY_MSS).abs() < 1e-4);
        assert!((accel[2] + GRAVITY_MSS).abs() < 1e-4);

        let deg2rad = core::f32::consts::PI / 180.0;
        assert!((gyro[0] - (-10.0 * deg2rad)).abs() < 1e-4);
        assert!(gyro[1].abs() < 1e-5);
        assert!((gyro[2] - (-10.0 * deg2rad)).abs() < 1e-4);
    }

    #[test]
    fn icm20689_detects_clipping_and_smplrt_div() {
        let raw = pack_i16_be([0, 0, -32750, 0, 0, 0, 0]);
        let (_, _, _, clipped) = parse_burst_14(&raw, SensorRotation::None);
        assert!(clipped);
        assert_eq!(smplrt_div_for_hz(1000), 0);
        assert_eq!(smplrt_div_for_hz(500), 1);
        assert_eq!(smplrt_div_for_hz(200), 4);
    }
}
