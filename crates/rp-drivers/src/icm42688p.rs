//! TDK InvenSense ICM-42688-P 纯驱动编解码与寄存器定义（`no_std`、零堆分配）。
//!
//! 典型配置（CUAV X7+ 主 IMU，SPI4 CS=PA15，`ROTATION_PITCH_180_YAW_270`）：
//! - 量程：加速度 ±16 g（2048 LSB/g），陀螺仪 ±2000 dps（16.4 LSB/dps）
//! - 14 字节突发读起始寄存器：`TEMP_DATA1 (0x1D)` -> `TEMP(2) + ACCEL(6) + GYRO(6)`（大端有符号）
//! - 温度换算：`T_C = raw / 132.48 + 25.0`

use rp_bus::ImuSample;
use rp_pal::ImuSpiBus;

use crate::{ImuDriver, RegInit, SensorRotation, GRAVITY_MSS};

// ============================================================================
// Bank 0 核心寄存器地址与位掩码
// ============================================================================

pub const REG_DEVICE_CONFIG: u8 = 0x11;
pub const REG_DRIVE_CONFIG: u8 = 0x13;
pub const REG_INT_CONFIG: u8 = 0x14;
pub const REG_FIFO_CONFIG: u8 = 0x16;
pub const REG_TEMP_DATA1: u8 = 0x1D;
pub const REG_ACCEL_DATA_X1: u8 = 0x1F;
pub const REG_GYRO_DATA_X1: u8 = 0x25;
pub const REG_INT_STATUS: u8 = 0x2D;
pub const REG_INTF_CONFIG0: u8 = 0x4C;
pub const REG_INTF_CONFIG1: u8 = 0x4D;
pub const REG_PWR_MGMT0: u8 = 0x4E;
pub const REG_GYRO_CONFIG0: u8 = 0x4F;
pub const REG_ACCEL_CONFIG0: u8 = 0x50;
pub const REG_GYRO_CONFIG1: u8 = 0x51;
pub const REG_GYRO_ACCEL_CONFIG0: u8 = 0x52;
pub const REG_ACCEL_CONFIG1: u8 = 0x53;
pub const REG_WHO_AM_I: u8 = 0x75;
pub const REG_BANK_SEL: u8 = 0x76;

pub const WHO_AM_I_EXPECTED: u8 = 0x47;
pub const DEVICE_CONFIG_SOFT_RESET: u8 = 0x01;

/// `PWR_MGMT0`: 温度使能 + 陀螺低噪声模式 (11) + 加计低噪声模式 (11)
pub const PWR_MGMT0_GYRO_ACCEL_LN: u8 = 0x0F;

/// `GYRO_CONFIG0` / `ACCEL_CONFIG0` FS_SEL（高 3 位）：±2000 dps / ±16 g 均为 `0b000 << 5`
pub const GYRO_FS_2000DPS: u8 = 0x00;
pub const ACCEL_FS_16G: u8 = 0x00;

/// ODR 编码（低 4 位）
pub const ODR_8KHZ: u8 = 0x03;
pub const ODR_4KHZ: u8 = 0x04;
pub const ODR_2KHZ: u8 = 0x05;
pub const ODR_1KHZ: u8 = 0x06;
pub const ODR_500HZ: u8 = 0x0F;

/// `INTF_CONFIG0`: 大端传感器数据，禁用 I2C 从接口以防 SPI 毛刺误入 I2C 模式
pub const INTF_CONFIG0_SPI_BE: u8 = 0x33;

/// `GYRO_ACCEL_CONFIG0`: 加计/陀螺 UI 低通滤波带宽 = ODR / 4
pub const GYRO_ACCEL_UI_FILT_BW_ODR_DIV_4: u8 = 0x11;

// ============================================================================
// 物理标度常量与削波判定阈值
// ============================================================================

pub const ACCEL_LSB_PER_G_16G: f32 = 2048.0;
pub const GYRO_LSB_PER_DPS_2000: f32 = 16.4;
pub const ACCEL_SCALE_16G_MPS2: f32 = GRAVITY_MSS / ACCEL_LSB_PER_G_16G;
pub const GYRO_SCALE_2000DPS_RAD_S: f32 = (core::f32::consts::PI / 180.0) / GYRO_LSB_PER_DPS_2000;
pub const TEMP_SENSITIVITY_LSB_PER_C: f32 = 132.48;
pub const TEMP_OFFSET_C: f32 = 25.0;

/// 原始 16-bit ADC 饱和/削波阈值（含 -32768 数据无效哨兵值）
pub const CLIP_RAW_THRESHOLD: u16 = 32700;

/// 标准 1 kHz / ±16g / ±2000dps 初始化命令序列（含芯片手册要求的等待延时）
pub const INIT_SEQ_1KHZ: &[RegInit] = &[
    RegInit::new(REG_BANK_SEL, 0x00, 0),
    RegInit::new(REG_DEVICE_CONFIG, DEVICE_CONFIG_SOFT_RESET, 10),
    RegInit::new(REG_INTF_CONFIG0, INTF_CONFIG0_SPI_BE, 1),
    RegInit::new(REG_PWR_MGMT0, PWR_MGMT0_GYRO_ACCEL_LN, 1),
    RegInit::new(REG_GYRO_CONFIG0, GYRO_FS_2000DPS | ODR_1KHZ, 0),
    RegInit::new(REG_ACCEL_CONFIG0, ACCEL_FS_16G | ODR_1KHZ, 0),
    RegInit::new(REG_GYRO_ACCEL_CONFIG0, GYRO_ACCEL_UI_FILT_BW_ODR_DIV_4, 45),
];

/// 高速 4 kHz / ±16g / ±2000dps 初始化命令序列（供 2~4 kHz P1 硬实时控制环使用）
pub const INIT_SEQ_4KHZ: &[RegInit] = &[
    RegInit::new(REG_BANK_SEL, 0x00, 0),
    RegInit::new(REG_DEVICE_CONFIG, DEVICE_CONFIG_SOFT_RESET, 10),
    RegInit::new(REG_INTF_CONFIG0, INTF_CONFIG0_SPI_BE, 1),
    RegInit::new(REG_PWR_MGMT0, PWR_MGMT0_GYRO_ACCEL_LN, 1),
    RegInit::new(REG_GYRO_CONFIG0, GYRO_FS_2000DPS | ODR_4KHZ, 0),
    RegInit::new(REG_ACCEL_CONFIG0, ACCEL_FS_16G | ODR_4KHZ, 0),
    RegInit::new(REG_GYRO_ACCEL_CONFIG0, GYRO_ACCEL_UI_FILT_BW_ODR_DIV_4, 45),
];

/// 根据目标采样率（Hz）返回最接近的 ICM-42688-P ODR 编码
#[inline]
pub const fn odr_code_for_hz(sample_rate_hz: u16) -> u8 {
    if sample_rate_hz >= 6000 {
        ODR_8KHZ
    } else if sample_rate_hz >= 3000 {
        ODR_4KHZ
    } else if sample_rate_hz >= 1500 {
        ODR_2KHZ
    } else if sample_rate_hz >= 750 {
        ODR_1KHZ
    } else {
        ODR_500HZ
    }
}

#[inline(always)]
const fn is_raw_clipped(raw: i16) -> bool {
    raw == i16::MIN || raw.unsigned_abs() >= CLIP_RAW_THRESHOLD
}

/// 解析从 `TEMP_DATA1 (0x1D)` 起的 14 字节 SPI 突发采样帧。
///
/// 字节布局（大端）：`TEMP[0..2], ACCEL_X[2..4], ACCEL_Y[4..6], ACCEL_Z[6..8], GYRO_X[8..10], GYRO_Y[10..12], GYRO_Z[12..14]`。
///
/// 返回 `(temp_c, gyro_frd, accel_frd, clipped)`：
/// - `temp_c`：芯片结温（°C）
/// - `gyro_frd`：机体 FRD 坐标系三轴角速率（rad/s）
/// - `accel_frd`：机体 FRD 坐标系三轴比力加速度（m/s²）
/// - `clipped`：任意加速度轴触及饱和或无效哨兵（`-32768`）时为 `true`
pub fn parse_burst_14(raw14: &[u8; 14], rotation: SensorRotation) -> (f32, [f32; 3], [f32; 3], bool) {
    let t_raw = i16::from_be_bytes([raw14[0], raw14[1]]);
    let ax_raw = i16::from_be_bytes([raw14[2], raw14[3]]);
    let ay_raw = i16::from_be_bytes([raw14[4], raw14[5]]);
    let az_raw = i16::from_be_bytes([raw14[6], raw14[7]]);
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

/// 基于 `ImuSpiBus` 抽象的 ICM-42688-P 芯片无关驱动实例
#[derive(Copy, Clone, Debug)]
pub struct Icm42688p {
    pub imu_id: u8,
    pub rotation: SensorRotation,
}

impl Icm42688p {
    pub const fn new(imu_id: u8, rotation: SensorRotation) -> Self {
        Self { imu_id, rotation }
    }
}

impl<B: ImuSpiBus> ImuDriver<B> for Icm42688p {
    type Error = B::Error;

    fn probe(&mut self, bus: &mut B) -> Result<u8, Self::Error> {
        let tx = [REG_WHO_AM_I | 0x80, 0x00];
        let mut rx = [0u8; 2];
        bus.transfer_imu_dma(&tx, &mut rx)?;
        Ok(rx[1])
    }

    fn configure(&mut self, bus: &mut B, sample_rate_hz: u16) -> Result<(), Self::Error> {
        let odr = odr_code_for_hz(sample_rate_hz);
        let seq = [
            (REG_BANK_SEL, 0x00),
            (REG_INTF_CONFIG0, INTF_CONFIG0_SPI_BE),
            (REG_PWR_MGMT0, PWR_MGMT0_GYRO_ACCEL_LN),
            (REG_GYRO_CONFIG0, GYRO_FS_2000DPS | odr),
            (REG_ACCEL_CONFIG0, ACCEL_FS_16G | odr),
            (REG_GYRO_ACCEL_CONFIG0, GYRO_ACCEL_UI_FILT_BW_ODR_DIV_4),
        ];
        let mut rx = [0u8; 2];
        for (reg, val) in seq {
            bus.transfer_imu_dma(&[reg & 0x7F, val], &mut rx)?;
        }
        Ok(())
    }

    fn read_sample(&mut self, bus: &mut B) -> Result<ImuSample, Self::Error> {
        let mut tx = [0u8; 15];
        tx[0] = REG_TEMP_DATA1 | 0x80;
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
    fn parse_burst_14_scales_and_rotates_correctly() {
        // 温度 +10°C -> raw = 1325 -> ~35.00°C
        // 传感器静置：accel = (0, 0, +1g = +2048)，经 Pitch180Yaw270 变为 (0, 0, -g)
        // gyro_x = +164 (10 deg/s), gyro_y = -328 (-20 deg/s), gyro_z = +1640 (100 deg/s)
        let raw = pack_i16_be([1325, 0, 0, 2048, 164, -328, 1640]);
        let (temp_c, gyro, accel, clipped) =
            parse_burst_14(&raw, SensorRotation::Pitch180Yaw270);

        assert!(!clipped);
        assert!((temp_c - 35.0015).abs() < 0.02, "temp_c={temp_c}");
        assert!(accel[0].abs() < 1e-5);
        assert!(accel[1].abs() < 1e-5);
        assert!((accel[2] + GRAVITY_MSS).abs() < 1e-4, "az={}", accel[2]);

        let deg2rad = core::f32::consts::PI / 180.0;
        // Pitch180Yaw270: (gx, gy, gz) -> (gy, gx, -gz)
        assert!((gyro[0] - (-20.0 * deg2rad)).abs() < 1e-4);
        assert!((gyro[1] - (10.0 * deg2rad)).abs() < 1e-4);
        assert!((gyro[2] - (-100.0 * deg2rad)).abs() < 1e-4);
    }

    #[test]
    fn parse_burst_14_detects_accel_clipping_and_sentinel() {
        let raw_clip = pack_i16_be([0, 32767, 0, 0, 0, 0, 0]);
        let (_, _, _, clipped) = parse_burst_14(&raw_clip, SensorRotation::None);
        assert!(clipped);

        let raw_sentinel = pack_i16_be([0, 0, i16::MIN, 0, 0, 0, 0]);
        let (_, _, _, clipped2) = parse_burst_14(&raw_sentinel, SensorRotation::None);
        assert!(clipped2);
    }
}
