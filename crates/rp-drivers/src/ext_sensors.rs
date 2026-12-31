//! 外置罗盘、空速计与 DShot/双向 DShot 驱动编解码层（纯 `no_std`、零堆分配）。
//!
//! 覆盖主流无人机外置传感器与数字电调协议：
//! - [`ist8310`]：Isentek IST8310 I2C 三轴磁力计（`0x0E`, `WHO_AM_I = 0x10`, `0.3 μT/LSB`）
//! - [`qmc5883l`]：QST QMC5883L I2C 三轴磁力计（`0x0D`, 2G / 8G 量程）
//! - [`ms4525do`]：TE Connectivity MS4525DO I2C 差压空速计（`0x28`, 14-bit 差压 + 11-bit 温度 + IAS）
//! - [`dshot`]：标准 DShot150/300/600 16-bit 帧编码器与双向 DShot 21-bit GCR eRPM 解码器

// ============================================================================
// 1. Isentek IST8310 外置三轴磁力计
// ============================================================================

pub mod ist8310 {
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
}

// ============================================================================
// 2. QST QMC5883L 外置三轴磁力计
// ============================================================================

pub mod qmc5883l {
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
    pub fn parse_raw_6_ut(
        raw6: &[u8; 6],
        range: Qmc5883lRange,
        rotation: SensorRotation,
    ) -> [f32; 3] {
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
}

// ============================================================================
// 3. TE Connectivity MS4525DO 差压空速计
// ============================================================================

pub mod ms4525do {
    /// 默认 7-bit I2C 从地址
    pub const I2C_ADDR: u8 = 0x28;

    /// 1 PSI 对应帕斯卡数（Pa）
    pub const PSI_TO_PA: f32 = 6_894.757;

    /// ISA 标准海平面空气密度（kg/m³）
    pub const ISA_SEA_LEVEL_RHO: f32 = 1.225;

    /// 默认 ±1 PSI 差压量程（Pixhawk 标准 `MS4525DO-DS5AI001DP`）
    pub const DEFAULT_PSI_RANGE: f32 = 1.0;

    /// MS4525DO 状态位（首字节 bit7..6）
    #[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
    pub enum Ms4525Status {
        #[default]
        Normal = 0,
        CommandMode = 1,
        StaleData = 2,
        Fault = 3,
    }

    /// 标定后的 MS4525DO 差压、温度与指示空速快照
    #[derive(Copy, Clone, Debug, Default, PartialEq)]
    pub struct Ms4525Reading {
        pub status: Ms4525Status,
        pub diff_pressure_pa: f32,
        pub temp_c: f32,
        pub ias_mps: f32,
        pub raw_pressure: u16,
        pub raw_temp: u16,
    }

    /// 纯安全 `no_std` 平方根（IEEE 754 指数折半 + f64 Newton-Raphson，达到全 `f32` 精度）
    pub fn sqrt_f32(x: f32) -> f32 {
        if !x.is_finite() || x <= 0.0 {
            return 0.0;
        }
        let xd = x as f64;
        let bits = xd.to_bits();
        let exp = ((bits >> 52) & 0x7FF) as i64 - 1023;
        let half_exp = (exp >> 1) + 1023;
        let mut y = f64::from_bits(((half_exp as u64) << 52) | (bits & 0x000F_FFFF_FFFF_FFFF));
        for _ in 0..6 {
            y = 0.5 * (y + xd / y);
        }
        y as f32
    }

    /// 根据动压差 `dp_pa`（Pa）与空气密度 `rho`（kg/m³）计算指示空速 `sqrt(2 * dp / rho)`（m/s）
    #[inline]
    pub fn diff_pressure_to_ias(dp_pa: f32, rho_kg_m3: f32) -> f32 {
        if !dp_pa.is_finite() || !rho_kg_m3.is_finite() || dp_pa <= 0.0 || rho_kg_m3 <= 0.0 {
            return 0.0;
        }
        sqrt_f32((2.0 * dp_pa) / rho_kg_m3)
    }

    /// 解析 MS4525DO 4 字节 I2C 读出帧（Type A 10%..90% 标定输出）
    pub fn parse_raw_4(
        raw4: &[u8; 4],
        psi_range: f32,
        zero_offset_pa: f32,
        rho_kg_m3: f32,
    ) -> Ms4525Reading {
        let status = match raw4[0] >> 6 {
            0 => Ms4525Status::Normal,
            1 => Ms4525Status::CommandMode,
            2 => Ms4525Status::StaleData,
            _ => Ms4525Status::Fault,
        };

        let raw_pressure = (((raw4[0] & 0x3F) as u16) << 8) | (raw4[1] as u16);
        let raw_temp = ((raw4[2] as u16) << 3) | ((raw4[3] as u16) >> 5);

        const COUNTS_10PCT: f32 = 0.1 * 16_383.0;
        const COUNTS_80PCT: f32 = 0.8 * 16_383.0;

        let p_min = -psi_range;
        let p_max = psi_range;
        let dp_psi =
            (((raw_pressure as f32) - COUNTS_10PCT) * (p_max - p_min)) / COUNTS_80PCT + p_min;
        let diff_pressure_pa = dp_psi * PSI_TO_PA - zero_offset_pa;
        let temp_c = (raw_temp as f32) * (200.0 / 2047.0) - 50.0;
        let ias_mps = diff_pressure_to_ias(diff_pressure_pa, rho_kg_m3);

        Ms4525Reading {
            status,
            diff_pressure_pa,
            temp_c,
            ias_mps,
            raw_pressure,
            raw_temp,
        }
    }

    /// 便捷入口：按标准 `±1 PSI`、零偏 `0 Pa`、海平面密度 `1.225 kg/m³` 解析 4 字节原始帧
    #[inline]
    pub fn parse_raw_4_1psi(raw4: &[u8; 4]) -> Ms4525Reading {
        parse_raw_4(raw4, DEFAULT_PSI_RANGE, 0.0, ISA_SEA_LEVEL_RHO)
    }
}

// ============================================================================
// 4. DShot150/300/600 编码器与双向 DShot 21-bit GCR eRPM 解码器
// ============================================================================

pub mod dshot {
    /// DShot 最小有效油门命令值（`0` = 停转，`1..=47` = 特殊指令，`48..=2047` = 油门）
    pub const DSHOT_MIN_THROTTLE: u16 = 48;
    pub const DSHOT_MAX_THROTTLE: u16 = 2047;

    /// 支持的 DShot 速率挡位
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum DShotRate {
        DShot150,
        DShot300,
        DShot600,
    }

    impl DShotRate {
        #[inline(always)]
        pub const fn bit_rate_hz(self) -> u32 {
            match self {
                Self::DShot150 => 150_000,
                Self::DShot300 => 300_000,
                Self::DShot600 => 600_000,
            }
        }

        /// 单比特周期（纳秒）
        #[inline(always)]
        pub const fn bit_period_ns(self) -> u32 {
            match self {
                Self::DShot150 => 6_667,
                Self::DShot300 => 3_333,
                Self::DShot600 => 1_667,
            }
        }

        /// 逻辑 `1` 高电平时间（75% 占空比，纳秒）
        #[inline(always)]
        pub const fn t1h_ns(self) -> u32 {
            (self.bit_period_ns() * 3) / 4
        }

        /// 逻辑 `0` 高电平时间（37.5% 占空比，纳秒）
        #[inline(always)]
        pub const fn t0h_ns(self) -> u32 {
            (self.bit_period_ns() * 3) / 8
        }
    }

    /// 将归一化电机油门 `[0.0, 1.0]` 映射为 11-bit DShot 数值（未解锁返回 `0`）
    pub fn throttle_from_normalized(norm: f32, armed: bool) -> u16 {
        if !armed || !norm.is_finite() || norm <= 0.0 {
            return 0;
        }
        let c = norm.clamp(0.0, 1.0);
        let span = (DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE) as f32;
        DSHOT_MIN_THROTTLE + ((c * span + 0.5) as u16)
    }

    /// 编码 16-bit DShot 帧：11-bit `throttle` + 1-bit `telemetry` + 4-bit CRC
    ///
    /// - `inverted_crc = false`：标准单向 DShot
    /// - `inverted_crc = true`：双向 DShot（CRC 按位取反）
    #[inline]
    pub const fn encode_frame(throttle_11bit: u16, telemetry: bool, inverted_crc: bool) -> u16 {
        let value = ((throttle_11bit & 0x07FF) << 1) | (telemetry as u16);
        let raw_crc = (value ^ (value >> 4) ^ (value >> 8)) & 0x0F;
        let crc = if inverted_crc {
            (!raw_crc) & 0x0F
        } else {
            raw_crc
        };
        (value << 4) | crc
    }

    /// 4b/5b GCR 编码表（Betaflight / BLHeli_32 / AM32 官方映射）
    const GCR_ENCODE: [u8; 16] = [
        0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17, 0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E,
        0x0F,
    ];

    /// 5b/4b GCR 解码查表（`0xFF` 表示非法符号）
    const GCR_DECODE: [u8; 32] = [
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, // 0x00..=0x07
        0xFF, 0x09, 0x0A, 0x0B, 0xFF, 0x0D, 0x0E, 0x0F, // 0x08..=0x0F
        0xFF, 0xFF, 0x02, 0x03, 0xFF, 0x05, 0x06, 0x07, // 0x10..=0x17
        0xFF, 0x00, 0x08, 0x01, 0xFF, 0x04, 0x0C, 0xFF, // 0x18..=0x1F
    ];

    /// 解码双向 DShot 21-bit 线级 GCR 遥测字 -> 电转速 `eRPM`
    ///
    /// 步骤：
    /// 1. 21-bit 边沿差分异或 `gcr20 = (raw21 ^ (raw21 >> 1)) & 0xFFFFF`
    /// 2. 4 个 5-bit GCR 符号查表还原 16-bit 数据字（任一非法符号返回 `None`）
    /// 3. 校验 4-bit 取反 CRC（不匹配返回 `None`）
    /// 4. 12-bit 浮点尾数/指数 `eee_mmmmmmmmm` 还原周期（μs）并换算为 `eRPM`（`0x0FFF` 表示停转 `0`）
    pub fn decode_bdshot_erpm(raw21: u32) -> Option<u32> {
        let gcr20 = (raw21 ^ (raw21 >> 1)) & 0x000F_FFFF;

        let n3 = GCR_DECODE[((gcr20 >> 15) & 0x1F) as usize];
        let n2 = GCR_DECODE[((gcr20 >> 10) & 0x1F) as usize];
        let n1 = GCR_DECODE[((gcr20 >> 5) & 0x1F) as usize];
        let n0 = GCR_DECODE[(gcr20 & 0x1F) as usize];
        if (n3 | n2 | n1 | n0) & 0xF0 != 0 {
            return None;
        }

        let word16 = ((n3 as u16) << 12) | ((n2 as u16) << 8) | ((n1 as u16) << 4) | (n0 as u16);
        let val12 = word16 >> 4;
        let rx_crc = (word16 & 0x0F) as u8;
        let calc_crc = (!(val12 ^ (val12 >> 4) ^ (val12 >> 8))) as u8 & 0x0F;
        if rx_crc != calc_crc {
            return None;
        }

        if val12 == 0x0FFF {
            return Some(0);
        }

        let shift = (val12 >> 9) & 0x07;
        let mantissa = val12 & 0x01FF;
        let period_us = (mantissa as u32) << shift;
        if period_us == 0 {
            return Some(0);
        }
        Some((60_000_000 + (period_us / 2)) / period_us)
    }

    /// 将电周期 `period_us`（μs，0 表示停转 `0x0FFF`）编码为 21-bit 双向 DShot GCR 线级帧（供 HIL/SITL 仿真与单元测试）
    pub fn encode_bdshot_period_21(period_us: u32) -> u32 {
        let val12: u16 = if period_us == 0 {
            0x0FFF
        } else {
            let mut shift = 0u16;
            let mut mant = period_us;
            while mant > 0x01FF && shift < 7 {
                mant >>= 1;
                shift += 1;
            }
            if mant > 0x01FF {
                0x0FFF
            } else {
                (shift << 9) | (mant as u16)
            }
        };

        let crc = (!(val12 ^ (val12 >> 4) ^ (val12 >> 8))) & 0x0F;
        let word16 = (val12 << 4) | crc;

        let gcr20: u32 = ((GCR_ENCODE[((word16 >> 12) & 0x0F) as usize] as u32) << 15)
            | ((GCR_ENCODE[((word16 >> 8) & 0x0F) as usize] as u32) << 10)
            | ((GCR_ENCODE[((word16 >> 4) & 0x0F) as usize] as u32) << 5)
            | (GCR_ENCODE[(word16 & 0x0F) as usize] as u32);

        // 差分编码为 21-bit 线级序列（bit 20 为起始下降沿后的 0）
        let mut wire = 0u32;
        let mut level = 0u32;
        let mut bit = 20usize;
        while bit > 0 {
            bit -= 1;
            if ((gcr20 >> bit) & 1) != 0 {
                level ^= 1;
            }
            wire |= level << bit;
        }
        wire
    }

    /// 将电转速 `eRPM` 按电机磁极数（如 14 极 = 7 对极）转换为机械转速 `RPM`
    #[inline]
    pub fn erpm_to_rpm(erpm: u32, motor_poles: u8) -> f32 {
        if motor_poles < 2 {
            return 0.0;
        }
        (erpm as f32) / ((motor_poles as f32) * 0.5)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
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

    #[test]
    fn ms4525do_parses_diff_pressure_temp_and_ias() {
        fn pack_ms4525(status: u8, p_raw: u16, t_raw: u16) -> [u8; 4] {
            [
                ((status & 0x03) << 6) | (((p_raw >> 8) as u8) & 0x3F),
                (p_raw & 0xFF) as u8,
                ((t_raw >> 3) & 0xFF) as u8,
                ((t_raw & 0x07) << 5) as u8,
            ]
        }

        // 1) 零差压中点（8192）与 25°C（raw_temp ≈ 768 -> 25.036°C）
        let r0 = ms4525do::parse_raw_4_1psi(&pack_ms4525(0, 8192, 768));
        assert_eq!(r0.status, ms4525do::Ms4525Status::Normal);
        assert!(
            r0.diff_pressure_pa.abs() < 1.0,
            "dp={}",
            r0.diff_pressure_pa
        );
        assert!((r0.temp_c - 25.0366).abs() < 0.05, "temp={}", r0.temp_c);

        // 2) 对应 ~20 m/s 指示空速的动压：dp = 0.5 * 1.225 * 400 = 245 Pa
        // p_raw = 8191.5 + (245 / 6894.757) * 6553.2 = 8424
        let r20 = ms4525do::parse_raw_4_1psi(&pack_ms4525(0, 8424, 768));
        assert!(
            (r20.diff_pressure_pa - 244.6).abs() < 1.5,
            "dp={}",
            r20.diff_pressure_pa
        );
        assert!((r20.ias_mps - 20.0).abs() < 0.1, "ias={}", r20.ias_mps);

        // 3) 负压不返回 NaN，安全归零
        let r_neg = ms4525do::parse_raw_4_1psi(&pack_ms4525(2, 7000, 512));
        assert_eq!(r_neg.status, ms4525do::Ms4525Status::StaleData);
        assert!(r_neg.diff_pressure_pa < 0.0);
        assert_eq!(r_neg.ias_mps, 0.0);
    }

    #[test]
    fn dshot_encodes_normal_and_bidirectional_frames_correctly() {
        // 标准 Betaflight 测试向量：throttle = 1046, telemetry = 0
        // value = 0x82C -> crc = 0x8 ^ 0x2 ^ 0xC = 0x6 -> frame = 0x82C6
        assert_eq!(dshot::encode_frame(1046, false, false), 0x82C6);
        // 双向 DShot CRC 取反：!0x6 & 0xF = 0x9 -> frame = 0x82C9
        assert_eq!(dshot::encode_frame(1046, false, true), 0x82C9);
        // 带遥测位：value = 0x82D -> crc = 0x8 ^ 0x2 ^ 0xD = 0x7 -> frame = 0x82D7
        assert_eq!(dshot::encode_frame(1046, true, false), 0x82D7);

        // 归一化油门映射
        assert_eq!(dshot::throttle_from_normalized(0.5, false), 0);
        assert_eq!(dshot::throttle_from_normalized(0.0, true), 0);
        assert_eq!(dshot::throttle_from_normalized(1.0, true), 2047);
    }

    #[test]
    fn bdshot_gcr_21bit_erpm_decode_roundtrip_and_error_rejection() {
        // 1) 电机停转（period = 0 -> 0x0FFF）
        let stopped_wire = dshot::encode_bdshot_period_21(0);
        assert_eq!(dshot::decode_bdshot_erpm(stopped_wire), Some(0));

        // 2) 典型转速：period = 856 us -> eRPM ≈ 70093 (14 极电机约 10013 RPM)
        let wire_856 = dshot::encode_bdshot_period_21(856);
        let erpm = dshot::decode_bdshot_erpm(wire_856).expect("valid bdshot frame");
        assert!((erpm as i32 - 70_093).abs() <= 2, "erpm={erpm}");
        let rpm = dshot::erpm_to_rpm(erpm, 14);
        assert!((rpm - 10_013.3).abs() < 1.0, "rpm={rpm}");

        // 3) 极低速大周期：period = 40_000 us -> shift=7, mant=312 -> period=39936 -> eRPM=1502
        let wire_slow = dshot::encode_bdshot_period_21(40_000);
        let erpm_slow = dshot::decode_bdshot_erpm(wire_slow).expect("valid slow erpm");
        assert!(
            (erpm_slow as i32 - 1502).abs() <= 5,
            "erpm_slow={erpm_slow}"
        );

        // 4) 独立手工核算的线级向量：period = 250 us -> word16 = 0x0FAA -> GCR = 0xCBD4A -> wire21 = 0x8D673 -> 240_000 eRPM
        assert_eq!(dshot::decode_bdshot_erpm(0x8D673), Some(240_000));

        // 5) 单比特翻转必须被 GCR 或 CRC 拒绝
        assert_eq!(dshot::decode_bdshot_erpm(wire_856 ^ (1 << 3)), None);
        // 6) 全 0 / 全 1 无效线状态必须拒绝
        assert_eq!(dshot::decode_bdshot_erpm(0), None);
        assert_eq!(dshot::decode_bdshot_erpm(0x1F_FFFF), None);
    }
}
