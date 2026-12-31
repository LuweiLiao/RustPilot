//! TE Connectivity MS5611-01BA03 气压计纯驱动编解码与二阶温度补偿算法（`no_std`、零堆分配）。
//!
//! 严格实现 TE Connectivity 官方数据手册（MS5611-01BA03 Rev. B / AN520）：
//! - PROM 校准系数 `C1..C6` 读取命令与 4-bit CRC 校验
//! - 24-bit D1（压力）与 D2（温度）ADC 解析
//! - 一阶与低温二阶（`< 20°C` 及 `< -15°C`）精确温度/气压补偿
//! - 国际标准大气（ISA 1993）气压高度换算 `pressure_to_altitude_m(pa, qnh_pa)`

// ============================================================================
// SPI / I2C 命令常量与过采样率配置
// ============================================================================

pub const CMD_RESET: u8 = 0x1E;
pub const CMD_ADC_READ: u8 = 0x00;
pub const CMD_PROM_BASE: u8 = 0xA0;

pub const CMD_CONVERT_D1_256: u8 = 0x40;
pub const CMD_CONVERT_D1_512: u8 = 0x42;
pub const CMD_CONVERT_D1_1024: u8 = 0x44;
pub const CMD_CONVERT_D1_2048: u8 = 0x46;
pub const CMD_CONVERT_D1_4096: u8 = 0x48;

pub const CMD_CONVERT_D2_256: u8 = 0x50;
pub const CMD_CONVERT_D2_512: u8 = 0x52;
pub const CMD_CONVERT_D2_1024: u8 = 0x54;
pub const CMD_CONVERT_D2_2048: u8 = 0x56;
pub const CMD_CONVERT_D2_4096: u8 = 0x58;

/// 国际标准海平面气压（Pa）
pub const STANDARD_SEA_LEVEL_PA: f32 = 101_325.0;

/// MS5611 过采样率（OSR）挡位与手册最大转换时间（微秒）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Ms5611Osr {
    Osr256,
    Osr512,
    Osr1024,
    Osr2048,
    Osr4096,
}

impl Ms5611Osr {
    pub const fn d1_cmd(self) -> u8 {
        match self {
            Self::Osr256 => CMD_CONVERT_D1_256,
            Self::Osr512 => CMD_CONVERT_D1_512,
            Self::Osr1024 => CMD_CONVERT_D1_1024,
            Self::Osr2048 => CMD_CONVERT_D1_2048,
            Self::Osr4096 => CMD_CONVERT_D1_4096,
        }
    }

    pub const fn d2_cmd(self) -> u8 {
        match self {
            Self::Osr256 => CMD_CONVERT_D2_256,
            Self::Osr512 => CMD_CONVERT_D2_512,
            Self::Osr1024 => CMD_CONVERT_D2_1024,
            Self::Osr2048 => CMD_CONVERT_D2_2048,
            Self::Osr4096 => CMD_CONVERT_D2_4096,
        }
    }

    /// 手册最大转换耗时（含安全裕量，微秒）
    pub const fn conversion_time_us(self) -> u32 {
        match self {
            Self::Osr256 => 700,
            Self::Osr512 => 1_300,
            Self::Osr1024 => 2_500,
            Self::Osr2048 => 4_800,
            Self::Osr4096 => 9_500,
        }
    }
}

/// 生成 PROM 读取命令字节（`index in 0..8`）
#[inline(always)]
pub const fn prom_read_cmd(index: u8) -> u8 {
    CMD_PROM_BASE + ((index & 0x07) << 1)
}

/// 解析 3 字节大端 24-bit ADC 原始值
#[inline(always)]
pub const fn parse_adc_24(bytes: &[u8; 3]) -> u32 {
    ((bytes[0] as u32) << 16) | ((bytes[1] as u32) << 8) | (bytes[2] as u32)
}

/// 经二阶温度补偿后的 MS5611 物理输出
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct Ms5611Reading {
    /// 绝对气压（Pa，1 mbar = 100 Pa）
    pub pressure_pa: f32,
    /// 补偿后温度（°C）
    pub temp_c: f32,
    /// 定点气压（1 Pa / 0.01 mbar 原始整型输出，便于与手册测试向量逐位比对）
    pub pressure_centimbar: i32,
    /// 定点温度（0.01 °C 原始整型输出）
    pub temp_centic: i32,
}

/// MS5611 出厂 128-bit PROM 标定参数表
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Ms5611Prom {
    /// 原始 8 个 16-bit 字：`[0]=厂商保留, [1..=6]=C1..C6, [7]=CRC4`
    pub raw: [u16; 8],
}

impl Ms5611Prom {
    pub const fn from_raw(raw: [u16; 8]) -> Self {
        Self { raw }
    }

    /// 仅由 `C1..C6` 构造（适用于单元测试与离线标定向量）
    pub const fn from_c1_c6(c1: u16, c2: u16, c3: u16, c4: u16, c5: u16, c6: u16) -> Self {
        Self {
            raw: [0, c1, c2, c3, c4, c5, c6, 0],
        }
    }

    #[inline(always)]
    pub const fn c1(&self) -> u16 {
        self.raw[1]
    }
    #[inline(always)]
    pub const fn c2(&self) -> u16 {
        self.raw[2]
    }
    #[inline(always)]
    pub const fn c3(&self) -> u16 {
        self.raw[3]
    }
    #[inline(always)]
    pub const fn c4(&self) -> u16 {
        self.raw[4]
    }
    #[inline(always)]
    pub const fn c5(&self) -> u16 {
        self.raw[5]
    }
    #[inline(always)]
    pub const fn c6(&self) -> u16 {
        self.raw[6]
    }

    /// TE Connectivity AN520 官方 4-bit CRC 校验（同时过滤全 0 / 全 0xFFFF 总线故障）
    pub fn verify_crc4(&self) -> bool {
        let all_zero = self.raw[1..7].iter().all(|&w| w == 0);
        let all_ff = self.raw[1..7].iter().all(|&w| w == 0xFFFF);
        if all_zero || all_ff {
            return false;
        }
        let crc_read = self.raw[7] & 0x000F;
        let mut prom = self.raw;
        prom[7] &= 0xFF00;
        let mut n_rem: u16 = 0;
        for cnt in 0..16usize {
            if (cnt & 1) == 1 {
                n_rem ^= prom[cnt >> 1] & 0x00FF;
            } else {
                n_rem ^= prom[cnt >> 1] >> 8;
            }
            for _ in 0..8 {
                if (n_rem & 0x8000) != 0 {
                    n_rem = (n_rem << 1) ^ 0x3000;
                } else {
                    n_rem <<= 1;
                }
            }
        }
        let crc_calc = (n_rem >> 12) & 0x000F;
        crc_calc == crc_read
    }

    /// 执行 TE Connectivity 官方二阶温度补偿算法，将 `(D1, D2)` 转换为气压（Pa）与温度（°C）
    pub fn compensate(&self, d1: u32, d2: u32) -> Ms5611Reading {
        let c1 = self.raw[1] as i64;
        let c2 = self.raw[2] as i64;
        let c3 = self.raw[3] as i64;
        let c4 = self.raw[4] as i64;
        let c5 = self.raw[5] as i64;
        let c6 = self.raw[6] as i64;

        let d1_i64 = d1 as i64;
        let d2_i64 = d2 as i64;

        // 一阶温度与压力补偿
        let dt = d2_i64 - (c5 << 8);
        let mut temp = 2000 + (dt * c6) / (1i64 << 23);

        let mut off = (c2 << 16) + (c4 * dt) / (1i64 << 7);
        let mut sens = (c1 << 15) + (c3 * dt) / (1i64 << 8);

        // 二阶低温非线性补偿（TEMP < 20.00 °C 及 TEMP < -15.00 °C）
        let mut t2: i64 = 0;
        let mut off2: i64 = 0;
        let mut sens2: i64 = 0;

        if temp < 2000 {
            t2 = (dt * dt) / (1i64 << 31);
            let t_diff = temp - 2000;
            let t_diff2 = t_diff * t_diff;
            off2 = (5 * t_diff2) / 2;
            sens2 = (5 * t_diff2) / 4;

            if temp < -1500 {
                let t_low = temp + 1500;
                let t_low2 = t_low * t_low;
                off2 += 7 * t_low2;
                sens2 += (11 * t_low2) / 2;
            }
        }

        temp -= t2;
        off -= off2;
        sens -= sens2;

        // P 单位：0.01 mbar = 1 Pa
        let p = ((d1_i64 * sens) / (1i64 << 21) - off) / (1i64 << 15);

        Ms5611Reading {
            pressure_pa: p as f32,
            temp_c: (temp as f32) * 0.01,
            pressure_centimbar: p as i32,
            temp_centic: temp as i32,
        }
    }
}

// ============================================================================
// 纯 no_std 零依赖高精度 ln/exp 与国际标准大气（ISA）气压高度公式
// ============================================================================

/// 纯安全 `no_std` 双精度自然对数（覆盖正有限正规浮点数，相对误差 < 1e-12）
fn ln_f64(x: f64) -> f64 {
    const SQRT_2: f64 = core::f64::consts::SQRT_2;
    const LN_2: f64 = core::f64::consts::LN_2;

    let bits = x.to_bits();
    let mut exp = (((bits >> 52) & 0x7FF) as i64) - 1023;
    let mut m = f64::from_bits((bits & 0x000F_FFFF_FFFF_FFFF) | (1023u64 << 52));

    if m > SQRT_2 {
        m *= 0.5;
        exp += 1;
    }

    // m in [0.7071, 1.4142] -> |t| <= 0.1716, t^2 <= 0.02944
    let t = (m - 1.0) / (m + 1.0);
    let t2 = t * t;
    let mut term = t;
    let mut sum = t;
    // 2 * (t + t^3/3 + t^5/5 + ... + t^13/13)
    for denom in [3.0, 5.0, 7.0, 9.0, 11.0, 13.0] {
        term *= t2;
        sum += term / denom;
    }
    (exp as f64) * LN_2 + 2.0 * sum
}

/// 纯安全 `no_std` 双精度指数函数（相对误差 < 1e-13）
fn exp_f64(y: f64) -> f64 {
    const LN_2: f64 = core::f64::consts::LN_2;
    const INV_LN_2: f64 = core::f64::consts::LOG2_E;

    let scaled = y * INV_LN_2;
    let k_i64 = if scaled >= 0.0 {
        (scaled + 0.5) as i64
    } else {
        (scaled - 0.5) as i64
    };
    let k = k_i64.clamp(-500, 500);
    let r = y - (k as f64) * LN_2;

    // |r| <= ln(2)/2 = 0.3466 -> 11 阶泰勒多项式截断误差 < 1e-14
    let mut poly = 1.0;
    let mut term = 1.0;
    for i in 1..=11 {
        term *= r / (i as f64);
        poly += term;
    }

    let pow2 = f64::from_bits(((k + 1023) as u64) << 52);
    poly * pow2
}

/// 国际标准大气压（ISA 1993 对流层）气压高度换算（单位：米）
///
/// 公式：$h = \frac{T_0}{L} \left(1 - \left(\frac{P}{P_{\text{QNH}}}\right)^{\frac{R L}{g_0}}\right)$，
/// 其中 $T_0/L = 44330.769\text{ m}$，$R L / g_0 = 0.19026324$。
pub fn pressure_to_altitude_m(pa: f32, qnh_pa: f32) -> f32 {
    if !pa.is_finite() || !qnh_pa.is_finite() || pa <= 0.0 || qnh_pa <= 0.0 {
        return 0.0;
    }
    let ratio = (pa as f64) / (qnh_pa as f64);
    if !(1e-6..=1e6).contains(&ratio) {
        return 0.0;
    }
    const T0_OVER_L: f64 = 288.15 / 0.0065; // 44330.76923076923 m
    const ISA_EXP: f64 = (287.05287 * 0.0065) / 9.80665; // 0.1902632365...
    let p_pow = exp_f64(ISA_EXP * ln_f64(ratio));
    (T0_OVER_L * (1.0 - p_pow)) as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ms5611_official_datasheet_test_vector() {
        // TE Connectivity MS5611-01BA03 数据手册官方标准测试向量（Page 8）
        let prom = Ms5611Prom::from_c1_c6(40127, 36924, 23317, 23282, 33464, 28165);
        let reading = prom.compensate(9_085_466, 8_569_150);

        assert_eq!(reading.temp_centic, 2007);
        assert_eq!(reading.pressure_centimbar, 100_009);
        assert!(
            (reading.temp_c - 20.07).abs() < 1e-4,
            "temp_c={}",
            reading.temp_c
        );
        assert!(
            (reading.pressure_pa - 100_009.0).abs() < 1e-2,
            "pressure_pa={}",
            reading.pressure_pa
        );
    }

    #[test]
    fn ms5611_second_order_cold_temperature_branches() {
        let prom = Ms5611Prom::from_c1_c6(40127, 36924, 23317, 23282, 33464, 28165);

        // 低温分支 1（< 20°C 且 >= -15°C）：
        // dT = 7_971_091 - 8_566_784 = -595_693 -> 一阶 TEMP = 0 (0.00°C), T2 = 165 -> 补偿后 -1.65°C
        let r_cold = prom.compensate(9_000_000, 7_971_091);
        assert_eq!(r_cold.temp_centic, -165);
        assert!(
            (r_cold.temp_c - (-1.65)).abs() < 1e-4,
            "temp={}",
            r_cold.temp_c
        );
        assert!(r_cold.pressure_pa > 80_000.0 && r_cold.pressure_pa < 120_000.0);

        // 低温分支 2（< -15°C）：
        // dT = 7_226_475 - 8_566_784 = -1_340_309 -> 一阶 TEMP = -2500 (-25.00°C), T2 = 836 -> 补偿后 -33.36°C
        let r_arctic = prom.compensate(9_000_000, 7_226_475);
        assert_eq!(r_arctic.temp_centic, -3336);
        assert!(
            (r_arctic.temp_c - (-33.36)).abs() < 1e-4,
            "temp={}",
            r_arctic.temp_c
        );
        assert!(r_arctic.pressure_pa > 80_000.0 && r_arctic.pressure_pa < 120_000.0);
    }

    #[test]
    fn ms5611_prom_crc4_validation() {
        // 构造带合法 CRC4 的 PROM 并验证单比特翻转可被检出
        let mut raw = [0x0123u16, 40127, 36924, 23317, 23282, 33464, 28165, 0xAB00];
        let mut n_rem: u16 = 0;
        for cnt in 0..16usize {
            if (cnt & 1) == 1 {
                n_rem ^= raw[cnt >> 1] & 0x00FF;
            } else {
                n_rem ^= raw[cnt >> 1] >> 8;
            }
            for _ in 0..8 {
                if (n_rem & 0x8000) != 0 {
                    n_rem = (n_rem << 1) ^ 0x3000;
                } else {
                    n_rem <<= 1;
                }
            }
        }
        raw[7] |= (n_rem >> 12) & 0x000F;

        let prom = Ms5611Prom::from_raw(raw);
        assert!(prom.verify_crc4());

        let mut bad = raw;
        bad[3] ^= 0x0001;
        assert!(!Ms5611Prom::from_raw(bad).verify_crc4());
        assert!(!Ms5611Prom::from_raw([0; 8]).verify_crc4());
    }

    #[test]
    fn isa_altitude_matches_standard_atmosphere_table() {
        assert!(pressure_to_altitude_m(STANDARD_SEA_LEVEL_PA, STANDARD_SEA_LEVEL_PA).abs() < 1e-3);

        // ISA 1000 m 标准气压 = 89874.6 Pa
        let alt_1000 = pressure_to_altitude_m(89_874.6, STANDARD_SEA_LEVEL_PA);
        assert!((alt_1000 - 1000.0).abs() < 0.5, "alt_1000={alt_1000}");

        // ISA 5000 m 标准气压 = 54019.9 Pa
        let alt_5000 = pressure_to_altitude_m(54_019.9, STANDARD_SEA_LEVEL_PA);
        assert!((alt_5000 - 5000.0).abs() < 1.5, "alt_5000={alt_5000}");

        // 异常输入安全返回 0
        assert_eq!(pressure_to_altitude_m(0.0, STANDARD_SEA_LEVEL_PA), 0.0);
        assert_eq!(pressure_to_altitude_m(f32::NAN, STANDARD_SEA_LEVEL_PA), 0.0);
    }

    #[test]
    fn parse_adc_24_big_endian() {
        assert_eq!(parse_adc_24(&[0x8A, 0xA1, 0xDA]), 9_085_402);
    }
}
