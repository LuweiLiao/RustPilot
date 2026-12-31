//! TE Connectivity MS4525DO I2C 差压空速计编解码（`0x28`, 14-bit 差压 + 11-bit 温度 + IAS）。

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
    let dp_psi = (((raw_pressure as f32) - COUNTS_10PCT) * (p_max - p_min)) / COUNTS_80PCT + p_min;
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

#[cfg(test)]
mod tests {
    use crate::airspeed::ms4525do;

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
}
