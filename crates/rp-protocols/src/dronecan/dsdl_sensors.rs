//! 传感器消息编解码：GNSS `Fix2`、磁力计、静压与电池信息。

use rp_bus::TimestampUs;

use super::dsdl::{
    dsdl_decode_scalar, dsdl_encode_scalar, f16_to_f32, f32_to_f16, sign_extend_i64,
};

/// `uavcan.equipment.gnss.Fix2`（DTID `1063`）解码快照
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DroneCanGnssFix2 {
    pub rx_timestamp: TimestampUs,
    pub source_node_id: u8,
    pub gnss_timestamp_us: u64,
    pub gnss_time_standard: u8,
    pub num_leap_seconds: u8,
    /// 经度（1e-8 度）
    pub longitude_deg_1e8: i64,
    /// 纬度（1e-8 度）
    pub latitude_deg_1e8: i64,
    pub height_ellipsoid_mm: i32,
    pub height_msl_mm: i32,
    pub ned_velocity_mps: [f32; 3],
    pub sats_used: u8,
    /// 0=NO_FIX, 1=TIME_ONLY, 2=2D_FIX, 3=3D_FIX
    pub status: u8,
    pub mode: u8,
    pub sub_mode: u8,
    pub pdop: f32,
}

impl DroneCanGnssFix2 {
    /// 编码为官方 `Fix2` DSDL 载荷（无协方差/ECEF 尾部数组，固定 50 字节），便于测试与回环验证
    pub fn encode(&self, out: &mut [u8; 50]) -> usize {
        *out = [0u8; 50];
        dsdl_encode_scalar(
            out,
            0,
            56,
            self.rx_timestamp.as_u64() & 0x00FF_FFFF_FFFF_FFFF,
        );
        dsdl_encode_scalar(out, 56, 56, self.gnss_timestamp_us & 0x00FF_FFFF_FFFF_FFFF);
        dsdl_encode_scalar(out, 112, 3, (self.gnss_time_standard & 0x07) as u64);
        // bits 115..128: void13
        dsdl_encode_scalar(out, 128, 8, self.num_leap_seconds as u64);
        dsdl_encode_scalar(
            out,
            136,
            37,
            (self.longitude_deg_1e8 as u64) & 0x1F_FFFF_FFFF,
        );
        dsdl_encode_scalar(
            out,
            173,
            37,
            (self.latitude_deg_1e8 as u64) & 0x1F_FFFF_FFFF,
        );
        dsdl_encode_scalar(
            out,
            210,
            27,
            (self.height_ellipsoid_mm as u64) & 0x07FF_FFFF,
        );
        dsdl_encode_scalar(out, 237, 27, (self.height_msl_mm as u64) & 0x07FF_FFFF);
        dsdl_encode_scalar(out, 264, 32, self.ned_velocity_mps[0].to_bits() as u64);
        dsdl_encode_scalar(out, 296, 32, self.ned_velocity_mps[1].to_bits() as u64);
        dsdl_encode_scalar(out, 328, 32, self.ned_velocity_mps[2].to_bits() as u64);
        dsdl_encode_scalar(out, 360, 6, (self.sats_used & 0x3F) as u64);
        dsdl_encode_scalar(out, 366, 2, (self.status & 0x03) as u64);
        dsdl_encode_scalar(out, 368, 4, (self.mode & 0x0F) as u64);
        dsdl_encode_scalar(out, 372, 6, (self.sub_mode & 0x3F) as u64);
        // covariance len = 0 (6 bits at 378..384)
        dsdl_encode_scalar(out, 378, 6, 0);
        // pdop (float16 at bit 384..400 = bytes 48..50)
        dsdl_encode_scalar(out, 384, 16, f32_to_f16(self.pdop) as u64);
        50
    }

    pub fn decode(payload: &[u8], source_node_id: u8, rx_timestamp: TimestampUs) -> Option<Self> {
        // 最小载荷（无 covariance 与 ecef）：48 + 2 (pdop) = 50 字节
        if payload.len() < 50 {
            return None;
        }
        let gnss_timestamp_us = dsdl_decode_scalar(payload, 56, 56);
        let gnss_time_standard = dsdl_decode_scalar(payload, 112, 3) as u8;
        let num_leap_seconds = dsdl_decode_scalar(payload, 128, 8) as u8;
        let longitude_deg_1e8 = sign_extend_i64(dsdl_decode_scalar(payload, 136, 37), 37);
        let latitude_deg_1e8 = sign_extend_i64(dsdl_decode_scalar(payload, 173, 37), 37);
        let height_ellipsoid_mm = sign_extend_i64(dsdl_decode_scalar(payload, 210, 27), 27) as i32;
        let height_msl_mm = sign_extend_i64(dsdl_decode_scalar(payload, 237, 27), 27) as i32;
        let vn = f32::from_bits(dsdl_decode_scalar(payload, 264, 32) as u32);
        let ve = f32::from_bits(dsdl_decode_scalar(payload, 296, 32) as u32);
        let vd = f32::from_bits(dsdl_decode_scalar(payload, 328, 32) as u32);
        let sats_used = dsdl_decode_scalar(payload, 360, 6) as u8;
        let status = dsdl_decode_scalar(payload, 366, 2) as u8;
        let mode = dsdl_decode_scalar(payload, 368, 4) as u8;
        let sub_mode = dsdl_decode_scalar(payload, 372, 6) as u8;
        let cov_len = dsdl_decode_scalar(payload, 378, 6) as usize;
        let pdop_bit = 384 + cov_len * 16;
        if payload.len() * 8 < pdop_bit + 16 {
            return None;
        }
        let pdop = f16_to_f32(dsdl_decode_scalar(payload, pdop_bit, 16) as u16);

        Some(Self {
            rx_timestamp,
            source_node_id,
            gnss_timestamp_us,
            gnss_time_standard,
            num_leap_seconds,
            longitude_deg_1e8,
            latitude_deg_1e8,
            height_ellipsoid_mm,
            height_msl_mm,
            ned_velocity_mps: [vn, ve, vd],
            sats_used,
            status,
            mode,
            sub_mode,
            pdop,
        })
    }
}

/// `uavcan.equipment.ahrs.MagneticFieldStrength`（DTID `1001`，3× IEEE754 float16 -> Gauss / μT）
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DroneCanMag {
    pub rx_timestamp: TimestampUs,
    pub source_node_id: u8,
    /// 三轴磁场强度（Gauss）
    pub magnetic_field_ga: [f32; 3],
}

impl DroneCanMag {
    /// 转换为微特斯拉（μT，1 Gauss = 100 μT）
    #[inline]
    pub fn magnetic_field_ut(&self) -> [f32; 3] {
        [
            self.magnetic_field_ga[0] * 100.0,
            self.magnetic_field_ga[1] * 100.0,
            self.magnetic_field_ga[2] * 100.0,
        ]
    }

    pub fn encode_ga(ga: [f32; 3]) -> [u8; 6] {
        let mut buf = [0u8; 6];
        buf[0..2].copy_from_slice(&f32_to_f16(ga[0]).to_le_bytes());
        buf[2..4].copy_from_slice(&f32_to_f16(ga[1]).to_le_bytes());
        buf[4..6].copy_from_slice(&f32_to_f16(ga[2]).to_le_bytes());
        buf
    }

    pub fn decode(payload: &[u8], source_node_id: u8, rx_timestamp: TimestampUs) -> Option<Self> {
        if payload.len() < 6 {
            return None;
        }
        let gx = f16_to_f32(u16::from_le_bytes([payload[0], payload[1]]));
        let gy = f16_to_f32(u16::from_le_bytes([payload[2], payload[3]]));
        let gz = f16_to_f32(u16::from_le_bytes([payload[4], payload[5]]));
        Some(Self {
            rx_timestamp,
            source_node_id,
            magnetic_field_ga: [gx, gy, gz],
        })
    }
}

/// `uavcan.equipment.air_data.StaticPressure`（DTID `1028`，f32 Pa + f16 方差）
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DroneCanStaticPressure {
    pub rx_timestamp: TimestampUs,
    pub source_node_id: u8,
    pub static_pressure_pa: f32,
    pub static_pressure_variance: f32,
}

impl DroneCanStaticPressure {
    pub fn encode(pressure_pa: f32, variance: f32) -> [u8; 6] {
        let mut buf = [0u8; 6];
        buf[0..4].copy_from_slice(&pressure_pa.to_le_bytes());
        buf[4..6].copy_from_slice(&f32_to_f16(variance).to_le_bytes());
        buf
    }

    pub fn decode(payload: &[u8], source_node_id: u8, rx_timestamp: TimestampUs) -> Option<Self> {
        if payload.len() < 6 {
            return None;
        }
        let static_pressure_pa =
            f32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
        let static_pressure_variance = f16_to_f32(u16::from_le_bytes([payload[4], payload[5]]));
        Some(Self {
            rx_timestamp,
            source_node_id,
            static_pressure_pa,
            static_pressure_variance,
        })
    }
}

/// `uavcan.equipment.power.BatteryInfo`（DTID `1092`）解码快照
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DroneCanBatteryInfo {
    pub rx_timestamp: TimestampUs,
    pub source_node_id: u8,
    pub temperature_k: f32,
    pub voltage_v: f32,
    pub current_a: f32,
    pub average_power_10sec_w: f32,
    pub remaining_capacity_wh: f32,
    pub full_charge_capacity_wh: f32,
    pub hours_to_full_charge: f32,
    pub status_flags: u16,
    pub state_of_health_pct: u8,
    pub remaining_pct: u8,
    pub state_of_charge_pct_stdev: u8,
    pub battery_id: u8,
    pub model_instance_id: u32,
}

impl DroneCanBatteryInfo {
    /// 编码为 23 字节 `BatteryInfo` DSDL 载荷（不含可选 `model_name`）
    pub fn encode(&self, out: &mut [u8; 23]) -> usize {
        *out = [0u8; 23];
        dsdl_encode_scalar(out, 0, 16, f32_to_f16(self.temperature_k) as u64);
        dsdl_encode_scalar(out, 16, 16, f32_to_f16(self.voltage_v) as u64);
        dsdl_encode_scalar(out, 32, 16, f32_to_f16(self.current_a) as u64);
        dsdl_encode_scalar(out, 48, 16, f32_to_f16(self.average_power_10sec_w) as u64);
        dsdl_encode_scalar(out, 64, 16, f32_to_f16(self.remaining_capacity_wh) as u64);
        dsdl_encode_scalar(out, 80, 16, f32_to_f16(self.full_charge_capacity_wh) as u64);
        dsdl_encode_scalar(out, 96, 16, f32_to_f16(self.hours_to_full_charge) as u64);
        dsdl_encode_scalar(out, 112, 11, (self.status_flags & 0x07FF) as u64);
        dsdl_encode_scalar(out, 123, 7, (self.state_of_health_pct & 0x7F) as u64);
        dsdl_encode_scalar(out, 130, 7, (self.remaining_pct & 0x7F) as u64);
        dsdl_encode_scalar(out, 137, 7, (self.state_of_charge_pct_stdev & 0x7F) as u64);
        dsdl_encode_scalar(out, 144, 8, self.battery_id as u64);
        dsdl_encode_scalar(out, 152, 32, self.model_instance_id as u64);
        23
    }

    pub fn decode(payload: &[u8], source_node_id: u8, rx_timestamp: TimestampUs) -> Option<Self> {
        if payload.len() < 23 {
            return None;
        }
        Some(Self {
            rx_timestamp,
            source_node_id,
            temperature_k: f16_to_f32(dsdl_decode_scalar(payload, 0, 16) as u16),
            voltage_v: f16_to_f32(dsdl_decode_scalar(payload, 16, 16) as u16),
            current_a: f16_to_f32(dsdl_decode_scalar(payload, 32, 16) as u16),
            average_power_10sec_w: f16_to_f32(dsdl_decode_scalar(payload, 48, 16) as u16),
            remaining_capacity_wh: f16_to_f32(dsdl_decode_scalar(payload, 64, 16) as u16),
            full_charge_capacity_wh: f16_to_f32(dsdl_decode_scalar(payload, 80, 16) as u16),
            hours_to_full_charge: f16_to_f32(dsdl_decode_scalar(payload, 96, 16) as u16),
            status_flags: dsdl_decode_scalar(payload, 112, 11) as u16,
            state_of_health_pct: dsdl_decode_scalar(payload, 123, 7) as u8,
            remaining_pct: dsdl_decode_scalar(payload, 130, 7) as u8,
            state_of_charge_pct_stdev: dsdl_decode_scalar(payload, 137, 7) as u8,
            battery_id: dsdl_decode_scalar(payload, 144, 8) as u8,
            model_instance_id: dsdl_decode_scalar(payload, 152, 32) as u32,
        })
    }
}
