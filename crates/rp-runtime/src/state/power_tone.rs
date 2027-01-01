//! Power rail readings, ADC scaling and buzzer tone patterns.

use rp_bus::{BatteryStatus, TimestampUs};

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct PowerReadings {
    pub batt_voltage_v: f32,
    pub batt_current_a: f32,
    pub vdd_5v_v: f32,
    pub vdd_3v3_v: f32,
    pub vservo_v: f32,
    pub batt_healthy: bool,
    pub timestamp_us: u64,
}
impl PowerReadings {
    pub const fn zeroed() -> Self {
        Self {
            batt_voltage_v: 0.0,
            batt_current_a: 0.0,
            vdd_5v_v: 0.0,
            vdd_3v3_v: 0.0,
            vservo_v: 0.0,
            batt_healthy: false,
            timestamp_us: 0,
        }
    }
    pub fn to_battery_status(self, low: f32, full: f32) -> BatteryStatus {
        let pct = if !self.batt_healthy || !low.is_finite() || !full.is_finite() || full <= low {
            0
        } else {
            let voltage = if self.batt_voltage_v.is_finite() {
                self.batt_voltage_v
            } else {
                low
            };
            (((voltage - low) / (full - low)).clamp(0.0, 1.0) * 100.0 + 0.5) as u8
        };
        BatteryStatus {
            timestamp: TimestampUs(self.timestamp_us),
            voltage_v: self.batt_voltage_v,
            current_a: self.batt_current_a,
            remaining_pct: pct,
            healthy: self.batt_healthy,
        }
    }
}
/// `(empty, full)` voltages for the voltage derived remaining percentage.
///
/// Empty is `BATT_CRT_VOLT`, so 0 % only appears at the critical threshold and the
/// percentage never escalates a low battery to critical early. Full is the LiPo charge
/// voltage (4.2 V per cell) for the cell count implied by `BATT_LOW_VOLT` (3.6 V per cell).
pub fn battery_voltage_range(low_volt: f32, crt_volt: f32) -> (f32, f32) {
    let low = if low_volt.is_finite() && low_volt > 0.0 {
        low_volt
    } else {
        21.6
    };
    let empty = if crt_volt.is_finite() && crt_volt > 0.0 && crt_volt < low {
        crt_volt
    } else {
        low
    };
    let cells = libm::roundf(low / 3.6).max(1.0);
    let full = (cells * 4.2).max(low + 0.1).max(empty + 0.1);
    (empty, full)
}
impl Default for PowerReadings {
    fn default() -> Self {
        Self::zeroed()
    }
}
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct PowerCalibration {
    pub volt_mult: f32,
    pub amp_per_volt: f32,
    pub amp_offset_v: f32,
}
impl PowerCalibration {
    pub const fn const_default() -> Self {
        Self {
            volt_mult: 18.0,
            amp_per_volt: 24.0,
            amp_offset_v: 0.0,
        }
    }
}
impl Default for PowerCalibration {
    fn default() -> Self {
        Self::const_default()
    }
}
pub const ADC_VREF_V: f32 = 3.3;
pub const ADC_MAX_COUNTS: f32 = 4095.0;
pub const VDD_5V_DIVIDER_SCALE: f32 = 2.0;
pub const VDD_3V3_DIVIDER_SCALE: f32 = 2.0;
pub const VSERVO_DIVIDER_SCALE: f32 = 3.0;
pub const LPF_ALPHA: f32 = 0.15;
pub const fn power_raw_to_volts(raw: u16, scale: f32) -> f32 {
    raw as f32 * ADC_VREF_V / ADC_MAX_COUNTS * scale
}
pub fn power_lpf_step(prev: f32, raw: f32) -> f32 {
    prev + (raw - prev) * LPF_ALPHA
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TonePattern {
    Startup,
    Arming,
    Disarm,
    CalSuccess,
    CalFail,
    SafetyToggle,
    FailsafeWarn,
}
pub type ToneNote = (u32, u64);
pub const fn tone_notes(p: TonePattern) -> &'static [ToneNote] {
    match p {
        TonePattern::Startup => &[
            (523, 80),
            (0, 20),
            (659, 80),
            (0, 20),
            (784, 80),
            (0, 20),
            (1047, 160),
            (0, 40),
            (784, 80),
            (0, 20),
            (1047, 240),
        ],
        TonePattern::Arming => &[(1976, 120), (0, 40), (2637, 420)],
        TonePattern::Disarm => &[(1568, 100), (0, 30), (1175, 100), (0, 30), (784, 220)],
        TonePattern::CalSuccess => &[(1047, 90), (0, 25), (1319, 90), (0, 25), (1568, 180)],
        TonePattern::CalFail => &[(440, 140), (0, 50), (330, 260)],
        TonePattern::SafetyToggle => &[(1760, 70), (0, 30), (2093, 110)],
        TonePattern::FailsafeWarn => &[
            (2400, 120),
            (0, 40),
            (1200, 120),
            (0, 40),
            (2400, 120),
            (0, 40),
            (1200, 180),
        ],
    }
}
