//! R08：串口编号；R10：IMU 编号 / 方向 / 采样率；R11：CAN 总线唯一性。

use std::collections::BTreeSet;

use super::Claims;
use crate::schema::BoardSpec;

/// 与 `rp_drivers::SensorRotation` 一一对应的 ArduPilot 方向名。
const ROTATIONS: &[&str] = &[
    "NONE",
    "YAW_45",
    "YAW_90",
    "YAW_135",
    "YAW_180",
    "YAW_225",
    "YAW_270",
    "YAW_315",
    "ROLL_180",
    "ROLL_180_YAW_45",
    "ROLL_180_YAW_90",
    "ROLL_180_YAW_135",
    "PITCH_180",
    "ROLL_180_YAW_225",
    "ROLL_180_YAW_270",
    "ROLL_180_YAW_315",
    "ROLL_90",
    "ROLL_90_YAW_45",
    "ROLL_90_YAW_90",
    "ROLL_90_YAW_135",
    "ROLL_270",
    "ROLL_270_YAW_45",
    "ROLL_270_YAW_90",
    "ROLL_270_YAW_135",
    "PITCH_90",
    "PITCH_270",
    "PITCH_180_YAW_90",
    "PITCH_180_YAW_270",
];

pub(super) fn check(spec: &BoardSpec, errors: &mut Vec<String>) {
    let mut serials = BTreeSet::new();
    for uart in &spec.uart {
        let index = uart.ap_serial_index;
        if index > 9 {
            errors.push(format!("[R08] SERIAL{index} is outside 0..=9"));
        }
        if !serials.insert(index) {
            errors.push(format!(
                "[R08] SERIAL{index} assigned twice ({})",
                uart.periph
            ));
        }
    }

    let mut imu_ids = BTreeSet::new();
    for imu in &spec.imu {
        if !imu_ids.insert(imu.id) {
            errors.push(format!("[R10] IMU id {} assigned twice", imu.id));
        }
        let known = imu
            .rotation
            .strip_prefix("ROTATION_")
            .is_some_and(|name| ROTATIONS.contains(&name));
        if !known {
            errors.push(format!(
                "[R10] IMU{} has unknown rotation `{}`",
                imu.id, imu.rotation
            ));
        }
        if imu.sample_rate_hz == 0 {
            errors.push(format!("[R10] IMU{} sample_rate_hz must be > 0", imu.id));
        }
    }

    let mut indexes = BTreeSet::new();
    let mut periphs = Claims::default();
    for can in &spec.can {
        if !indexes.insert(can.index) {
            errors.push(format!("[R11] CAN index {} assigned twice", can.index));
        }
        periphs.claim(
            errors,
            "[R11] CAN peripheral",
            &can.periph,
            format!("CAN index {}", can.index),
        );
    }
}
