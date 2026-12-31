//! `RustPilotWasmVm` 单元测试。

mod host;
mod scripts;
mod semantics;
mod traps;

use rp_bus::{BatteryStatus, TimestampUs, VehicleState};

use crate::ScriptReadSnapshot;

pub(super) fn snap_with_batt(v: f32) -> ScriptReadSnapshot {
    ScriptReadSnapshot {
        now: TimestampUs(2_500_000),
        state: VehicleState::default(),
        battery: BatteryStatus {
            voltage_v: v,
            healthy: true,
            ..Default::default()
        },
        armed: true,
        wind_ne_mps: [0.0; 2],
        rangefinder_m: 0.0,
        adsb_threat_level: 0,
    }
}

pub(super) fn snap_with_roll(roll_rad: f32) -> ScriptReadSnapshot {
    let mut state = VehicleState::default();
    // 构造纯滚转单位四元数 q = [cos(r/2), sin(r/2), 0, 0]
    let half = roll_rad * 0.5;
    let sr = (half as f64).sin() as f32;
    let cr = (half as f64).cos() as f32;
    state.att_b2n.wxyz = [cr, sr, 0.0, 0.0];
    ScriptReadSnapshot {
        now: TimestampUs(1_000_000),
        state,
        battery: BatteryStatus {
            voltage_v: 24.0,
            healthy: true,
            ..Default::default()
        },
        armed: true,
        wind_ne_mps: [0.0; 2],
        rangefinder_m: 0.0,
        adsb_threat_level: 0,
    }
}
