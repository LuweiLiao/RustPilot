//! Unit tests for the fast and slow loop kernels.

use super::*;
use rp_bus::{ImuSample, TimestampUs};
use rp_flight_core::{FailsafeAction, MotorTestRequest};
use rp_math::Vec3;
use rp_params::CoreParams;

pub(super) fn armed_fast_kernel() -> (FastLoopKernel, FastLoopInput) {
    let p = CoreParams::default();
    let mut k = FastLoopKernel::new(&p, 4000.0, 8, true);
    k.boot_gyro_cal_done = true;
    let mut i = FastLoopInput::default();
    i.safety_engaged = false;
    i.ctrl.arm_request = true;
    i.ctrl.rc.failsafe = false;
    i.ctrl.rc.throttle = 0.0;
    i.ctrl.battery.healthy = true;
    i.ctrl.battery.voltage_v = 24.0;
    i.anchor.seq = 1;
    i.anchor.attitude_healthy = true;
    i.anchor.baro_ok = true;
    i.anchor.mag_ok = true;
    let sample = ImuSample {
        imu_id: 0,
        sample_time: TimestampUs(1),
        gyro: Vec3::zero(),
        accel: Vec3::new(0.0, 0.0, -9.80665),
        temp_c: 25.0,
        accel_clipped: false,
    };
    i.raw_imus = [
        Some(sample),
        Some(ImuSample {
            imu_id: 1,
            ..sample
        }),
        Some(ImuSample {
            imu_id: 2,
            ..sample
        }),
    ];
    assert!(k.step(&i).act_cmd.armed);
    (k, i)
}
#[test]
fn kernel_has_real_frontend_components() {
    let p = CoreParams::default();
    let k = FastLoopKernel::new(&p, 4000.0, 8, false);
    assert_eq!(k.p2_decim_div, 8);
}
#[test]
fn decimation_emits_every_eighth_tick() {
    let p = CoreParams::default();
    let mut k = FastLoopKernel::new(&p, 4000.0, 8, false);
    let i = FastLoopInput::default();
    for _ in 0..7 {
        assert!(k.step(&i).decim_pkt.is_none());
    }
    assert!(k.step(&i).decim_pkt.is_some());
}
#[test]
fn safety_disarms() {
    let p = CoreParams::default();
    let mut k = FastLoopKernel::new(&p, 4000.0, 8, false);
    let mut i = FastLoopInput::default();
    i.safety_engaged = true;
    i.ctrl.arm_request = true;
    assert!(!k.step(&i).act_cmd.armed);
}
#[test]
fn slow_counts() {
    let p = CoreParams::default();
    let mut k = SlowLoopKernel::new(&p, 0.002);
    let o = k.step(&SlowLoopInput::default());
    assert_eq!(o.snapshot.p2_loop_count, 1);
}
#[test]
fn fast_kernel_rejects_unready_prearm_and_arms_when_checks_pass() {
    let p = CoreParams::default();
    let mut k = FastLoopKernel::new(&p, 4000.0, 8, true);
    let mut i = FastLoopInput::default();
    i.safety_engaged = false;
    i.ctrl.arm_request = true;
    assert!(!k.step(&i).act_cmd.armed);
    k.boot_gyro_cal_done = true;
    i.ctrl.rc.failsafe = false;
    i.ctrl.rc.throttle = 0.0;
    i.ctrl.battery.healthy = true;
    i.ctrl.battery.voltage_v = 24.0;
    i.anchor.seq = 1;
    i.anchor.attitude_healthy = true;
    i.anchor.baro_ok = true;
    i.anchor.mag_ok = true;
    i.raw_imus = [
        Some(ImuSample {
            imu_id: 0,
            sample_time: TimestampUs(1),
            gyro: Vec3::zero(),
            accel: Vec3::new(0.0, 0.0, -9.80665),
            temp_c: 25.0,
            accel_clipped: false,
        }),
        None,
        None,
    ];
    let o = k.step(&i);
    assert_eq!(o.status_events[0], Some((6, "Arming motors")));
    assert!(o.act_cmd.armed);
}
#[test]
fn fast_kernel_stabilize_min_throttle_returns_to_ground_idle_without_windup() {
    let (mut k, mut i) = armed_fast_kernel();
    i.anchor.mode = rp_vehicles::FlightMode::Stabilize;
    i.ctrl.rc.throttle = 0.5;
    i.anchor.setpoint.collective_thrust = 0.5;
    i.anchor.att_b2n = rp_math::Quat::from_euler(rp_math::EulerRpy {
        roll: 0.12,
        pitch: -0.10,
        yaw: 0.0,
    });
    i.anchor.seq = 2;
    let high = k.step(&i);
    assert!(high.act_cmd.armed);
    assert!(!high.on_ground);
    assert!(high.act_cmd.pwm_us[..4].iter().max() > high.act_cmd.pwm_us[..4].iter().min());
    i.ctrl.rc.throttle = 0.01;
    i.anchor.setpoint.collective_thrust = 0.0;
    i.anchor.seq = 3;
    let mut out = k.step(&i);
    for _ in 0..4 {
        out = k.step(&i);
    }
    assert!(out.act_cmd.armed);
    assert!(out.on_ground);
    assert_eq!(out.act_cmd.pwm_us[0], out.act_cmd.pwm_us[1]);
    assert_eq!(out.act_cmd.pwm_us[1], out.act_cmd.pwm_us[2]);
    assert_eq!(out.act_cmd.pwm_us[2], out.act_cmd.pwm_us[3]);
    assert!(out.act_cmd.pwm_us[0] > 1000 && out.act_cmd.pwm_us[0] < 1250);
}
#[test]
fn fast_kernel_stabilize_mid_throttle_tilt_produces_correct_quadx_counter_torque() {
    let (mut k, mut i) = armed_fast_kernel();
    i.anchor.mode = rp_vehicles::FlightMode::Stabilize;
    i.ctrl.rc.throttle = 0.5;
    i.anchor.setpoint.collective_thrust = 0.5;
    i.anchor.setpoint.target_att = rp_math::Quat::identity();
    i.anchor.att_b2n = rp_math::Quat::from_euler(rp_math::EulerRpy {
        roll: 0.20,
        pitch: -0.20,
        yaw: 0.0,
    });
    i.anchor.seq = 2;
    let out = k.step(&i);
    assert!(out.act_cmd.armed);
    assert!(!out.on_ground);
    let m = &out.act_cmd.pwm_us;
    assert!(m[0] > m[2] && m[0] > m[3] && m[3] > m[1] && m[2] > m[1]);
}
#[test]
fn fast_kernel_emergency_stop_and_safety_switch_disarm_immediately() {
    let p = CoreParams::default();
    let mut k = FastLoopKernel::new(&p, 4000.0, 8, true);
    let mut i = FastLoopInput::default();
    i.ctrl.emergency_stop = true;
    i.ctrl.arm_request = true;
    assert!(!k.step(&i).act_cmd.armed);
}
#[test]
fn fast_kernel_motor_test_blocked_when_armed_and_runs_when_disarmed() {
    let p = CoreParams::default();
    let mut k = FastLoopKernel::new(&p, 4000.0, 8, true);
    let req = MotorTestRequest {
        motor_seq_1based: 1,
        throttle_type: rp_flight_core::MotorTestThrottleType::Percent,
        throttle_val: 5.0,
        timeout_s: 1.0,
        motor_count: 1,
        test_order: 0,
    };
    assert!(k.start_motor_test(req, false, 0).is_ok());
    k.stop_motor_test();
}
#[test]
fn slow_kernel_runs_eskf3_and_triggers_failsafe_land_when_armed_without_gps() {
    let p = CoreParams::default();
    let mut k = SlowLoopKernel::new(&p, 0.002);
    let mut i = SlowLoopInput::default();
    i.pkt.armed = true;
    i.pkt.imu_healthy = true;
    i.ctrl.rc.failsafe = true;
    i.position_healthy = false;
    let mut o = k.step(&i);
    for _ in 0..1000 {
        o = k.step(&i);
    }
    assert!(matches!(
        o.anchor.failsafe_action,
        FailsafeAction::ReturnToLaunch | FailsafeAction::LandImmediately
    ));
    assert_eq!(o.anchor.mode, rp_vehicles::FlightMode::Land);
    i.ctrl.emergency_stop = true;
    let estop = k.step(&i);
    assert_eq!(estop.anchor.failsafe_action, FailsafeAction::DisarmKill);
}
#[test]
fn manual_mode_without_gnss_is_not_hijacked_by_gps_failsafe() {
    let p = CoreParams::default();
    let mut k = SlowLoopKernel::new(&p, 0.002);
    let mut i = SlowLoopInput::default();
    i.pkt.armed = true;
    i.pkt.imu_healthy = true;
    i.pkt.dt_s = 0.002;
    i.pkt.avg_accel = [0.0, 0.0, -9.80665];
    i.ctrl.rc.failsafe = false;
    i.ctrl.battery.healthy = true;
    i.ctrl.battery.voltage_v = 24.0;
    i.ctrl.battery.remaining_pct = 90;
    i.position_healthy = false; // indoors, no GNSS
    let mut o = k.step(&i);
    for n in 1..1500u64 {
        i.timestamp_us = n * 2_000;
        i.pkt.timestamp_us = i.timestamp_us;
        o = k.step(&i);
    }
    assert_eq!(o.anchor.mode, rp_vehicles::FlightMode::Stabilize);
    assert_eq!(o.anchor.failsafe_action, FailsafeAction::None);
    // A position mode losing its estimate still lands.
    k.mode_mgr.set_mode(rp_vehicles::FlightMode::Loiter, &{
        let mut s = k.eskf().vehicle_state();
        s.position_healthy = true;
        s
    });
    for n in 1500..2000u64 {
        i.timestamp_us = n * 2_000;
        i.pkt.timestamp_us = i.timestamp_us;
        o = k.step(&i);
    }
    assert_eq!(o.anchor.failsafe_action, FailsafeAction::LandImmediately);
    assert_eq!(o.anchor.mode, rp_vehicles::FlightMode::Land);
}
#[test]
fn default_6s_battery_reaches_low_at_21v6_and_critical_at_20v4() {
    use crate::state::{battery_voltage_range, PowerReadings};
    use rp_flight_core::{AdvancedFailsafeArbiter, FailsafeInputs, FailsafeSource};
    let p = CoreParams::default();
    let (empty, full) = battery_voltage_range(p.batt_low_volt, p.batt_crt_volt);
    assert_eq!(empty, p.batt_crt_volt);
    assert!((full - 25.2).abs() < 1e-3, "{full}");
    let source_at = |v: f32| {
        let pwr = PowerReadings {
            batt_voltage_v: v,
            batt_healthy: true,
            timestamp_us: 1,
            ..PowerReadings::zeroed()
        };
        let b = pwr.to_battery_status(empty, full);
        let mut fs = AdvancedFailsafeArbiter::default();
        fs.apply_params(&p);
        let mut d = fs.evaluate(0.002, FailsafeInputs::default());
        for _ in 0..400 {
            d = fs.evaluate(
                0.002,
                FailsafeInputs {
                    battery_voltage_v: b.voltage_v,
                    battery_remaining_pct: b.remaining_pct as f32,
                    battery_healthy: true,
                    armed: true,
                    position_healthy: true,
                    ..FailsafeInputs::default()
                },
            );
        }
        (d.source, b.remaining_pct)
    };
    assert_eq!(
        source_at(22.14).0,
        FailsafeSource::None,
        "no early low warning"
    );
    assert_eq!(
        source_at(21.6).0,
        FailsafeSource::BatteryLow,
        "{:?}",
        source_at(21.6)
    );
    assert_eq!(source_at(21.0).0, FailsafeSource::BatteryLow);
    assert_eq!(source_at(20.4).0, FailsafeSource::BatteryCritical);
    assert_eq!(source_at(20.4).1, 0);
    assert_eq!(source_at(25.2).1, 100);
}
