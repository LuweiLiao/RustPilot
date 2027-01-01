//! Fast loop integration tests: actuator feedback, eRPM notch, per IMU decimation and
//! selective parameter reload.

use super::tests::armed_fast_kernel;
use super::*;
use rp_control::{ActuatorFeedback, DynamicAllocator};
use rp_params::{CoreParams, ParamGenerations, ParamGroupId};

fn hover(i: &mut FastLoopInput) {
    i.anchor.mode = rp_vehicles::FlightMode::Stabilize;
    i.ctrl.rc.throttle = 0.6;
    i.anchor.setpoint.collective_thrust = 0.6;
    i.anchor.seq += 1;
}

fn spinning(rpm: f32, mask: u16) -> ActuatorFeedback {
    let mut fb = ActuatorFeedback {
        healthy_mask: mask,
        ..ActuatorFeedback::default()
    };
    fb.motor_rpm[..4].fill(rpm);
    fb
}

#[test]
fn board_health_mask_reaches_allocator_and_reconfigures_quad() {
    let (mut k, mut i) = armed_fast_kernel();
    hover(&mut i);
    k.update_actuator_feedback(spinning(9000.0, 0xFFFF));
    k.step(&i);
    assert!(matches!(k.allocator, DynamicAllocator::QuadX(_)));
    assert_eq!(k.last_feedback().motor_rpm[0], 9000.0);
    // The board reports motor 3 (index 2) dead: the mixer switches to the matrix solver.
    k.update_actuator_feedback(spinning(9000.0, !0b0100));
    let o = k.step(&i);
    assert!(matches!(k.allocator, DynamicAllocator::Matrix(_)));
    assert_eq!(k.last_feedback().healthy_mask & 0b0100, 0);
    assert!(o.act_cmd.pwm_us[2] <= o.act_cmd.pwm_us[0]);
    // Healthy again: back to the original mixer.
    k.update_actuator_feedback(spinning(9000.0, 0xFFFF));
    k.step(&i);
    assert!(matches!(k.allocator, DynamicAllocator::QuadX(_)));
}

#[test]
fn erpm_stall_is_confirmed_then_latched_until_disarm() {
    let (mut k, mut i) = armed_fast_kernel();
    hover(&mut i);
    let mut fb = spinning(9000.0, 0xFFFF);
    fb.motor_rpm[1] = 0.0; // motor 2 commanded but not turning
    let confirm = (k.p1_freq_hz * STALL_CONFIRM_S) as usize;
    for _ in 0..confirm / 2 {
        k.update_actuator_feedback(fb);
        k.step(&i);
    }
    assert_eq!(
        k.stalled_motor_mask(),
        0,
        "short stall must not reconfigure"
    );
    assert!(matches!(k.allocator, DynamicAllocator::QuadX(_)));
    for _ in 0..confirm {
        k.update_actuator_feedback(fb);
        k.step(&i);
    }
    assert_eq!(k.stalled_motor_mask(), 0b0010);
    assert!(matches!(k.allocator, DynamicAllocator::Matrix(_)));
    // Stays failed even when the telemetry goes stale.
    for _ in 0..(k.p1_freq_hz * ERPM_STALE_S) as usize + 2 {
        k.step(&i);
    }
    assert_eq!(k.last_feedback().healthy_mask & 0b0010, 0);
    i.ctrl.arm_request = false;
    k.step(&i);
    assert_eq!(k.stalled_motor_mask(), 0);
}

#[test]
fn erpm_drives_notch_and_fft_takes_over_when_telemetry_stops() {
    let (mut k, mut i) = armed_fast_kernel();
    hover(&mut i);
    k.notch.set_freq_bounds(45.0, 1800.0);
    let mut fb = spinning(9000.0, 0xFFFF);
    fb.motor_rpm[3] = 0.0; // a motor without telemetry does not bias the average
    for _ in 0..400 {
        k.update_actuator_feedback(fb);
        k.step(&i);
    }
    let rpm_hz = 9000.0 / 60.0;
    assert!(
        (k.notch.center_hz() - rpm_hz).abs() < 2.0,
        "{}",
        k.notch.center_hz()
    );
    // The slow loop FFT estimate is ignored while eRPM is live...
    i.anchor.notch_target_hz = 95.0;
    i.anchor.seq += 1;
    k.update_actuator_feedback(fb);
    k.step(&i);
    assert!((k.notch.center_hz() - rpm_hz).abs() < 2.0);
    // ...and used again once the telemetry is gone.
    fb.motor_rpm = [0.0; 16];
    for _ in 0..16 {
        k.update_actuator_feedback(fb);
        k.step(&i);
    }
    i.anchor.seq += 1;
    k.step(&i);
    assert!(
        (k.notch.center_hz() - 95.0).abs() < 1.0,
        "{}",
        k.notch.center_hz()
    );
}

#[test]
fn hmncs_mask_is_applied_on_construction_and_hot_reload() {
    let mut p = CoreParams::default();
    p.ins_hntch_hmncs = 0b001;
    let mut k = FastLoopKernel::new(&p, 4000.0, 8, false);
    assert!(k.notch.harmonic_enabled(0));
    assert!(!k.notch.harmonic_enabled(1));
    p.ins_hntch_hmncs = 0b101;
    k.apply_params(&p);
    assert!(k.notch.harmonic_enabled(0));
    assert!(!k.notch.harmonic_enabled(1));
    assert!(k.notch.harmonic_enabled(2));
}

#[test]
fn decimated_packet_carries_one_sample_per_physical_imu() {
    let (mut k, mut i) = armed_fast_kernel();
    let mut imu1 = i.raw_imus[1].unwrap();
    imu1.gyro = rp_math::Vec3::new(0.2, 0.0, 0.0);
    i.raw_imus[1] = Some(imu1);
    i.raw_imus[2] = None;
    let mut pkt = None;
    for n in 0..16u64 {
        for s in i.raw_imus.iter_mut().flatten() {
            s.sample_time = rp_bus::TimestampUs(10 + n * 250);
        }
        i.timestamp_us = 10 + n * 250;
        pkt = k.step(&i).decim_pkt.or(pkt);
    }
    let lanes = pkt.expect("decimated packet").imu_lanes;
    let l0 = lanes[0].expect("imu0 lane");
    let l1 = lanes[1].expect("imu1 lane");
    assert!(lanes[2].is_none(), "missing IMU must not invent a lane");
    assert!(l0.gyro.raw[0].abs() < 1e-6);
    assert!((l1.gyro.raw[0] - 0.2).abs() < 1e-6);
    assert!((l0.delta_dt_s - 8.0 * i.dt_s).abs() < 1e-7);
}

#[test]
fn unrelated_param_edit_keeps_calibration_notch_and_allocator_state() {
    let (mut k, mut i) = armed_fast_kernel();
    hover(&mut i);
    // Boot gyro biases are learnt per IMU and must survive reloads.
    k.per_imu_cal.imus[1].gyro_offset_rad_s = [0.01, -0.02, 0.03];
    k.update_actuator_feedback(spinning(9000.0, !0b0001));
    k.step(&i);
    assert!(matches!(k.allocator, DynamicAllocator::Matrix(_)));
    let center = k.notch.center_hz();
    let mut p = k.params;
    p.roll_rate_kp *= 1.5;
    p.atc_rat_rll_imax = 0.3;
    k.apply_params(&p);
    assert_eq!(k.per_imu_cal.imus[1].gyro_offset_rad_s, [0.01, -0.02, 0.03]);
    assert!(matches!(k.allocator, DynamicAllocator::Matrix(_)));
    assert_eq!(k.notch.center_hz(), center);
    // An accel offset edit replaces accel terms only.
    p.ins_accoffs_x = 0.1;
    k.apply_params(&p);
    assert_eq!(k.per_imu_cal.imus[1].gyro_offset_rad_s, [0.01, -0.02, 0.03]);
    assert_eq!(k.per_imu_cal.imus[1].accel_offset_mps2[0], 0.1);
    // A frame change does rebuild the allocator.
    p.frame_class = 2;
    k.apply_params(&p);
    assert!(matches!(k.allocator, DynamicAllocator::HexaX(_)));
}

#[test]
fn generations_skip_groups_that_did_not_move() {
    let p0 = CoreParams::default();
    let mut k = FastLoopKernel::new(&p0, 4000.0, 8, false);
    let mut s = SlowLoopKernel::new(&p0, 0.002);
    let mut gens = ParamGenerations::new();
    let mut p = p0;
    p.gyro_lpf_hz = 80.0;
    p.frame_class = 2;
    gens.bump(ParamGroupId::Ins);
    k.apply_params_with_generations(&p, &gens);
    s.apply_params_with_generations(&p, &gens);
    // FRAME generation did not move: allocator and vehicle class stay, and the new
    // frame_class is held back rather than silently recorded.
    assert!(matches!(k.allocator, DynamicAllocator::QuadX(_)));
    assert_eq!(s.vehicle_class, rp_vehicles::VehicleClass::QuadCopter);
    assert_eq!(k.params.frame_class, p0.frame_class);
    assert_eq!(k.params.gyro_lpf_hz, 80.0);
    // Once the FRAME generation moves, the pending change is applied.
    gens.bump(ParamGroupId::Frame);
    k.apply_params_with_generations(&p, &gens);
    s.apply_params_with_generations(&p, &gens);
    assert!(matches!(k.allocator, DynamicAllocator::HexaX(_)));
    assert_eq!(k.param_gens, gens);
    // Re-applying the same generations is a no-op.
    k.apply_params_with_generations(&p, &gens);
    assert!(matches!(k.allocator, DynamicAllocator::HexaX(_)));
}

#[test]
fn all_motors_reading_zero_rpm_is_telemetry_loss_not_total_stall() {
    let (mut k, mut i) = armed_fast_kernel();
    hover(&mut i);
    k.update_actuator_feedback(spinning(9000.0, 0xFFFF));
    let hover_pwm = k.step(&i).act_cmd.pwm_us[0];
    let confirm = (k.p1_freq_hz * STALL_CONFIRM_S) as usize;
    let mut last = hover_pwm;
    for _ in 0..confirm + 2 {
        k.update_actuator_feedback(spinning(0.0, 0xFFFF));
        last = k.step(&i).act_cmd.pwm_us[0];
    }
    assert_eq!(k.stalled_motor_mask(), 0, "no latch on a telemetry outage");
    assert!(matches!(k.allocator, DynamicAllocator::QuadX(_)));
    assert!(last + 20 >= hover_pwm, "thrust kept: {last} vs {hover_pwm}");
}
