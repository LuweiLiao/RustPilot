//! `COMMAND_LONG` entry point: calibration, motor test, arming, reboot and the ack.

use super::{command_messages, command_vehicle, GcsHost, MavLinkSink};
use crate::state::{CalCommand, TonePattern};
use rp_ap_compat::{mavlink_ext::*, mavlink_gcs::*};
use rp_estimator::AccelFace;
use rp_flight_core::{MotorTestRequest, MotorTestThrottleType};

pub(super) async fn command_long<H: GcsHost>(
    h: &mut H,
    c: CommandLong,
    seq: &mut u8,
    sink: MavLinkSink,
) {
    if c.target_system != 0 && c.target_system != h.sys_id() {
        return;
    }
    let result = if let Some(v) = parse_v04_command(&c) {
        v04_command(h, v)
    } else {
        match c.parse() {
            ParsedCommandLong::ArmDisarm { arm, force } => arm_disarm(h, arm, force),
            ParsedCommandLong::PreflightRebootShutdown { autopilot, .. } => reboot(h, autopilot),
            ParsedCommandLong::RequestMessage { message_id, .. } => {
                command_messages::request_message(h, message_id, seq, sink).await;
                MAV_RESULT_ACCEPTED
            }
            ParsedCommandLong::Other { command, params } => {
                command_vehicle::vehicle_command(h, command, params, seq, sink).await
            }
        }
    };
    let mut b = [0u8; 280];
    if let Some(n) = encode_command_ack_targeted(
        h.sys_id(),
        1,
        *seq,
        c.command,
        result,
        c.src_sys_id,
        c.src_comp_id,
        &mut b,
    ) {
        h.send_reply(sink, &b[..n]);
        *seq = seq.wrapping_add(1);
    }
}

fn v04_command<H: GcsHost>(h: &mut H, v: V04Command) -> u8 {
    match v {
        V04Command::MotorTest {
            motor_seq,
            throttle_type,
            throttle_val,
            timeout_s,
            motor_count,
            test_order,
        } => MotorTestThrottleType::from_u8(throttle_type)
            .map(|tt| {
                h.start_motor_test(MotorTestRequest {
                    motor_seq_1based: motor_seq,
                    throttle_type: tt,
                    throttle_val,
                    timeout_s,
                    motor_count,
                    test_order,
                })
                .map(|_| MAV_RESULT_ACCEPTED)
                .unwrap_or(MAV_RESULT_DENIED)
            })
            .unwrap_or(MAV_RESULT_DENIED),
        V04Command::PreflightCalibration {
            gyro,
            mag,
            baro,
            accel_6pt,
            accel_simple,
        } => {
            if h.read_snapshot().armed {
                MAV_RESULT_DENIED
            } else if gyro {
                h.request_calibration(CalCommand::Gyro);
                MAV_RESULT_ACCEPTED
            } else if accel_6pt {
                h.request_calibration(CalCommand::AccelStart);
                MAV_RESULT_ACCEPTED
            } else if accel_simple {
                h.request_calibration(CalCommand::AccelSimple);
                MAV_RESULT_ACCEPTED
            } else if mag {
                h.request_mag_cal_start(true);
                MAV_RESULT_ACCEPTED
            } else if baro {
                h.request_calibration(CalCommand::BaroZero);
                MAV_RESULT_ACCEPTED
            } else {
                h.request_calibration(CalCommand::Cancel);
                MAV_RESULT_ACCEPTED
            }
        }
        V04Command::AccelCalVehiclePos { pos } => AccelFace::from_mavlink_pos(pos)
            .map(|f| {
                h.request_calibration(CalCommand::AccelFace(f));
                MAV_RESULT_ACCEPTED
            })
            .unwrap_or(MAV_RESULT_DENIED),
        V04Command::StartMagCal { autosave, .. } => {
            if h.read_snapshot().armed {
                MAV_RESULT_DENIED
            } else {
                h.request_mag_cal_start(autosave);
                MAV_RESULT_ACCEPTED
            }
        }
        V04Command::AcceptMagCal { .. } => {
            h.request_mag_cal_accept();
            MAV_RESULT_ACCEPTED
        }
        V04Command::CancelMagCal { .. } => {
            h.request_mag_cal_cancel();
            MAV_RESULT_ACCEPTED
        }
    }
}

fn arm_disarm<H: GcsHost>(h: &mut H, arm: bool, force: bool) -> u8 {
    let s = h.read_snapshot();
    let ci = h.read_control_input();
    if !arm && s.armed && !s.on_ground && !force {
        MAV_RESULT_DENIED
    } else if arm && (ci.rc.failsafe || h.is_safety_engaged() || s.prearm_mask != 0) {
        h.play_tone(TonePattern::CalFail);
        MAV_RESULT_DENIED
    } else {
        h.set_arm_request(arm);
        MAV_RESULT_ACCEPTED
    }
}

fn reboot<H: GcsHost>(h: &mut H, autopilot: RebootAction) -> u8 {
    if h.read_snapshot().armed {
        h.broadcast_statustext(3, "Reboot denied: vehicle armed");
        MAV_RESULT_DENIED
    } else {
        match autopilot {
            RebootAction::RebootAutopilot => {
                h.request_reboot(1);
                MAV_RESULT_ACCEPTED
            }
            RebootAction::RebootToBootloader => {
                h.request_reboot(3);
                MAV_RESULT_ACCEPTED
            }
            _ => MAV_RESULT_UNSUPPORTED,
        }
    }
}
