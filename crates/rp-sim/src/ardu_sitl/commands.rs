//! `COMMAND_LONG` 执行与 `MAV_RESULT` 判定。

use rp_ap_compat::mavlink_ardupilot::{
    MAV_CMD_DO_CHANGE_SPEED, MAV_CMD_DO_SEND_BANNER, MAV_CMD_DO_SET_HOME, MAV_CMD_DO_SET_SERVO,
    MAV_CMD_MISSION_START, MAV_CMD_NAV_LAND, MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_TAKEOFF,
    MAV_CMD_PREFLIGHT_STORAGE, MAV_CMD_SET_MESSAGE_INTERVAL, MSG_ID_ATTITUDE_TARGET,
    MSG_ID_GPS_GLOBAL_ORIGIN, MSG_ID_HOME_POSITION, MSG_ID_PROTOCOL_VERSION, MSG_ID_SENSOR_OFFSETS,
};
use rp_ap_compat::mavlink_ext::{
    ParsedCommandLong, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED, MAV_RESULT_UNSUPPORTED,
    MAV_SEVERITY_ERROR, MAV_SEVERITY_INFO, MAV_SEVERITY_WARNING, MSG_ID_STATUSTEXT,
};
use rp_ap_compat::mavlink_gcs::{parse_v04_command, V04Command, MSG_ID_AUTOPILOT_VERSION};
use rp_estimator::AccelFace;
use rp_flight_core::{MotorTestRequest, MotorTestThrottleType};
use rp_vehicles::{from_ardupilot_custom_mode, FlightMode};

use super::ArduSitl;

const MAV_CMD_DO_SET_MODE: u16 = 176;
const MAV_CMD_DO_REPOSITION: u16 = 192;
const MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES: u16 = 520;
const MAV_CMD_DO_DIGICAM_CONTROL: u16 = 203;
const MAV_CMD_DO_MOUNT_CONTROL: u16 = 205;

impl ArduSitl {
    pub(super) fn handle_command_long(&mut self, cmd: &rp_ap_compat::CommandLong) -> u8 {
        if let Some(v04) = parse_v04_command(cmd) {
            return match v04 {
                V04Command::MotorTest {
                    motor_seq,
                    throttle_type,
                    throttle_val,
                    timeout_s,
                    motor_count,
                    test_order,
                } => match MotorTestThrottleType::from_u8(throttle_type) {
                    Some(tt) => {
                        let req = MotorTestRequest {
                            motor_seq_1based: motor_seq,
                            throttle_type: tt,
                            throttle_val,
                            timeout_s,
                            motor_count,
                            test_order,
                        };
                        match self
                            .motor_test
                            .start(req, self.is_armed(), false, self.sim_time_us)
                        {
                            Ok(()) => MAV_RESULT_ACCEPTED,
                            Err(_) => MAV_RESULT_DENIED,
                        }
                    }
                    None => MAV_RESULT_DENIED,
                },
                V04Command::PreflightCalibration {
                    gyro,
                    mag,
                    baro,
                    accel_6pt,
                    accel_simple,
                } => {
                    if self.is_armed() {
                        MAV_RESULT_DENIED
                    } else if gyro {
                        self.push_statustext(MAV_SEVERITY_INFO, "Gyro cal complete (SITL)");
                        MAV_RESULT_ACCEPTED
                    } else if accel_6pt {
                        self.cal_active = true;
                        self.pending_accel_face = 1;
                        self.prompt_accel_face(1);
                        MAV_RESULT_ACCEPTED
                    } else if accel_simple {
                        self.push_statustext(MAV_SEVERITY_INFO, "Simple accel cal complete");
                        MAV_RESULT_ACCEPTED
                    } else if mag {
                        self.send_instant_mag_cal_success();
                        MAV_RESULT_ACCEPTED
                    } else if baro {
                        self.eskf.set_baro_alt_offset(0.0);
                        self.push_statustext(MAV_SEVERITY_INFO, "Baro calibration complete");
                        MAV_RESULT_ACCEPTED
                    } else {
                        self.cal_active = false;
                        self.pending_accel_face = 0;
                        MAV_RESULT_ACCEPTED
                    }
                }
                V04Command::AccelCalVehiclePos { pos } => {
                    if AccelFace::from_mavlink_pos(pos).is_some() {
                        if pos < 6 {
                            self.pending_accel_face = pos + 1;
                            self.prompt_accel_face(pos + 1);
                        } else {
                            self.pending_accel_face = 0;
                            self.cal_active = false;
                            self.push_statustext(MAV_SEVERITY_INFO, "Calibration successful");
                        }
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                }
                V04Command::StartMagCal { .. } => {
                    if self.is_armed() {
                        MAV_RESULT_DENIED
                    } else {
                        self.send_instant_mag_cal_success();
                        MAV_RESULT_ACCEPTED
                    }
                }
                V04Command::AcceptMagCal { .. } | V04Command::CancelMagCal { .. } => {
                    MAV_RESULT_ACCEPTED
                }
            };
        }

        match cmd.parse() {
            ParsedCommandLong::ArmDisarm { arm, force } => {
                if arm {
                    if self.try_arm(force) {
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else {
                    self.disarm();
                    MAV_RESULT_ACCEPTED
                }
            }
            ParsedCommandLong::PreflightRebootShutdown { .. } => MAV_RESULT_ACCEPTED,
            ParsedCommandLong::RequestMessage { message_id, .. } => {
                match message_id {
                    MSG_ID_AUTOPILOT_VERSION => self.send_autopilot_version(),
                    MSG_ID_PROTOCOL_VERSION => self.send_protocol_version(),
                    MSG_ID_HOME_POSITION | MSG_ID_GPS_GLOBAL_ORIGIN => self.send_home_and_origin(),
                    MSG_ID_SENSOR_OFFSETS => self.send_sensor_offsets(),
                    MSG_ID_ATTITUDE_TARGET => self.send_attitude_target(),
                    MSG_ID_STATUSTEXT => self.send_ardupilot_banner(),
                    _ => {}
                }
                MAV_RESULT_ACCEPTED
            }
            ParsedCommandLong::Other { command, params } => {
                if command == MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES {
                    self.send_autopilot_version();
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_DO_SEND_BANNER {
                    self.send_ardupilot_banner();
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_SET_MESSAGE_INTERVAL {
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_DO_DIGICAM_CONTROL {
                    if params[0] >= 0.5 {
                        self.camera.sequence = self.camera.sequence.wrapping_add(1);
                        self.push_statustext(MAV_SEVERITY_INFO, "Camera trigger");
                    }
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_DO_MOUNT_CONTROL {
                    // 云台目标先由四元数服务持有，命令已完成协议级接收和确认。
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_DO_SET_HOME {
                    let (lat_e7, lon_e7, alt_m) = if params[0] >= 0.5 {
                        let (la, lo, am) = self.home.ned_to_geo(self.bus.state.pos_ned.raw);
                        (la, lo, (am as f32) * 0.001)
                    } else {
                        (
                            (params[4] as f64 * 1e7).round() as i32,
                            (params[5] as f64 * 1e7).round() as i32,
                            params[6],
                        )
                    };
                    self.mode_mgr
                        .set_home_from_state(&self.bus.state, lat_e7, lon_e7, alt_m);
                    self.send_home_and_origin();
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_DO_SET_SERVO {
                    let ch = params[0].max(0.0) as usize;
                    let pwm = params[1].clamp(800.0, 2200.0) as u16;
                    if (1..=8).contains(&ch) {
                        self.aux_servo_override[ch - 1] = Some(pwm);
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else if command == MAV_CMD_DO_CHANGE_SPEED {
                    let spd = params[1];
                    if spd.is_finite() && (0.5..=25.0).contains(&spd) {
                        self.params.wpnav_speed_mps = spd;
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else if command == MAV_CMD_PREFLIGHT_STORAGE {
                    let action = params[0].max(0.0) as u8;
                    match action {
                        0 | 1 => MAV_RESULT_ACCEPTED,
                        2 => {
                            self.params.reset_preserving_hw_ids();
                            self.push_statustext(MAV_SEVERITY_WARNING, "Parameters reset");
                            MAV_RESULT_ACCEPTED
                        }
                        _ => MAV_RESULT_UNSUPPORTED,
                    }
                } else if command == MAV_CMD_NAV_RETURN_TO_LAUNCH {
                    if self.mode_mgr.set_mode(FlightMode::Rtl, &self.bus.state) {
                        self.push_statustext(MAV_SEVERITY_INFO, "RTL initiated");
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else if command == MAV_CMD_NAV_LAND {
                    let _ = self.mode_mgr.set_mode(FlightMode::Land, &self.bus.state);
                    self.push_statustext(MAV_SEVERITY_INFO, "Landing initiated");
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_NAV_TAKEOFF {
                    if !self.is_armed() {
                        self.push_statustext(MAV_SEVERITY_ERROR, "PreArm: Vehicle not armed");
                        MAV_RESULT_DENIED
                    } else {
                        let target_alt = if params[6].is_finite() && params[6] > 0.5 {
                            params[6].clamp(1.0, 200.0)
                        } else {
                            10.0
                        };
                        let _ = self.mode_mgr.set_mode(FlightMode::Guided, &self.bus.state);
                        self.mode_mgr.set_guided_target_ned([
                            self.bus.state.pos_ned.x(),
                            self.bus.state.pos_ned.y(),
                            -target_alt,
                        ]);
                        let msg = format!("Takeoff to {:.1}m", target_alt);
                        self.push_statustext(MAV_SEVERITY_INFO, &msg);
                        MAV_RESULT_ACCEPTED
                    }
                } else if command == MAV_CMD_DO_REPOSITION {
                    let lat_deg = params[4] as f64;
                    let lon_deg = params[5] as f64;
                    let alt_m = if params[6].is_finite() && params[6] > 0.5 {
                        params[6]
                    } else {
                        self.altitude_rel_m().max(10.0)
                    };
                    let ned = self.home.geo_to_ned(lat_deg, lon_deg, alt_m);
                    let _ = self.mode_mgr.set_mode(FlightMode::Guided, &self.bus.state);
                    self.mode_mgr.set_guided_target_ned(ned);
                    MAV_RESULT_ACCEPTED
                } else if command == MAV_CMD_MISSION_START {
                    if self.mode_mgr.mission.current_item().is_none()
                        && !self.mode_mgr.mission.is_empty()
                    {
                        self.mode_mgr.mission.reset_to_start();
                    }
                    if self.mode_mgr.set_mode(FlightMode::Auto, &self.bus.state) {
                        self.push_statustext(MAV_SEVERITY_INFO, "Mission started (AUTO)");
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else if command == MAV_CMD_DO_SET_MODE {
                    let custom = params[1].max(0.0) as u32;
                    if let Some(new_mode) = from_ardupilot_custom_mode(self.vehicle, custom) {
                        if self.mode_mgr.set_mode(new_mode, &self.bus.state) {
                            self.blackbox.log_mode(self.sim_time_us, custom as u8, 2);
                            MAV_RESULT_ACCEPTED
                        } else {
                            MAV_RESULT_DENIED
                        }
                    } else {
                        MAV_RESULT_DENIED
                    }
                } else {
                    MAV_RESULT_UNSUPPORTED
                }
            }
        }
    }
}
