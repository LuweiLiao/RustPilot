#![forbid(unsafe_code)]
#![allow(clippy::possible_missing_else)]

//! Board independent MAVLink command router.
//!
//! This module contains only protocol decisions.  Hardware access is supplied by
//! [`GcsHost`], which keeps the router usable by boards and by the simulator.

use crate::state::{
    CalCommand, GcsMissionState, GuidedAttitudeCommand, LogDownloadJob, MissionSyncCmd,
    PowerReadings, RtControlInput, RtSnapshot, TonePattern,
};
use rp_ap_compat::mavlink_ardupilot::{
    encode_gps_global_origin, encode_log_entry, encode_timesync, LogEntryMsg,
    MAV_CMD_DO_SEND_BANNER, MAV_CMD_SET_MESSAGE_INTERVAL, MSG_ID_ATTITUDE_TARGET,
    MSG_ID_GPS_GLOBAL_ORIGIN, MSG_ID_HOME_POSITION, MSG_ID_PROTOCOL_VERSION, MSG_ID_SENSOR_OFFSETS,
};
use rp_ap_compat::telemetry::{
    emit_ardupilot_banner, emit_attitude_target, emit_autopilot_version, emit_home_position,
    emit_param_by_combined_index, emit_protocol_version, emit_sensor_offsets,
};
use rp_ap_compat::{
    mavlink_common::CommonInbound, mavlink_ext::*, mavlink_gcs::*, mavlink_services::ServiceInbound,
};
use rp_estimator::AccelFace;
use rp_flight_core::{
    LandingTargetObservation, MissionItem, MotorTestRejectReason, MotorTestRequest,
    MotorTestThrottleType, TrafficTarget,
};
use rp_math::{BodyFrd, Quat, WorldNed};
use rp_params::{CoreParams, ExtendedParams};
use rp_vehicles::FlightMode;

pub const MAV_CMD_DO_SET_MODE: u16 = 176;
pub const MAV_CMD_DO_SET_HOME: u16 = 179;
pub const MAV_CMD_DO_SET_SERVO: u16 = 183;
pub const MAV_CMD_DO_CHANGE_SPEED: u16 = 178;
pub const MAV_CMD_PREFLIGHT_STORAGE: u16 = 245;
pub const MAV_CMD_NAV_RETURN_TO_LAUNCH: u16 = 20;
pub const MAV_CMD_NAV_LAND: u16 = 21;
pub const MAV_CMD_NAV_TAKEOFF: u16 = 22;
pub const MAV_CMD_MISSION_START: u16 = 30001;
pub const MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES: u16 = 520;
pub const MSG_ID_AUTOPILOT_VERSION_U32: u32 = 148;
pub const MAV_CMD_DO_DIGICAM_CONTROL: u16 = 203;
pub const MAV_CMD_DO_MOUNT_CONTROL: u16 = 205;
pub const MAV_CMD_AM32_SET_DIRECTION: u16 = 42430;
pub const MAV_CMD_AM32_READ_PARAMS: u16 = 42431;
pub const MAV_CMD_AM32_WRITE_PARAM: u16 = 42432;
pub const AM32_EEPROM_LEN: usize = 192;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum MavLinkSink {
    Usb,
    Telem1,
}

#[allow(async_fn_in_trait)]
pub trait GcsHost {
    fn now_us(&self) -> u64;
    fn sys_id(&self) -> u8;
    fn uid_u64(&self) -> u64;
    fn board_info(&self) -> rp_ap_compat::telemetry::TelemetryBoardInfo;
    fn read_snapshot(&self) -> RtSnapshot;
    fn read_control_input(&self) -> RtControlInput;
    fn read_power(&self) -> PowerReadings;
    fn read_current_params(&self) -> CoreParams;
    fn is_safety_engaged(&self) -> bool;
    fn usb_connected(&self) -> bool;
    fn rc_rssi(&self) -> u8;
    fn cpu_load_permille(&self) -> u16;
    fn free_mem_bytes(&self) -> u32;
    fn send_reply(&mut self, sink: MavLinkSink, frame: &[u8]);
    fn broadcast_statustext(&mut self, severity: u8, text: &str);
    fn mark_banner_sent(&mut self, sink: MavLinkSink) -> bool;
    fn play_tone(&mut self, tone: TonePattern);
    async fn get_core_params(&mut self) -> CoreParams;
    async fn get_ext_params(&mut self) -> ExtendedParams;
    async fn set_core_param(&mut self, name: &str, value: f32) -> Option<(usize, CoreParams)>;
    async fn set_ext_param(&mut self, name: &str, value: f32) -> Option<usize>;
    async fn reset_params_to_defaults(&mut self);
    async fn save_params_to_nv(&mut self);
    fn schedule_param_dump(&mut self, sink: MavLinkSink);
    fn schedule_param_echo(&mut self, sink: MavLinkSink, combined_idx: usize);
    fn on_core_param_updated(&mut self, name: &str, new_params: &CoreParams);
    fn apply_rc_override(&mut self, chan_raw: [u16; 18]);
    fn set_arm_request(&mut self, arm: bool);
    fn request_mode_switch(&mut self, mode: FlightMode);
    async fn log_mode_change(&mut self, custom_mode: u8, reason: u8);
    fn request_set_home(&mut self, lat_e7: i32, lon_e7: i32, alt_m: f32);
    fn request_guided_target_ned(&mut self, target_ned: [f32; 3]);
    fn request_guided_attitude(&mut self, cmd: GuidedAttitudeCommand);
    fn request_obstacle_sector(&mut self, sector: usize, distance_m: f32);
    fn request_landing_target(&mut self, obs: LandingTargetObservation);
    fn request_adsb_target(&mut self, target: TrafficTarget);
    fn set_aux_servo_override(&mut self, ch_1based: u8, pwm_us: u16) -> bool;
    fn start_motor_test(&mut self, req: MotorTestRequest) -> Result<(), MotorTestRejectReason>;
    fn request_calibration(&mut self, cmd: CalCommand);
    fn take_pending_accel_face(&mut self) -> u8;
    fn request_mag_cal_start(&mut self, autosave: bool);
    fn request_mag_cal_accept(&mut self);
    fn request_mag_cal_cancel(&mut self);
    fn request_reboot(&mut self, mode: u8);
    fn trigger_camera(&mut self);
    fn request_am32_direction(&mut self, mask: u8, reversed: bool) -> bool;
    fn request_am32_read_params(&mut self, mask: u8) -> bool;
    fn request_am32_write_param(&mut self, mask: u8, offset: u8, value: Option<u8>) -> bool;
    async fn with_mission_state<R>(&mut self, f: impl FnOnce(&mut GcsMissionState) -> R) -> R;
    fn push_mission_sync(&mut self, cmd: MissionSyncCmd);
    async fn blackbox_ram_used_bytes(&mut self) -> u32;
    fn current_log_id(&self) -> u16;
    fn set_log_download_job(&mut self, job: LogDownloadJob);
    fn stop_log_download_job(&mut self);
    async fn erase_logs(&mut self);
    async fn handle_mavftp(
        &mut self,
        reply_seq: u8,
        raw_frame: &[u8],
        out_buf: &mut [u8; 280],
    ) -> (Option<usize>, Option<u32>);
    fn notify_wasm_hot_reload(&mut self, rev: u32);
}

fn mission_ack<H: GcsHost>(
    h: &mut H,
    sink: MavLinkSink,
    seq: &mut u8,
    target: u8,
    target_component: u8,
    ty: u8,
    result: u8,
) {
    let mut b = [0u8; 280];
    if let Some(n) = encode_mission_ack(
        h.sys_id(),
        1,
        *seq,
        target,
        target_component,
        result,
        ty,
        &mut b,
    ) {
        h.send_reply(sink, &b[..n]);
        *seq = seq.wrapping_add(1);
    }
}

pub fn handle_service_frame<H: GcsHost>(h: &mut H, service: ServiceInbound) {
    match service {
        ServiceInbound::DistanceSensor(m) if m.current_distance_cm > 0 => h
            .request_obstacle_sector(
                m.orientation as usize % rp_flight_core::AVOIDANCE_SECTORS,
                m.current_distance_cm as f32 * 0.01,
            ),
        ServiceInbound::ObstacleDistance(m) => {
            for (i, d) in m.distances_cm.iter().enumerate() {
                if *d != 0 && *d != u16::MAX {
                    let mut a = libm::fmodf(
                        m.angle_offset_rad + i as f32 * m.increment_f_rad,
                        core::f32::consts::TAU,
                    );
                    if a < 0.0 {
                        a += core::f32::consts::TAU;
                    }
                    h.request_obstacle_sector(
                        (a / core::f32::consts::TAU * rp_flight_core::AVOIDANCE_SECTORS as f32)
                            as usize
                            % rp_flight_core::AVOIDANCE_SECTORS,
                        *d as f32 * 0.01,
                    );
                }
            }
        }
        ServiceInbound::LandingTarget(m) => {
            let d = m.distance_m.max(0.0);
            h.request_landing_target(LandingTargetObservation {
                timestamp_us: m.time_usec,
                x_body_m: if m.position_valid != 0 {
                    m.x
                } else {
                    libm::tanf(m.angle_x_rad) * d
                },
                y_body_m: if m.position_valid != 0 {
                    m.y
                } else {
                    libm::tanf(m.angle_y_rad) * d
                },
                distance_m: d,
                size_rad: m.size_x_rad.max(m.size_y_rad),
                valid: m.position_valid != 0 || d > 0.0,
            });
        }
        ServiceInbound::AdsbVehicle(m) => h.request_adsb_target(TrafficTarget {
            icao: m.icao,
            lat_e7: m.latitude_e7,
            lon_e7: m.longitude_e7,
            altitude_m: m.altitude_m,
            heading_rad: m.heading_rad,
            horizontal_speed_mps: m.horizontal_speed_mps,
            vertical_speed_mps: m.vertical_speed_mps,
            age_s: 0.0,
            valid: true,
        }),
        ServiceInbound::TerrainData(_) | ServiceInbound::DistanceSensor(_) => {}
    }
}

pub fn handle_common_offboard_frame<H: GcsHost>(h: &mut H, common: CommonInbound) {
    match common {
        CommonInbound::SetAttitudeTarget(t) => {
            if t.target_system != 0 && t.target_system != h.sys_id() {
                return;
            }
            let q = Quat::<BodyFrd, WorldNed>::from_wxyz_normalized(t.q[0], t.q[1], t.q[2], t.q[3]);
            h.request_guided_attitude(GuidedAttitudeCommand {
                target_att: q,
                collective_thrust: t.thrust.clamp(0.0, 1.0),
                attitude_mode: if t.type_mask & 0x80 != 0 {
                    rp_control::AttitudeControlMode::RateOnly
                } else {
                    rp_control::AttitudeControlMode::GeometricSo3
                },
            });
        }
        CommonInbound::SetPositionTargetLocalNed(t) => {
            if t.target_system != 0 && t.target_system != h.sys_id() {
                return;
            }
            let s = h.read_snapshot();
            let p = if t.type_mask & 7 == 0 {
                t.position_ned
            } else {
                [
                    s.pos_ned[0] + t.velocity_ned[0] * 0.1,
                    s.pos_ned[1] + t.velocity_ned[1] * 0.1,
                    s.pos_ned[2] + t.velocity_ned[2] * 0.1,
                ]
            };
            h.request_guided_target_ned(p);
        }
        CommonInbound::SetPositionTargetGlobalInt(t) => {
            if t.target_system != 0 && t.target_system != h.sys_id() {
                return;
            }
            let s = h.read_snapshot();
            let relative_alt = matches!(t.coordinate_frame, 3 | 6 | 11);
            let (lat0, lon0, alt0) = if s.home_valid {
                (s.home_lat_e7, s.home_lon_e7, s.home_alt_mm as f32 * 0.001)
            } else {
                (s.gps_lat_e7, s.gps_lon_e7, s.gps_alt_mm as f32 * 0.001)
            };
            let lat_rad = (lat0 as f32) * 1.0e-7 * core::f32::consts::PI / 180.0;
            let north_m = (t.latitude_e7 - lat0) as f32 * 1.0e-7 * 111_319.5;
            let east_m = (t.longitude_e7 - lon0) as f32 * 1.0e-7 * 111_319.5 * libm::cosf(lat_rad);
            let altitude_m = if relative_alt {
                alt0 + t.altitude_m
            } else {
                t.altitude_m
            };
            h.request_guided_target_ned([north_m, east_m, -(altitude_m - alt0)])
        }
        CommonInbound::CommandInt(c) if c.command == 21 => h.request_mode_switch(FlightMode::Land),
        CommonInbound::CommandInt(c) if c.command == 20 => h.request_mode_switch(FlightMode::Rtl),
        _ => {}
    }
}

pub async fn handle_gcs_frame<H: GcsHost>(
    h: &mut H,
    frame: GcsInboundFrame,
    raw: &[u8],
    seq: &mut u8,
    sink: MavLinkSink,
) {
    match frame {
        GcsInboundFrame::Heartbeat { .. } | GcsInboundFrame::RequestDataStream(_) => {
            if !h.mark_banner_sent(sink) {
                let p = h.get_core_params().await;
                let b = h.board_info();
                emit_ardupilot_banner(&b, &p, h.sys_id(), seq, |x| h.send_reply(sink, x));
            }
        }
        GcsInboundFrame::ParamRequestList { .. } => h.schedule_param_dump(sink),
        GcsInboundFrame::ParamRequestRead(r) => {
            let core = h.get_core_params().await;
            let ext = h.get_ext_params().await;
            let idx = if r.param_index >= 0 {
                Some(r.param_index as usize)
            } else {
                core::str::from_utf8(&r.param_id).ok().and_then(|n| {
                    CoreParams::find_index(n.trim_end_matches('\0')).or_else(|| {
                        ExtendedParams::<768>::find_index(n.trim_end_matches('\0'))
                            .map(|i| CoreParams::param_count() + i)
                    })
                })
            };
            if let Some(i) = idx.filter(|i| *i < CoreParams::param_count() + ext.count()) {
                if emit_param_by_combined_index(h.sys_id(), seq, &core, &ext, i, |x| {
                    h.send_reply(sink, x)
                }) {}
            }
        }
        GcsInboundFrame::ParamSet {
            name_buf,
            name_len,
            value,
            ..
        } => {
            if let Ok(n) = core::str::from_utf8(&name_buf[..name_len]) {
                if let Some((i, p)) = h.set_core_param(n, value).await {
                    h.on_core_param_updated(n, &p);
                    h.schedule_param_echo(sink, i);
                } else if let Some(i) = h.set_ext_param(n, value).await {
                    h.schedule_param_echo(sink, CoreParams::param_count() + i);
                }
            }
        }
        GcsInboundFrame::RcChannelsOverride(o) => {
            if o.chan_raw[..4].iter().any(|&v| (800..=2200).contains(&v)) {
                let mut c = [u16::MAX; 18];
                c[..8].copy_from_slice(&o.chan_raw);
                h.apply_rc_override(c)
            }
        }
        GcsInboundFrame::SetMode(m) => {
            if m.target_system == 0 || m.target_system == h.sys_id() {
                let snap = h.read_snapshot();
                if let Some(mode) =
                    rp_vehicles::from_ardupilot_custom_mode(snap.vehicle_class, m.custom_mode)
                {
                    h.request_mode_switch(mode);
                    h.log_mode_change(
                        rp_vehicles::to_ardupilot_custom_mode(snap.vehicle_class, mode) as u8,
                        1,
                    )
                    .await;
                }
            }
        }
        GcsInboundFrame::CommandLong(c) => command_long(h, c, raw, seq, sink).await,
        GcsInboundFrame::MissionRequestList(r) => {
            let count = if r.mission_type == MAV_MISSION_TYPE_MISSION {
                h.with_mission_state(|s| s.store.len() as u16).await
            } else {
                0
            };
            let mut b = [0u8; 280];
            if let Some(n) = encode_mission_count(
                h.sys_id(),
                1,
                *seq,
                count,
                r.src_sys_id,
                r.src_comp_id,
                r.mission_type,
                &mut b,
            ) {
                h.send_reply(sink, &b[..n]);
                *seq = seq.wrapping_add(1);
            }
        }
        GcsInboundFrame::MissionRequestInt(r) => {
            if let Some(item) = h
                .with_mission_state(|s| s.store.get_item(r.seq as usize).copied())
                .await
            {
                let i = MissionItemInt {
                    src_sys_id: h.sys_id(),
                    src_comp_id: 1,
                    param1: item.params[0],
                    param2: item.params[1],
                    param3: item.params[2],
                    param4: item.params[3],
                    x: item.x_lat_1e7,
                    y: item.y_lon_1e7,
                    z: item.z_alt_m,
                    seq: item.seq,
                    command: item.command,
                    target_system: r.src_sys_id,
                    target_component: r.src_comp_id,
                    frame: item.frame,
                    current: item.current as u8,
                    autocontinue: item.autocontinue as u8,
                    mission_type: r.mission_type,
                };
                let mut b = [0u8; 280];
                if let Some(n) = encode_mission_item_int(h.sys_id(), 1, *seq, &i, &mut b) {
                    h.send_reply(sink, &b[..n]);
                    *seq = seq.wrapping_add(1);
                }
            }
        }
        GcsInboundFrame::MissionCount(m) => {
            if m.mission_type != MAV_MISSION_TYPE_MISSION {
                mission_ack(
                    h,
                    sink,
                    seq,
                    m.src_sys_id,
                    m.src_comp_id,
                    m.mission_type,
                    MAV_MISSION_UNSUPPORTED,
                );
            } else if m.count > 64 {
                mission_ack(
                    h,
                    sink,
                    seq,
                    m.src_sys_id,
                    m.src_comp_id,
                    m.mission_type,
                    MAV_MISSION_NO_SPACE,
                );
            } else {
                h.with_mission_state(|s| {
                    s.store.clear();
                    s.store.set_expected_count(m.count);
                    s.upload_active = m.count > 0;
                    s.upload_expected = m.count;
                    s.upload_next_seq = 0;
                })
                .await;
                h.push_mission_sync(MissionSyncCmd::Clear);
                if m.count == 0 {
                    mission_ack(
                        h,
                        sink,
                        seq,
                        m.src_sys_id,
                        m.src_comp_id,
                        m.mission_type,
                        MAV_MISSION_ACCEPTED,
                    );
                } else {
                    let mut b = [0u8; 280];
                    if let Some(n) = encode_mission_request_int(
                        h.sys_id(),
                        1,
                        *seq,
                        0,
                        m.src_sys_id,
                        m.src_comp_id,
                        m.mission_type,
                        &mut b,
                    ) {
                        h.send_reply(sink, &b[..n]);
                        *seq = seq.wrapping_add(1);
                    }
                }
            }
        }
        GcsInboundFrame::MissionItemInt(i) => {
            let valid = h
                .with_mission_state(|s| s.upload_active && i.seq == s.upload_next_seq && i.seq < 64)
                .await;
            if !valid {
                mission_ack(
                    h,
                    sink,
                    seq,
                    i.src_sys_id,
                    i.src_comp_id,
                    i.mission_type,
                    MAV_MISSION_INVALID_SEQUENCE,
                );
            }
            let accepted = h
                .with_mission_state(|s| {
                    if s.upload_active && i.seq == s.upload_next_seq && i.seq < 64 {
                        let item = MissionItem {
                            seq: i.seq,
                            frame: i.frame,
                            command: i.command,
                            current: i.current != 0,
                            autocontinue: i.autocontinue != 0,
                            params: [i.param1, i.param2, i.param3, i.param4],
                            x_lat_1e7: i.x,
                            y_lon_1e7: i.y,
                            z_alt_m: i.z,
                        };
                        if s.store.set_item(item) {
                            s.upload_next_seq += 1;
                            return Some(item);
                        }
                    }
                    None
                })
                .await;
            if let Some(item) = accepted {
                h.push_mission_sync(MissionSyncCmd::SetItem(item));
            }
            let state = h
                .with_mission_state(|s| (s.upload_active, s.upload_next_seq, s.upload_expected))
                .await;
            if state.0 {
                if state.1 >= state.2 {
                    h.with_mission_state(|s| s.upload_active = false).await;
                    mission_ack(
                        h,
                        sink,
                        seq,
                        i.src_sys_id,
                        i.src_comp_id,
                        i.mission_type,
                        MAV_MISSION_ACCEPTED,
                    );
                } else {
                    let mut b = [0u8; 280];
                    if let Some(n) = encode_mission_request_int(
                        h.sys_id(),
                        1,
                        *seq,
                        state.1,
                        i.src_sys_id,
                        i.src_comp_id,
                        i.mission_type,
                        &mut b,
                    ) {
                        h.send_reply(sink, &b[..n]);
                        *seq = seq.wrapping_add(1);
                    }
                }
            }
        }
        GcsInboundFrame::MissionClearAll(c) => {
            if c.mission_type == MAV_MISSION_TYPE_MISSION {
                h.with_mission_state(|s| {
                    s.store.clear();
                    s.upload_active = false;
                })
                .await;
                h.push_mission_sync(MissionSyncCmd::Clear);
            }
            mission_ack(
                h,
                sink,
                seq,
                c.src_sys_id,
                c.src_comp_id,
                c.mission_type,
                MAV_MISSION_ACCEPTED,
            );
        }
        GcsInboundFrame::CommandAck { command, .. } if command == MAV_CMD_ACCELCAL_VEHICLE_POS => {
            if let Some(face) = AccelFace::from_mavlink_pos(h.take_pending_accel_face()) {
                h.request_calibration(CalCommand::AccelFace(face));
            }
        }
        GcsInboundFrame::Timesync(t) if t.tc1 == 0 => {
            let mut b = [0u8; 280];
            if let Some(n) = encode_timesync(h.sys_id(), 1, *seq, h.now_us() as i64, t.ts1, &mut b)
            {
                h.send_reply(sink, &b[..n]);
                *seq = seq.wrapping_add(1);
            }
        }
        GcsInboundFrame::LogRequestList(_r) => {
            let size = h.blackbox_ram_used_bytes().await;
            let id = h.current_log_id();
            let mut b = [0u8; 280];
            let e = LogEntryMsg {
                time_utc: 0,
                size,
                id,
                num_logs: 1,
                last_log_num: id,
            };
            if let Some(n) = encode_log_entry(h.sys_id(), 1, *seq, &e, &mut b) {
                h.send_reply(sink, &b[..n]);
                *seq = seq.wrapping_add(1);
            }
        }
        GcsInboundFrame::LogRequestData(r) => h.set_log_download_job(LogDownloadJob {
            active: true,
            id: r.id,
            next_ofs: r.ofs,
            end_ofs: r.ofs.saturating_add(r.count),
        }),
        GcsInboundFrame::SetGpsGlobalOrigin(o) => {
            h.request_set_home(o.latitude_e7, o.longitude_e7, o.altitude_mm as f32 * 0.001);
            let mut b = [0u8; 280];
            if let Some(n) = encode_gps_global_origin(
                h.sys_id(),
                1,
                *seq,
                o.latitude_e7,
                o.longitude_e7,
                o.altitude_mm,
                h.now_us(),
                &mut b,
            ) {
                h.send_reply(sink, &b[..n]);
                *seq = seq.wrapping_add(1);
            }
        }
        GcsInboundFrame::LogRequestEnd { .. } => h.stop_log_download_job(),
        GcsInboundFrame::LogErase { .. } => h.erase_logs().await,
        GcsInboundFrame::FileTransferProtocol { msg: _, .. } => {
            let mut b = [0u8; 280];
            let (n, rev) = h.handle_mavftp(*seq, raw, &mut b).await;
            if let Some(n) = n {
                h.send_reply(sink, &b[..n]);
                *seq = seq.wrapping_add(1);
            }
            if let Some(r) = rev {
                h.notify_wasm_hot_reload(r);
            }
        }
        GcsInboundFrame::CommandAck { .. } | GcsInboundFrame::Timesync(_) => {}
    }
}

async fn command_long<H: GcsHost>(
    h: &mut H,
    c: CommandLong,
    _raw: &[u8],
    seq: &mut u8,
    sink: MavLinkSink,
) {
    if c.target_system != 0 && c.target_system != h.sys_id() {
        return;
    }
    let result = if let Some(v) = parse_v04_command(&c) {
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
    } else {
        match c.parse() {
            ParsedCommandLong::ArmDisarm { arm, force } => {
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
            ParsedCommandLong::PreflightRebootShutdown { autopilot, .. } => {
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
            ParsedCommandLong::RequestMessage { message_id, .. } => {
                match message_id {
                    MSG_ID_AUTOPILOT_VERSION_U32 => {
                        emit_autopilot_version(h.sys_id(), seq, h.uid_u64(), |x| {
                            h.send_reply(sink, x)
                        })
                    }
                    MSG_ID_PROTOCOL_VERSION => {
                        emit_protocol_version(h.sys_id(), seq, |x| h.send_reply(sink, x))
                    }
                    MSG_ID_HOME_POSITION | MSG_ID_GPS_GLOBAL_ORIGIN => {
                        let s = h.read_snapshot().to_telemetry_input(
                            &h.read_power(),
                            h.usb_connected(),
                            h.rc_rssi(),
                            h.cpu_load_permille(),
                            h.free_mem_bytes(),
                        );
                        emit_home_position(h.sys_id(), seq, &s, |x| h.send_reply(sink, x));
                    }
                    MSG_ID_SENSOR_OFFSETS => {
                        let s = h.read_snapshot().to_telemetry_input(
                            &h.read_power(),
                            h.usb_connected(),
                            h.rc_rssi(),
                            h.cpu_load_permille(),
                            h.free_mem_bytes(),
                        );
                        emit_sensor_offsets(h.sys_id(), seq, &s, &h.read_current_params(), |x| {
                            h.send_reply(sink, x)
                        });
                    }
                    MSG_ID_ATTITUDE_TARGET => {
                        let s = h.read_snapshot().to_telemetry_input(
                            &h.read_power(),
                            h.usb_connected(),
                            h.rc_rssi(),
                            h.cpu_load_permille(),
                            h.free_mem_bytes(),
                        );
                        emit_attitude_target(
                            h.sys_id(),
                            seq,
                            (h.now_us() / 1000) as u32,
                            &s,
                            |x| h.send_reply(sink, x),
                        );
                    }
                    MSG_ID_STATUSTEXT => {
                        let p = h.get_core_params().await;
                        let b = h.board_info();
                        emit_ardupilot_banner(&b, &p, h.sys_id(), seq, |x| h.send_reply(sink, x));
                    }
                    _ => {}
                }
                MAV_RESULT_ACCEPTED
            }
            ParsedCommandLong::Other { command, params } => match command {
                MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES => {
                    emit_autopilot_version(h.sys_id(), seq, h.uid_u64(), |x| h.send_reply(sink, x));
                    MAV_RESULT_ACCEPTED
                }
                MAV_CMD_DO_SEND_BANNER => {
                    let p = h.get_core_params().await;
                    let b = h.board_info();
                    emit_ardupilot_banner(&b, &p, h.sys_id(), seq, |x| h.send_reply(sink, x));
                    MAV_RESULT_ACCEPTED
                }
                MAV_CMD_SET_MESSAGE_INTERVAL => MAV_RESULT_ACCEPTED,
                MAV_CMD_DO_DIGICAM_CONTROL => {
                    if params[0] >= 0.5 {
                        h.trigger_camera();
                        h.broadcast_statustext(6, "Camera trigger");
                    }
                    MAV_RESULT_ACCEPTED
                }
                MAV_CMD_DO_MOUNT_CONTROL => MAV_RESULT_ACCEPTED,
                MAV_CMD_AM32_SET_DIRECTION => {
                    let m = if params[0].is_finite() && params[0] >= 0.0 {
                        libm::roundf(params[0]) as u8
                    } else {
                        0
                    };
                    let s = h.read_snapshot();
                    if s.armed
                        || s.motor_test_active
                        || s.dshot_rate_khz == 0
                        || h.is_safety_engaged()
                        || m == 0
                        || (m & !0x0f) != 0
                    {
                        MAV_RESULT_DENIED
                    } else if h.request_am32_direction(m, params[1] >= 0.5) {
                        h.broadcast_statustext(6, "AM32 direction command queued");
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                }
                MAV_CMD_AM32_READ_PARAMS => {
                    let m = libm::roundf(params[0].max(0.0)) as u8;
                    let s = h.read_snapshot();
                    if s.armed
                        || s.motor_test_active
                        || h.is_safety_engaged()
                        || m == 0
                        || (m & !0x0f) != 0
                    {
                        MAV_RESULT_DENIED
                    } else if h.request_am32_read_params(m) {
                        h.broadcast_statustext(6, "AM32 EEPROM read queued");
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                }
                MAV_CMD_AM32_WRITE_PARAM => {
                    let m = libm::roundf(params[0].max(0.0)) as u8;
                    let off = libm::roundf(params[1]) as u8;
                    let val = if params[2].is_finite() && params[2] >= 0.0 && params[2] <= 255.0 {
                        Some(libm::roundf(params[2]) as u8)
                    } else {
                        None
                    };
                    let s = h.read_snapshot();
                    if s.armed
                        || s.motor_test_active
                        || h.is_safety_engaged()
                        || m == 0
                        || (m & !0x0f) != 0
                        || off < 5
                        || off >= AM32_EEPROM_LEN as u8
                        || !params[2].is_finite()
                        || params[2] > 255.0
                    {
                        MAV_RESULT_DENIED
                    } else if h.request_am32_write_param(m, off, val) {
                        h.broadcast_statustext(6, "AM32 EEPROM write queued");
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                }
                MAV_CMD_DO_SET_HOME => {
                    let s = h.read_snapshot();
                    let (lat, lon, alt) = if params[0] >= 0.5 {
                        (s.gps_lat_e7, s.gps_lon_e7, s.alt_m)
                    } else {
                        (
                            (params[4] * 1e7) as i32,
                            (params[5] * 1e7) as i32,
                            params[6],
                        )
                    };
                    h.request_set_home(lat, lon, alt);
                    let mut hs = s;
                    hs.home_lat_e7 = lat;
                    hs.home_lon_e7 = lon;
                    hs.home_alt_mm = (alt * 1000.0) as i32;
                    let ti = hs.to_telemetry_input(
                        &h.read_power(),
                        h.usb_connected(),
                        h.rc_rssi(),
                        h.cpu_load_permille(),
                        h.free_mem_bytes(),
                    );
                    emit_home_position(h.sys_id(), seq, &ti, |x| h.send_reply(sink, x));
                    MAV_RESULT_ACCEPTED
                }
                MAV_CMD_DO_SET_SERVO => {
                    if h.set_aux_servo_override(params[0].max(0.0) as u8, params[1].max(0.0) as u16)
                    {
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                }
                MAV_CMD_DO_CHANGE_SPEED => {
                    if params[1].is_finite() && (0.5..=25.0).contains(&params[1]) {
                        let _ = h.set_core_param("WPNAV_SPEED", params[1]).await;
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                }
                MAV_CMD_PREFLIGHT_STORAGE => match params[0].max(0.0) as u8 {
                    0 => MAV_RESULT_ACCEPTED,
                    1 => {
                        h.save_params_to_nv().await;
                        h.broadcast_statustext(6, "Parameters saved to FRAM");
                        MAV_RESULT_ACCEPTED
                    }
                    2 => {
                        h.reset_params_to_defaults().await;
                        h.broadcast_statustext(4, "Parameters reset to defaults");
                        MAV_RESULT_ACCEPTED
                    }
                    _ => MAV_RESULT_UNSUPPORTED,
                },
                MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                    h.request_mode_switch(FlightMode::Rtl);
                    MAV_RESULT_ACCEPTED
                }
                MAV_CMD_NAV_LAND => {
                    h.request_mode_switch(FlightMode::Land);
                    MAV_RESULT_ACCEPTED
                }
                MAV_CMD_NAV_TAKEOFF => {
                    let s = h.read_snapshot();
                    if !s.armed {
                        h.broadcast_statustext(3, "PreArm: Vehicle not armed");
                        MAV_RESULT_DENIED
                    } else {
                        h.request_guided_target_ned([
                            s.pos_ned[0],
                            s.pos_ned[1],
                            -if params[6].is_finite() && params[6] > 0.5 {
                                params[6].clamp(1.0, 200.0)
                            } else {
                                10.0
                            },
                        ]);
                        h.request_mode_switch(FlightMode::Guided);
                        MAV_RESULT_ACCEPTED
                    }
                }
                MAV_CMD_MISSION_START => {
                    h.request_mode_switch(FlightMode::Auto);
                    MAV_RESULT_ACCEPTED
                }
                MAV_CMD_DO_SET_MODE => {
                    let s = h.read_snapshot();
                    let custom = params[1].max(0.0) as u32;
                    if let Some(mode) =
                        rp_vehicles::from_ardupilot_custom_mode(s.vehicle_class, custom)
                    {
                        h.request_mode_switch(mode);
                        h.log_mode_change(custom as u8, 2).await;
                        MAV_RESULT_ACCEPTED
                    } else {
                        MAV_RESULT_DENIED
                    }
                }
                _ => MAV_RESULT_UNSUPPORTED,
            },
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

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::sync::Arc;
    use std::task::{Context, Poll, Wake, Waker};
    use std::vec::Vec;
    struct NoopWake;
    impl Wake for NoopWake {
        fn wake(self: Arc<Self>) {}
    }
    fn block_on<F: core::future::Future>(f: F) -> F::Output {
        let waker = Waker::from(Arc::new(NoopWake));
        let mut cx = Context::from_waker(&waker);
        let mut f = std::pin::pin!(f);
        loop {
            if let Poll::Ready(v) = f.as_mut().poll(&mut cx) {
                return v;
            }
        }
    }
    struct MockGcsHost {
        snapshot: RtSnapshot,
        control: RtControlInput,
        safety: bool,
        replies: Vec<Vec<u8>>,
        texts: Vec<(u8, &'static str)>,
        tones: Vec<TonePattern>,
        reboot: Option<u8>,
        arm: Option<bool>,
        mode: Option<FlightMode>,
        home: Option<(i32, i32, f32)>,
        guided: Option<[f32; 3]>,
        landing: Option<LandingTargetObservation>,
        adsb: Option<TrafficTarget>,
        mission: GcsMissionState,
        syncs: Vec<MissionSyncCmd>,
    }
    impl MockGcsHost {
        fn new() -> Self {
            Self {
                snapshot: RtSnapshot::default(),
                control: RtControlInput::default(),
                safety: false,
                replies: Vec::new(),
                texts: Vec::new(),
                tones: Vec::new(),
                reboot: None,
                arm: None,
                mode: None,
                home: None,
                guided: None,
                landing: None,
                adsb: None,
                mission: GcsMissionState::new(),
                syncs: Vec::new(),
            }
        }
    }
    impl GcsHost for MockGcsHost {
        fn now_us(&self) -> u64 {
            1_000_000
        }
        fn sys_id(&self) -> u8 {
            1
        }
        fn uid_u64(&self) -> u64 {
            0x1234
        }
        fn board_info(&self) -> rp_ap_compat::telemetry::TelemetryBoardInfo {
            rp_ap_compat::telemetry::TelemetryBoardInfo {
                fw_banner: "test",
                platform_banner: "test",
                board_name: "test",
                uid_words: (1, 2, 3),
                icm42688_ok: true,
                icm20689_1_ok: true,
                icm20689_2_ok: true,
                baro1_ok: true,
                baro2_ok: false,
                rm3100_spi1_ok: true,
                rm3100_spi2_ok: false,
                i2c_mag_kind: 0,
                fram_ok: true,
                sd_card_ok: false,
                renode_sim: true,
            }
        }
        fn read_snapshot(&self) -> RtSnapshot {
            self.snapshot
        }
        fn read_control_input(&self) -> RtControlInput {
            self.control
        }
        fn read_power(&self) -> PowerReadings {
            PowerReadings {
                batt_voltage_v: 16.0,
                batt_current_a: 0.0,
                vdd_5v_v: 5.0,
                vdd_3v3_v: 3.3,
                vservo_v: 0.0,
                batt_healthy: true,
                timestamp_us: 1,
            }
        }
        fn read_current_params(&self) -> CoreParams {
            CoreParams::default()
        }
        fn is_safety_engaged(&self) -> bool {
            self.safety
        }
        fn usb_connected(&self) -> bool {
            true
        }
        fn rc_rssi(&self) -> u8 {
            100
        }
        fn cpu_load_permille(&self) -> u16 {
            10
        }
        fn free_mem_bytes(&self) -> u32 {
            1_000_000
        }
        fn send_reply(&mut self, _: MavLinkSink, f: &[u8]) {
            self.replies.push(f.to_vec())
        }
        fn broadcast_statustext(&mut self, severity: u8, text: &str) {
            let text = if text == "Reboot denied: vehicle armed" {
                "Reboot denied: vehicle armed"
            } else {
                "other"
            };
            self.texts.push((severity, text))
        }
        fn mark_banner_sent(&mut self, _: MavLinkSink) -> bool {
            true
        }
        fn play_tone(&mut self, t: TonePattern) {
            self.tones.push(t)
        }
        async fn get_core_params(&mut self) -> CoreParams {
            CoreParams::default()
        }
        async fn get_ext_params(&mut self) -> ExtendedParams {
            ExtendedParams::default()
        }
        async fn set_core_param(&mut self, _: &str, _: f32) -> Option<(usize, CoreParams)> {
            None
        }
        async fn set_ext_param(&mut self, _: &str, _: f32) -> Option<usize> {
            None
        }
        async fn reset_params_to_defaults(&mut self) {}
        async fn save_params_to_nv(&mut self) {}
        fn schedule_param_dump(&mut self, _: MavLinkSink) {}
        fn schedule_param_echo(&mut self, _: MavLinkSink, _: usize) {}
        fn on_core_param_updated(&mut self, _: &str, _: &CoreParams) {}
        fn apply_rc_override(&mut self, _: [u16; 18]) {}
        fn set_arm_request(&mut self, a: bool) {
            self.arm = Some(a)
        }
        fn request_mode_switch(&mut self, m: FlightMode) {
            self.mode = Some(m)
        }
        async fn log_mode_change(&mut self, _: u8, _: u8) {}
        fn request_set_home(&mut self, a: i32, b: i32, c: f32) {
            self.home = Some((a, b, c))
        }
        fn request_guided_target_ned(&mut self, p: [f32; 3]) {
            self.guided = Some(p)
        }
        fn request_guided_attitude(&mut self, _: GuidedAttitudeCommand) {}
        fn request_obstacle_sector(&mut self, _: usize, _: f32) {}
        fn request_landing_target(&mut self, o: LandingTargetObservation) {
            self.landing = Some(o)
        }
        fn request_adsb_target(&mut self, t: TrafficTarget) {
            self.adsb = Some(t)
        }
        fn set_aux_servo_override(&mut self, _: u8, _: u16) -> bool {
            true
        }
        fn start_motor_test(&mut self, _: MotorTestRequest) -> Result<(), MotorTestRejectReason> {
            Ok(())
        }
        fn request_calibration(&mut self, _: CalCommand) {}
        fn take_pending_accel_face(&mut self) -> u8 {
            0
        }
        fn request_mag_cal_start(&mut self, _: bool) {}
        fn request_mag_cal_accept(&mut self) {}
        fn request_mag_cal_cancel(&mut self) {}
        fn request_reboot(&mut self, m: u8) {
            self.reboot = Some(m)
        }
        fn trigger_camera(&mut self) {}
        fn request_am32_direction(&mut self, _: u8, _: bool) -> bool {
            true
        }
        fn request_am32_read_params(&mut self, _: u8) -> bool {
            true
        }
        fn request_am32_write_param(&mut self, _: u8, _: u8, _: Option<u8>) -> bool {
            true
        }
        async fn with_mission_state<R>(&mut self, f: impl FnOnce(&mut GcsMissionState) -> R) -> R {
            f(&mut self.mission)
        }
        fn push_mission_sync(&mut self, c: MissionSyncCmd) {
            self.syncs.push(c)
        }
        async fn blackbox_ram_used_bytes(&mut self) -> u32 {
            0
        }
        fn current_log_id(&self) -> u16 {
            1
        }
        fn set_log_download_job(&mut self, _: LogDownloadJob) {}
        fn stop_log_download_job(&mut self) {}
        async fn erase_logs(&mut self) {}
        async fn handle_mavftp(
            &mut self,
            _: u8,
            _: &[u8],
            _: &mut [u8; 280],
        ) -> (Option<usize>, Option<u32>) {
            (None, None)
        }
        fn notify_wasm_hot_reload(&mut self, _: u32) {}
    }
    fn command(command: u16, target: u8, p0: f32) -> GcsInboundFrame {
        GcsInboundFrame::CommandLong(CommandLong {
            src_sys_id: 42,
            src_comp_id: 7,
            target_system: target,
            target_component: 1,
            command,
            confirmation: 0,
            params: [p0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        })
    }
    fn run(h: &mut MockGcsHost, f: GcsInboundFrame) {
        let mut seq = 0;
        block_on(handle_gcs_frame(h, f, &[], &mut seq, MavLinkSink::Usb));
    }
    #[test]
    fn armed_reboot_is_denied_and_disarmed_reboot_succeeds() {
        let mut h = MockGcsHost::new();
        h.snapshot.armed = true;
        run(&mut h, command(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1, 1.0));
        assert_eq!(h.reboot, None);
        assert!(h
            .texts
            .iter()
            .any(|x| x.1 == "Reboot denied: vehicle armed"));
        h.snapshot.armed = false;
        run(&mut h, command(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1, 1.0));
        assert_eq!(h.reboot, Some(1));
    }
    #[test]
    fn command_long_ignores_wrong_target_system() {
        let mut h = MockGcsHost::new();
        run(&mut h, command(MAV_CMD_COMPONENT_ARM_DISARM, 2, 1.0));
        assert!(h.replies.is_empty());
        assert_eq!(h.arm, None);
    }
    #[test]
    fn non_mission_count_returns_unsupported_without_clearing_mission() {
        let mut h = MockGcsHost::new();
        assert!(h.mission.store.set_item(MissionItem::default()));
        run(
            &mut h,
            GcsInboundFrame::MissionCount(MissionCount {
                src_sys_id: 42,
                src_comp_id: 7,
                count: 2,
                target_system: 1,
                target_component: 1,
                mission_type: 1,
            }),
        );
        assert_eq!(h.mission.store.len(), 1);
        assert!(h.syncs.is_empty());
        assert!(!h.replies.is_empty());
    }
    #[test]
    fn set_position_target_global_int_sets_guided_target_not_home() {
        let mut h = MockGcsHost::new();
        h.snapshot.home_valid = true;
        h.snapshot.home_lat_e7 = 100000000;
        h.snapshot.home_lon_e7 = 200000000;
        handle_common_offboard_frame(
            &mut h,
            CommonInbound::SetPositionTargetGlobalInt(
                rp_ap_compat::mavlink_common::SetPositionTargetGlobalInt {
                    src_sys_id: 42,
                    src_comp_id: 7,
                    time_boot_ms: 0,
                    target_system: 1,
                    target_component: 1,
                    coordinate_frame: 6,
                    type_mask: 0,
                    latitude_e7: 100001000,
                    longitude_e7: 200001000,
                    altitude_m: 5.0,
                    velocity_ned: [0.0; 3],
                    acceleration_ned: [0.0; 3],
                    yaw_rad: 0.0,
                    yaw_rate_rad_s: 0.0,
                },
            ),
        );
        assert!(h.guided.is_some());
        assert_eq!(h.home, None);
    }
    #[test]
    fn mission_upload_zero_count_out_of_sequence_and_clear_all() {
        let mut h = MockGcsHost::new();
        run(
            &mut h,
            GcsInboundFrame::MissionCount(MissionCount {
                src_sys_id: 42,
                src_comp_id: 7,
                count: 0,
                target_system: 1,
                target_component: 1,
                mission_type: 0,
            }),
        );
        run(
            &mut h,
            GcsInboundFrame::MissionItemInt(MissionItemInt {
                src_sys_id: 42,
                src_comp_id: 7,
                seq: 1,
                mission_type: 0,
                ..MissionItemInt::default()
            }),
        );
        run(
            &mut h,
            GcsInboundFrame::MissionClearAll(MissionClearAll {
                src_sys_id: 42,
                src_comp_id: 7,
                target_system: 1,
                target_component: 1,
                mission_type: 0,
            }),
        );
        assert!(!h.replies.is_empty());
    }
    #[test]
    fn set_mode_and_do_set_mode_decode_ardupilot_custom_modes() {
        let mut h = MockGcsHost::new();
        let c =
            rp_vehicles::to_ardupilot_custom_mode(h.snapshot.vehicle_class, FlightMode::Stabilize);
        run(
            &mut h,
            GcsInboundFrame::SetMode(SetMode {
                src_sys_id: 42,
                src_comp_id: 7,
                custom_mode: c,
                target_system: 1,
                base_mode: 0,
            }),
        );
        assert_eq!(h.mode, Some(FlightMode::Stabilize));
        run(&mut h, command(MAV_CMD_DO_SET_MODE, 1, c as f32));
        assert_eq!(h.mode, Some(FlightMode::Stabilize));
    }
    #[test]
    fn arm_disarm_denied_when_safety_engaged_and_accepted_when_ready() {
        let mut h = MockGcsHost::new();
        h.snapshot.prearm_mask = 0;
        h.control.rc.failsafe = false;
        h.safety = true;
        run(&mut h, command(MAV_CMD_COMPONENT_ARM_DISARM, 1, 1.0));
        assert_eq!(h.arm, None);
        assert!(h.tones.contains(&TonePattern::CalFail));
        h.safety = false;
        run(&mut h, command(MAV_CMD_COMPONENT_ARM_DISARM, 1, 1.0));
        assert_eq!(h.arm, Some(true));
    }
    #[test]
    fn request_message_and_service_frames_emit_valid_v2_and_canonical_targets() {
        let mut h = MockGcsHost::new();
        for id in [
            MSG_ID_AUTOPILOT_VERSION_U32,
            MSG_ID_HOME_POSITION,
            MSG_ID_SENSOR_OFFSETS,
            MSG_ID_ATTITUDE_TARGET,
        ] {
            run(&mut h, command(512, 1, id as f32));
            assert!(h.replies.last().is_some_and(|x| x[0] == 0xfd));
        }
        handle_service_frame(
            &mut h,
            ServiceInbound::LandingTarget(rp_ap_compat::mavlink_services::LandingTargetMsg {
                src_sys_id: 42,
                src_comp_id: 7,
                time_usec: 3,
                angle_x_rad: 0.0,
                angle_y_rad: 0.0,
                distance_m: 2.0,
                size_x_rad: 0.1,
                size_y_rad: 0.1,
                target_num: 0,
                frame: 0,
                x: 1.0,
                y: 2.0,
                z: 2.0,
                target_type: 0,
                position_valid: 1,
            }),
        );
        assert!(h.landing.is_some());
        handle_service_frame(
            &mut h,
            ServiceInbound::AdsbVehicle(rp_ap_compat::mavlink_services::AdsbVehicleMsg {
                src_sys_id: 42,
                src_comp_id: 7,
                icao: 9,
                latitude_e7: 1,
                longitude_e7: 2,
                altitude_m: 3.0,
                heading_rad: 0.0,
                horizontal_speed_mps: 0.0,
                vertical_speed_mps: 0.0,
                flags: 0,
                squawk: 0,
                altitude_type: 0,
                emitter_type: 0,
                tslc_s: 0,
            }),
        );
        assert_eq!(h.adsb.map(|x| x.icao), Some(9));
    }
}
