#![forbid(unsafe_code)]
#![allow(clippy::possible_missing_else)]

//! Board independent MAVLink command router.
//!
//! This module contains only protocol decisions.  Hardware access is supplied by
//! [`GcsHost`], which keeps the router usable by boards and by the simulator.

use rp_ap_compat::{mavlink_common::CommonInbound, mavlink_ext::*, mavlink_gcs::*, mavlink_services::ServiceInbound};
use rp_ap_compat::mavlink_ardupilot::encode_timesync;
use rp_ap_compat::telemetry::{emit_ardupilot_banner, emit_autopilot_version, emit_protocol_version, emit_param_by_combined_index};
use rp_params::{CoreParams, ExtendedParams};
use rp_vehicles::FlightMode;
use crate::{CalCommand, GuidedAttitudeCommand, PowerReadings, RtControlInput, RtSnapshot};
use rp_flight_core::{MissionItem, MotorTestRequest, MotorTestRejectReason};
use rp_math::{BodyFrd, Quat, WorldNed};

pub const MAV_CMD_DO_SET_MODE: u16 = 176;
pub const MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES: u16 = 520;
pub const MSG_ID_AUTOPILOT_VERSION_U32: u32 = 148;
pub const MAV_CMD_DO_DIGICAM_CONTROL: u16 = 203;
pub const MAV_CMD_DO_MOUNT_CONTROL: u16 = 205;
pub const MAV_CMD_AM32_SET_DIRECTION: u16 = 42430;
pub const MAV_CMD_AM32_READ_PARAMS: u16 = 42431;
pub const MAV_CMD_AM32_WRITE_PARAM: u16 = 42432;
pub const AM32_EEPROM_LEN: usize = 192;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum MavLinkSink { Usb, Telem1 }

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TonePattern { Accepted, Rejected, Calibration }

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct LandingTargetObservation { pub timestamp_us: u64, pub x_body_m: f32, pub y_body_m: f32, pub distance_m: f32, pub size_rad: f32, pub valid: bool }
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TrafficTarget { pub icao: u32, pub lat_e7: i32, pub lon_e7: i32, pub altitude_m: f32, pub heading_rad: f32, pub horizontal_speed_mps: f32, pub vertical_speed_mps: f32, pub age_s: f32, pub valid: bool }
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct GuidedAttitudeInput { pub quaternion_wxyz: [f32; 4], pub thrust: f32, pub rate_only: bool }
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum MissionSyncCmd { Clear, SetItem(MissionItem) }
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct LogDownloadJob { pub active: bool, pub id: u16, pub next_ofs: u32, pub end_ofs: u32 }
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct GcsMissionState { pub items: [Option<MissionItem>; 64], pub upload_active: bool, pub upload_expected: u16, pub upload_next_seq: u16 }
impl GcsMissionState { pub const fn new() -> Self { Self { items: [None; 64], upload_active: false, upload_expected: 0, upload_next_seq: 0 } } }

#[allow(async_fn_in_trait)]
pub trait GcsHost {
    fn now_us(&self) -> u64; fn sys_id(&self) -> u8; fn uid_u64(&self) -> u64;
    fn board_info(&self) -> rp_ap_compat::telemetry::TelemetryBoardInfo;
    fn read_snapshot(&self) -> RtSnapshot; fn read_control_input(&self) -> RtControlInput; fn read_power(&self) -> PowerReadings;
    fn read_current_params(&self) -> CoreParams; fn is_safety_engaged(&self) -> bool; fn usb_connected(&self) -> bool;
    fn rc_rssi(&self) -> u8; fn cpu_load_permille(&self) -> u16; fn free_mem_bytes(&self) -> u32;
    fn send_reply(&mut self, sink: MavLinkSink, frame: &[u8]); fn broadcast_statustext(&mut self, severity: u8, text: &str);
    fn mark_banner_sent(&mut self, sink: MavLinkSink) -> bool; fn play_tone(&mut self, tone: TonePattern);
    async fn get_core_params(&mut self) -> CoreParams; async fn get_ext_params(&mut self) -> ExtendedParams;
    async fn set_core_param(&mut self, name: &str, value: f32) -> Option<(usize, CoreParams)>; async fn set_ext_param(&mut self, name: &str, value: f32) -> Option<usize>;
    async fn reset_params_to_defaults(&mut self); async fn save_params_to_nv(&mut self);
    fn schedule_param_dump(&mut self, sink: MavLinkSink); fn schedule_param_echo(&mut self, sink: MavLinkSink, combined_idx: usize);
    fn on_core_param_updated(&mut self, name: &str, new_params: &CoreParams);
    fn apply_rc_override(&mut self, chan_raw: [u16; 18]); fn set_arm_request(&mut self, arm: bool); fn request_mode_switch(&mut self, mode: FlightMode);
    async fn log_mode_change(&mut self, custom_mode: u8, reason: u8); fn request_set_home(&mut self, lat_e7: i32, lon_e7: i32, alt_m: f32);
    fn request_guided_target_ned(&mut self, target_ned: [f32; 3]); fn request_guided_attitude(&mut self, cmd: GuidedAttitudeCommand);
    fn request_obstacle_sector(&mut self, sector: usize, distance_m: f32); fn request_landing_target(&mut self, obs: LandingTargetObservation); fn request_adsb_target(&mut self, target: TrafficTarget);
    fn set_aux_servo_override(&mut self, ch_1based: u8, pwm_us: u16) -> bool; fn start_motor_test(&mut self, req: MotorTestRequest) -> Result<(), MotorTestRejectReason>;
    fn request_calibration(&mut self, cmd: CalCommand); fn take_pending_accel_face(&mut self) -> u8; fn request_mag_cal_start(&mut self, autosave: bool); fn request_mag_cal_accept(&mut self); fn request_mag_cal_cancel(&mut self);
    fn request_reboot(&mut self, mode: u8); fn trigger_camera(&mut self); fn request_am32_direction(&mut self, mask: u8, reversed: bool) -> bool; fn request_am32_read_params(&mut self, mask: u8) -> bool; fn request_am32_write_param(&mut self, mask: u8, offset: u8, value: Option<u8>) -> bool;
    async fn with_mission_state<R>(&mut self, f: impl FnOnce(&mut GcsMissionState) -> R) -> R; fn push_mission_sync(&mut self, cmd: MissionSyncCmd);
    async fn blackbox_ram_used_bytes(&mut self) -> u32; fn current_log_id(&self) -> u16; fn set_log_download_job(&mut self, job: LogDownloadJob); fn stop_log_download_job(&mut self); async fn erase_logs(&mut self);
    async fn handle_mavftp(&mut self, reply_seq: u8, raw_frame: &[u8], out_buf: &mut [u8; 280]) -> (Option<usize>, Option<u32>); fn notify_wasm_hot_reload(&mut self, rev: u32);
}

fn ack<H: GcsHost>(h: &mut H, sink: MavLinkSink, seq: &mut u8, cmd: u16, result: u8) {
    let mut b = [0u8; 280]; if let Some(n) = encode_command_ack(h.sys_id(), 1, *seq, cmd, result, &mut b) { h.send_reply(sink, &b[..n]); *seq = seq.wrapping_add(1); }
}
fn mission_ack<H: GcsHost>(h: &mut H, sink: MavLinkSink, seq: &mut u8, target: u8, ty: u8, result: u8) {
    let mut b=[0u8;280]; if let Some(n)=encode_mission_ack(h.sys_id(),1,*seq,target,1,result,ty,&mut b) { h.send_reply(sink,&b[..n]); *seq=seq.wrapping_add(1); }
}

pub fn handle_service_frame<H: GcsHost>(h: &mut H, service: ServiceInbound) {
    match service {
        ServiceInbound::DistanceSensor(m) if m.current_distance_cm > 0 => h.request_obstacle_sector(m.orientation as usize % rp_flight_core::AVOIDANCE_SECTORS, m.current_distance_cm as f32 * 0.01),
        ServiceInbound::ObstacleDistance(m) => { for (i, d) in m.distances_cm.iter().enumerate() { if *d != 0 && *d != u16::MAX { let mut a = libm::fmodf(m.angle_offset_rad + i as f32 * m.increment_f_rad, core::f32::consts::TAU); if a < 0.0 { a += core::f32::consts::TAU; } h.request_obstacle_sector((a / core::f32::consts::TAU * rp_flight_core::AVOIDANCE_SECTORS as f32) as usize % rp_flight_core::AVOIDANCE_SECTORS, *d as f32 * 0.01); } } }
        ServiceInbound::LandingTarget(m) => { let d=m.distance_m.max(0.0); h.request_landing_target(LandingTargetObservation { timestamp_us:m.time_usec, x_body_m:if m.position_valid!=0 {m.x} else {libm::tanf(m.angle_x_rad)*d}, y_body_m:if m.position_valid!=0 {m.y} else {libm::tanf(m.angle_y_rad)*d}, distance_m:d, size_rad:m.size_x_rad.max(m.size_y_rad), valid:m.position_valid!=0 || d>0.0 }); }
        ServiceInbound::AdsbVehicle(m) => h.request_adsb_target(TrafficTarget { icao:m.icao, lat_e7:m.latitude_e7, lon_e7:m.longitude_e7, altitude_m:m.altitude_m, heading_rad:m.heading_rad, horizontal_speed_mps:m.horizontal_speed_mps, vertical_speed_mps:m.vertical_speed_mps, age_s:0.0, valid:true }),
        ServiceInbound::TerrainData(_) | ServiceInbound::DistanceSensor(_) => {}
    }
}

pub fn handle_common_offboard_frame<H: GcsHost>(h: &mut H, common: CommonInbound) {
    match common {
        CommonInbound::SetAttitudeTarget(t) => { if t.target_system != 0 && t.target_system != h.sys_id() { return; } let q=Quat::<BodyFrd,WorldNed>::from_wxyz_normalized(t.q[0],t.q[1],t.q[2],t.q[3]); h.request_guided_attitude(GuidedAttitudeCommand { target_att:q, collective_thrust:t.thrust.clamp(0.0,1.0), attitude_mode:if t.type_mask&0x80!=0 {rp_control::AttitudeControlMode::RateOnly} else {rp_control::AttitudeControlMode::GeometricSo3} }); }
        CommonInbound::SetPositionTargetLocalNed(t) => { if t.target_system != 0 && t.target_system != h.sys_id() { return; } let s=h.read_snapshot(); let p=if t.type_mask&7==0 {t.position_ned} else {[s.pos_ned[0]+t.velocity_ned[0]*0.1,s.pos_ned[1]+t.velocity_ned[1]*0.1,s.pos_ned[2]+t.velocity_ned[2]*0.1]}; h.request_guided_target_ned(p); }
        CommonInbound::SetPositionTargetGlobalInt(t) => h.request_set_home(t.latitude_e7,t.longitude_e7,t.altitude_m),
        CommonInbound::CommandInt(c) if c.command == 21 => h.request_mode_switch(FlightMode::Land),
        CommonInbound::CommandInt(c) if c.command == 20 => h.request_mode_switch(FlightMode::Rtl),
        _ => {}
    }
}

pub async fn handle_gcs_frame<H: GcsHost>(h: &mut H, frame: GcsInboundFrame, raw: &[u8], seq: &mut u8, sink: MavLinkSink) {
    match frame {
        GcsInboundFrame::Heartbeat {..} | GcsInboundFrame::RequestDataStream(_) => { if !h.mark_banner_sent(sink) { let p=h.get_core_params().await; let b=h.board_info(); emit_ardupilot_banner(&b,&p,h.sys_id(),seq,|x|h.send_reply(sink,x)); } }
        GcsInboundFrame::ParamRequestList {..} => h.schedule_param_dump(sink),
        GcsInboundFrame::ParamRequestRead(r) => { let core=h.get_core_params().await; let ext=h.get_ext_params().await; let idx=if r.param_index>=0 {Some(r.param_index as usize)} else {core::str::from_utf8(&r.param_id).ok().and_then(|n|CoreParams::find_index(n.trim_end_matches('\0')).or_else(||ExtendedParams::<768>::find_index(n.trim_end_matches('\0')).map(|i|CoreParams::param_count()+i)))}; if let Some(i)=idx { if emit_param_by_combined_index(h.sys_id(),seq,&core,&ext,i,|x|h.send_reply(sink,x)) { h.schedule_param_echo(sink,i); } } }
        GcsInboundFrame::ParamSet {name_buf,name_len,value,..} => { if let Ok(n)=core::str::from_utf8(&name_buf[..name_len]) { if let Some((i,p))=h.set_core_param(n,value).await {h.on_core_param_updated(n,&p);h.schedule_param_echo(sink,i);} else if let Some(i)=h.set_ext_param(n,value).await {h.schedule_param_echo(sink,CoreParams::param_count()+i);} } }
        GcsInboundFrame::RcChannelsOverride(o) => { let mut c=[u16::MAX;18]; c[..8].copy_from_slice(&o.chan_raw); h.apply_rc_override(c) },
        GcsInboundFrame::SetMode(m) => { if m.target_system==0 || m.target_system==h.sys_id() { h.request_mode_switch(match m.custom_mode as u8 { 4=>FlightMode::Guided, 5=>FlightMode::Loiter, 6=>FlightMode::Rtl, 9=>FlightMode::Land, _=>FlightMode::Stabilize }); h.log_mode_change(m.custom_mode as u8,m.base_mode).await; } }
        GcsInboundFrame::CommandLong(c) => command_long(h,c,raw,seq,sink).await,
        GcsInboundFrame::MissionRequestList(r) => { let count=if r.mission_type==1 || r.mission_type==2 {0} else {h.with_mission_state(|s|s.items.iter().flatten().count() as u16).await}; let mut b=[0u8;280]; if let Some(n)=encode_mission_count(h.sys_id(),1,*seq,count,r.src_sys_id,r.src_comp_id,r.mission_type,&mut b){h.send_reply(sink,&b[..n]);*seq=seq.wrapping_add(1);} }
        GcsInboundFrame::MissionRequestInt(r) => { if let Some(item)=h.with_mission_state(|s|s.items.get(r.seq as usize).copied().flatten()).await { let i=MissionItemInt{src_sys_id:h.sys_id(),src_comp_id:1,param1:item.params[0],param2:item.params[1],param3:item.params[2],param4:item.params[3],x:item.x_lat_1e7,y:item.y_lon_1e7,z:item.z_alt_m,seq:item.seq,command:item.command,target_system:r.src_sys_id,target_component:r.src_comp_id,frame:item.frame,current:item.current as u8,autocontinue:item.autocontinue as u8,mission_type:r.mission_type}; let mut b=[0u8;280];if let Some(n)=encode_mission_item_int(h.sys_id(),1,*seq,&i,&mut b){h.send_reply(sink,&b[..n]);*seq=seq.wrapping_add(1);} } }
        GcsInboundFrame::MissionCount(m) => { if m.count>64 { mission_ack(h,sink,seq,m.src_sys_id,m.mission_type,MAV_MISSION_ERROR); } else { h.with_mission_state(|s| {s.items=[None;64];s.upload_active=true;s.upload_expected=m.count;s.upload_next_seq=0;}).await; h.push_mission_sync(MissionSyncCmd::Clear); } }
        GcsInboundFrame::MissionItemInt(i) => { h.with_mission_state(|s| {if s.upload_active && i.seq==s.upload_next_seq && i.seq<64 {s.items[i.seq as usize]=Some(MissionItem{seq:i.seq,frame:i.frame,command:i.command,current:i.current!=0,autocontinue:i.autocontinue!=0,params:[i.param1,i.param2,i.param3,i.param4],x_lat_1e7:i.x,y_lon_1e7:i.y,z_alt_m:i.z});s.upload_next_seq+=1;}}).await; let done=h.with_mission_state(|s|s.upload_active&&s.upload_next_seq>=s.upload_expected).await; if let Some(item)=h.with_mission_state(|s|s.items[i.seq as usize]).await {h.push_mission_sync(MissionSyncCmd::SetItem(item));} if done {h.with_mission_state(|s|s.upload_active=false).await;mission_ack(h,sink,seq,i.src_sys_id,i.mission_type,MAV_MISSION_ACCEPTED);} }
        GcsInboundFrame::MissionClearAll(_) => { h.with_mission_state(|s|*s=GcsMissionState::new()).await;h.push_mission_sync(MissionSyncCmd::Clear); }
        GcsInboundFrame::CommandAck {command,..} if command==MAV_CMD_ACCELCAL_VEHICLE_POS => { let _=h.take_pending_accel_face(); }
        GcsInboundFrame::Timesync(t) if t.tc1==0 => { let mut b=[0u8;280];if let Some(n)=encode_timesync(h.sys_id(),1,*seq,h.now_us() as i64,t.ts1,&mut b){h.send_reply(sink,&b[..n]);*seq=seq.wrapping_add(1);} }
        GcsInboundFrame::LogRequestEnd {..} => h.stop_log_download_job(), GcsInboundFrame::LogErase {..} => h.erase_logs().await,
        GcsInboundFrame::FileTransferProtocol {msg:_,..} => { let mut b=[0u8;280];let (n,rev)=h.handle_mavftp(*seq,raw,&mut b).await;if let Some(n)=n{h.send_reply(sink,&b[..n]);*seq=seq.wrapping_add(1);}if let Some(r)=rev{h.notify_wasm_hot_reload(r);} }
        GcsInboundFrame::LogRequestList(_) | GcsInboundFrame::LogRequestData(_) | GcsInboundFrame::SetGpsGlobalOrigin(_) | GcsInboundFrame::CommandAck {..} | GcsInboundFrame::Timesync(_) => {}
    }
}

async fn command_long<H: GcsHost>(h:&mut H,c:CommandLong,_raw:&[u8],seq:&mut u8,sink:MavLinkSink){
    match c.command { MAV_CMD_COMPONENT_ARM_DISARM => { let arm=c.params[0]>0.5;let force=(c.params[1]-21196.0).abs()<0.5;let s=h.read_snapshot();let ok=if arm {!h.is_safety_engaged()&&!s.rc_failsafe&&s.prearm_mask==0} else {force||s.on_ground};if ok{h.set_arm_request(arm);ack(h,sink,seq,c.command,MAV_RESULT_ACCEPTED);}else{ack(h,sink,seq,c.command,MAV_RESULT_DENIED);} }
    MAV_CMD_DO_MOTOR_TEST => {let r=MotorTestRequest{motor_seq_1based:c.params[0] as u8,throttle_type:rp_flight_core::MotorTestThrottleType::Percent,throttle_val:c.params[2],timeout_s:c.params[3],motor_count:c.params[4] as u8,test_order:c.params[5] as u8};let result=if h.start_motor_test(r).is_ok(){MAV_RESULT_ACCEPTED}else{MAV_RESULT_DENIED};ack(h,sink,seq,c.command,result);}
    MAV_CMD_PREFLIGHT_CALIBRATION => {if c.params[0]>0.5{h.request_calibration(CalCommand::Gyro);}if c.params[1]>0.5{h.request_calibration(CalCommand::AccelStart);}ack(h,sink,seq,c.command,MAV_RESULT_ACCEPTED);}
    MAV_CMD_REQUEST_MESSAGE => {let id=c.params[0] as u32;match id{MSG_ID_AUTOPILOT_VERSION_U32=>emit_autopilot_version(h.sys_id(),seq,h.uid_u64(),|x|h.send_reply(sink,x)),_=>{if id==300{emit_protocol_version(h.sys_id(),seq,|x|h.send_reply(sink,x));}}}ack(h,sink,seq,c.command,MAV_RESULT_ACCEPTED);}
    MAV_CMD_DO_DIGICAM_CONTROL=>{h.trigger_camera();ack(h,sink,seq,c.command,MAV_RESULT_ACCEPTED)}
    MAV_CMD_AM32_SET_DIRECTION=>{let ok=h.request_am32_direction(c.params[0] as u8,c.params[1]>0.5);ack(h,sink,seq,c.command,if ok{MAV_RESULT_ACCEPTED}else{MAV_RESULT_FAILED})}
    _=>ack(h,sink,seq,c.command,MAV_RESULT_UNSUPPORTED)
    }
}








