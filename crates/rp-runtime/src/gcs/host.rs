//! Board services the MAVLink router depends on.

use super::MavLinkSink;
use crate::state::{
    CalCommand, GcsMissionState, GuidedAttitudeCommand, LogDownloadJob, MissionSyncCmd,
    PowerReadings, RtControlInput, RtSnapshot, TonePattern,
};
use rp_flight_core::{
    LandingTargetObservation, MotorTestRejectReason, MotorTestRequest, TrafficTarget,
};
use rp_params::{CoreParams, ExtendedParams};
use rp_vehicles::FlightMode;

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
    /// Checks the MAVLink v2 signature of a raw inbound frame. The default accepts
    /// everything (`Disabled`); a board with signing configured returns its
    /// `MavlinkSigner::verify_frame` result.
    fn verify_inbound_signature(
        &mut self,
        _raw_frame: &[u8],
    ) -> rp_ap_compat::mavlink_signing::VerifyResult {
        rp_ap_compat::mavlink_signing::VerifyResult::Disabled
    }
}
