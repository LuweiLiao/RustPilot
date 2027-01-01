//! In-memory `GcsHost` that records what the router asked the board to do.

extern crate std;
use super::{GcsHost, MavLinkSink};
use crate::state::{
    CalCommand, GcsMissionState, GuidedAttitudeCommand, LogDownloadJob, MissionSyncCmd,
    PowerReadings, RtControlInput, RtSnapshot, TonePattern,
};
use rp_ap_compat::mavlink_signing::{MavlinkSigner, VerifyResult};
use rp_flight_core::{
    LandingTargetObservation, MotorTestRejectReason, MotorTestRequest, TrafficTarget,
};
use rp_params::{CoreParams, ExtendedParams};
use rp_vehicles::FlightMode;
use std::vec::Vec;

pub(super) struct MockGcsHost {
    pub(super) snapshot: RtSnapshot,
    pub(super) control: RtControlInput,
    pub(super) safety: bool,
    pub(super) replies: Vec<Vec<u8>>,
    pub(super) texts: Vec<(u8, &'static str)>,
    pub(super) tones: Vec<TonePattern>,
    pub(super) reboot: Option<u8>,
    pub(super) arm: Option<bool>,
    pub(super) mode: Option<FlightMode>,
    pub(super) home: Option<(i32, i32, f32)>,
    pub(super) guided: Option<[f32; 3]>,
    pub(super) attitude_cmds: u32,
    pub(super) landing: Option<LandingTargetObservation>,
    pub(super) adsb: Option<TrafficTarget>,
    pub(super) mission: GcsMissionState,
    pub(super) syncs: Vec<MissionSyncCmd>,
    pub(super) core: CoreParams,
    pub(super) signer: Option<MavlinkSigner<4>>,
}
impl MockGcsHost {
    pub(super) fn new() -> Self {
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
            attitude_cmds: 0,
            landing: None,
            adsb: None,
            mission: GcsMissionState::new(),
            syncs: Vec::new(),
            core: CoreParams::default(),
            signer: None,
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
    async fn set_core_param(&mut self, name: &str, value: f32) -> Option<(usize, CoreParams)> {
        let idx = self.core.set_ap_by_name(name, value).ok()?;
        Some((idx, self.core))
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
    fn request_guided_attitude(&mut self, _: GuidedAttitudeCommand) {
        self.attitude_cmds += 1;
    }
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
    fn verify_inbound_signature(&mut self, raw: &[u8]) -> VerifyResult {
        let now_10us = self.now_us() / 10;
        match self.signer.as_mut() {
            Some(s) => s.verify_frame(raw, now_10us),
            None => VerifyResult::Disabled,
        }
    }
}
