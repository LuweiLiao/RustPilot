//! X7+ 板级 GCS 适配：把 `rp-runtime` 的 MAVLink 路由接到实时环、参数、黑匣子与 ESC。

use core::sync::atomic::Ordering;

use rp_ap_compat::mavlink_ext::MAV_SEVERITY_INFO;
use rp_bus::{RcInput, TimestampUs};
use rp_params::{CoreParams, ExtendedParams};

#[cfg(not(feature = "renode-sim"))]
use crate::am32_esc;
use crate::board_state::*;
use crate::{periph, power_adc, rt_loop, safety_buzzer, sdlog};

/// 参数变更的统一收尾：通知实时环并排队写 FRAM。
fn commit_core_params(params: CoreParams) {
    rt_loop::notify_param_update(params);
    FRAM_SAVE_SIGNAL.signal(params);
}

/// 把 AM32 EEPROM 任务交给 `am32_esc_param_task`；上一个任务未完成或掩码为空时拒绝。
#[cfg(not(feature = "renode-sim"))]
fn queue_am32_job(mask: u8, job: am32_esc::Am32ParamJob) -> bool {
    if AM32_PARAM_BUSY.load(Ordering::Acquire) || mask & 0x0F == 0 {
        return false;
    }
    AM32_PARAM_SIGNAL.signal(job);
    true
}

#[derive(Copy, Clone, Default)]
pub(crate) struct X7GcsHost;

impl rp_runtime::gcs::GcsHost for X7GcsHost {
    fn now_us(&self) -> u64 {
        embassy_time::Instant::now().as_micros()
    }

    fn sys_id(&self) -> u8 {
        active_sys_id()
    }

    fn uid_u64(&self) -> u64 {
        rp_hal_stm32::boot::stm32_uid_u64()
    }

    fn board_info(&self) -> rp_ap_compat::telemetry::TelemetryBoardInfo {
        build_telemetry_board_info()
    }

    fn read_snapshot(&self) -> rp_runtime::state::RtSnapshot {
        let battery = rt_loop::read_control_input().battery;
        rt_loop::read_snapshot().runtime_view(&self.read_power(), battery.remaining_pct)
    }

    fn read_control_input(&self) -> rp_runtime::state::RtControlInput {
        rt_loop::read_control_input()
    }

    fn read_power(&self) -> rp_runtime::state::PowerReadings {
        rt_loop::to_runtime_power(rp_hal_stm32::power_adc::read_power_readings())
    }

    fn read_current_params(&self) -> CoreParams {
        rt_loop::read_current_params()
    }

    fn is_safety_engaged(&self) -> bool {
        safety_buzzer::is_safety_engaged()
    }

    fn usb_connected(&self) -> bool {
        true
    }

    fn rc_rssi(&self) -> u8 {
        rt_loop::read_snapshot().rc_rssi
    }

    fn cpu_load_permille(&self) -> u16 {
        120
    }

    fn free_mem_bytes(&self) -> u32 {
        380_000
    }

    fn send_reply(&mut self, sink: MavLinkSink, frame: &[u8]) {
        push_reply_slice(sink, frame)
    }

    fn broadcast_statustext(&mut self, severity: u8, text: &str) {
        push_statustext(severity, text)
    }

    fn mark_banner_sent(&mut self, sink: MavLinkSink) -> bool {
        match sink {
            MavLinkSink::Usb => USB_BANNER_SENT.swap(true, Ordering::AcqRel),
            MavLinkSink::Telem1 => TELEM1_BANNER_SENT.swap(true, Ordering::AcqRel),
        }
    }

    fn play_tone(&mut self, tone: rp_runtime::state::TonePattern) {
        safety_buzzer::play_tone(rt_loop::to_hal_tone(tone))
    }

    async fn get_core_params(&mut self) -> CoreParams {
        *SHARED_PARAMS.lock().await
    }

    async fn get_ext_params(&mut self) -> ExtendedParams {
        *SHARED_EXT_PARAMS.lock().await
    }

    async fn set_core_param(&mut self, name: &str, value: f32) -> Option<(usize, CoreParams)> {
        let (idx, params) = {
            let mut p = SHARED_PARAMS.lock().await;
            let idx = p.set_ap_by_name(name, value).ok()?;
            (idx, *p)
        };
        commit_core_params(params);
        Some((idx, params))
    }

    async fn set_ext_param(&mut self, name: &str, value: f32) -> Option<usize> {
        let idx = SHARED_EXT_PARAMS
            .lock()
            .await
            .set_ap_by_name(name, value)
            .ok()?;
        // FRAM 任务收到核心参数信号时会一并保存扩展参数。
        FRAM_SAVE_SIGNAL.signal(*SHARED_PARAMS.lock().await);
        Some(idx)
    }

    async fn reset_params_to_defaults(&mut self) {
        let params = {
            let mut p = SHARED_PARAMS.lock().await;
            p.reset_preserving_hw_ids();
            *p
        };
        commit_core_params(params);
    }

    async fn save_params_to_nv(&mut self) {
        FRAM_SAVE_SIGNAL.signal(*SHARED_PARAMS.lock().await)
    }

    fn schedule_param_dump(&mut self, sink: MavLinkSink) {
        match sink {
            MavLinkSink::Usb => PENDING_PARAM_DUMP.store(true, Ordering::Relaxed),
            MavLinkSink::Telem1 => TELEM1_PARAM_DUMP.store(true, Ordering::Relaxed),
        }
    }

    fn schedule_param_echo(&mut self, sink: MavLinkSink, idx: usize) {
        match sink {
            MavLinkSink::Usb => PENDING_PARAM_IDX.store(idx as u16, Ordering::Relaxed),
            MavLinkSink::Telem1 => TELEM1_PARAM_IDX.store(idx as u16, Ordering::Relaxed),
        }
    }

    /// 实时环通知与落盘已在 `set_core_param` 完成，这里只同步板级外设。
    fn on_core_param_updated(&mut self, name: &str, p: &CoreParams) {
        power_adc::set_power_calibration(p.batt_volt_mult, p.batt_amp_pervlt, p.batt_amp_offset);
        safety_buzzer::set_buzzer_types(p.ntf_buzz_types);
        if name == "BRD_SAFETY_DEFLT" {
            safety_buzzer::set_safety_engaged(p.brd_safety_deflt);
        }
    }

    fn apply_rc_override(&mut self, chan_raw: [u16; 18]) {
        let params = rt_loop::read_current_params();
        let timestamp = TimestampUs(self.now_us());
        rt_loop::modify_control_input(|ci| {
            for (slot, &v) in ci.rc_channels_us.iter_mut().zip(&chan_raw[..8]) {
                if (800..=2200).contains(&v) {
                    *slot = v;
                }
            }
            let rc = rp_runtime::rc::apply_rc_calibration(&ci.rc_channels_us, ci.rc, &params);
            ci.rc = RcInput {
                timestamp,
                failsafe: false,
                link_quality: 100,
                ..rc
            };
        });
        periph::mark_rc_valid_now();
    }

    fn set_arm_request(&mut self, arm: bool) {
        rt_loop::set_arm_request(arm)
    }

    fn request_mode_switch(&mut self, mode: rp_vehicles::FlightMode) {
        rt_loop::request_mode_switch(mode)
    }

    async fn log_mode_change(&mut self, custom_mode: u8, reason: u8) {
        let now_us = self.now_us();
        BLACKBOX.lock().await.log_mode(now_us, custom_mode, reason);
    }

    fn request_set_home(&mut self, lat_e7: i32, lon_e7: i32, alt_m: f32) {
        rt_loop::request_set_home(lat_e7, lon_e7, alt_m)
    }

    /// 地面站给位置目标即表示进入 Guided（起飞与两种 `SET_POSITION_TARGET_*` 都走这里）。
    fn request_guided_target_ned(&mut self, target_ned: [f32; 3]) {
        rt_loop::request_guided_target_ned(target_ned);
        rt_loop::request_mode_switch(rp_vehicles::FlightMode::Guided);
    }

    fn request_guided_attitude(&mut self, cmd: rp_runtime::state::GuidedAttitudeCommand) {
        rt_loop::request_guided_attitude(cmd)
    }

    fn request_obstacle_sector(&mut self, sector: usize, distance_m: f32) {
        rt_loop::request_obstacle_sector(sector, distance_m)
    }

    fn request_landing_target(&mut self, obs: rp_flight_core::LandingTargetObservation) {
        rt_loop::request_landing_target(obs)
    }

    fn request_adsb_target(&mut self, target: rp_flight_core::TrafficTarget) {
        rt_loop::request_adsb_target(target)
    }

    fn set_aux_servo_override(&mut self, ch_1based: u8, pwm_us: u16) -> bool {
        rt_loop::set_aux_servo_override(ch_1based, pwm_us)
    }

    fn start_motor_test(
        &mut self,
        req: rp_flight_core::MotorTestRequest,
    ) -> Result<(), rp_flight_core::MotorTestRejectReason> {
        let result = rt_loop::validate_and_start_motor_test(req);
        if result.is_err() {
            safety_buzzer::play_tone(safety_buzzer::TonePattern::CalFail);
        }
        result
    }

    fn request_calibration(&mut self, cmd: rp_runtime::state::CalCommand) {
        rt_loop::request_calibration(cmd)
    }

    fn take_pending_accel_face(&mut self) -> u8 {
        PENDING_ACCEL_FACE.swap(0, Ordering::Relaxed)
    }

    fn request_mag_cal_start(&mut self, autosave: bool) {
        MAG_CAL_CMD_SIGNAL.signal(MagCalCmd::Start { autosave })
    }

    fn request_mag_cal_accept(&mut self) {
        MAG_CAL_CMD_SIGNAL.signal(MagCalCmd::Accept)
    }

    fn request_mag_cal_cancel(&mut self) {
        MAG_CAL_CMD_SIGNAL.signal(MagCalCmd::Cancel)
    }

    fn request_reboot(&mut self, mode: u8) {
        PENDING_REBOOT_MODE.store(mode, Ordering::Relaxed)
    }

    fn trigger_camera(&mut self) {
        CAMERA_TRIGGER_SEQ.fetch_add(1, Ordering::Relaxed);
    }

    fn request_am32_direction(&mut self, mask: u8, reversed: bool) -> bool {
        rt_loop::request_am32_direction(mask, reversed)
    }

    fn request_am32_read_params(&mut self, mask: u8) -> bool {
        #[cfg(not(feature = "renode-sim"))]
        {
            queue_am32_job(mask, am32_esc::Am32ParamJob::Read { motor_mask: mask })
        }
        #[cfg(feature = "renode-sim")]
        {
            let _ = mask;
            false
        }
    }

    fn request_am32_write_param(&mut self, mask: u8, offset: u8, value: Option<u8>) -> bool {
        #[cfg(not(feature = "renode-sim"))]
        {
            let job = am32_esc::Am32ParamJob::Write {
                motor_mask: mask,
                offset,
                value,
            };
            queue_am32_job(mask, job)
        }
        #[cfg(feature = "renode-sim")]
        {
            let _ = (mask, offset, value);
            false
        }
    }

    async fn with_mission_state<R>(
        &mut self,
        f: impl FnOnce(&mut rp_runtime::state::GcsMissionState) -> R,
    ) -> R {
        let mut guard = GCS_MISSION.lock().await;
        f(guard.get_or_insert_with(rp_runtime::state::GcsMissionState::new))
    }

    fn push_mission_sync(&mut self, cmd: rp_runtime::state::MissionSyncCmd) {
        rt_loop::push_mission_sync(cmd)
    }

    async fn blackbox_ram_used_bytes(&mut self) -> u32 {
        BLACKBOX.lock().await.ram_used_bytes() as u32
    }

    fn current_log_id(&self) -> u16 {
        sdlog::SD_LOG_FILE_NUM.load(Ordering::Relaxed).max(1) as u16
    }

    fn set_log_download_job(&mut self, job: rp_runtime::state::LogDownloadJob) {
        LOG_DL_JOB.lock(|c| c.set(job))
    }

    fn stop_log_download_job(&mut self) {
        LOG_DL_JOB.lock(|c| {
            let mut job = c.get();
            job.active = false;
            c.set(job);
        })
    }

    async fn erase_logs(&mut self) {
        let params = *SHARED_PARAMS.lock().await;
        BLACKBOX
            .lock()
            .await
            .write_boot_header(&params, "RustPilot X7+ v0.8 Log Reset");
        push_statustext(MAV_SEVERITY_INFO, "Logs erased");
    }

    async fn handle_mavftp(
        &mut self,
        reply_seq: u8,
        raw_frame: &[u8],
        out_buf: &mut [u8; 280],
    ) -> (Option<usize>, Option<u32>) {
        let mut bb = BLACKBOX.lock().await;
        let prev_rev = bb.script_revision();
        let mut ftp = MAVFTP.lock().await;
        let n = ftp.handle_mavlink_frame_mut(&mut *bb, 1, 1, reply_seq, raw_frame, out_buf);
        let cur_rev = bb.script_revision();
        (n, (cur_rev != prev_rev).then_some(cur_rev))
    }

    fn notify_wasm_hot_reload(&mut self, rev: u32) {
        periph::notify_wasm_hot_reload(rev)
    }
}
