//! X7+ 板级 GCS 适配：把 `rp-runtime` 的 MAVLink 路由接到实时环、参数、黑匣子与 ESC。

use core::sync::atomic::Ordering;

use rp_ap_compat::mavlink_ext::MAV_SEVERITY_INFO;
use rp_bus::{RcInput, TimestampUs};
use rp_flight_core::AuthoritySource;
use rp_params::{CoreParams, ExtendedParams, ParamGroupId};

#[cfg(not(feature = "renode-sim"))]
use crate::am32_esc;
use crate::board_state::*;
use crate::{periph, power_adc, rt_loop, safety_buzzer, sdlog};

/// 参数变更的统一收尾：递增 `group` 的代号（`None` = 全部分组）、通知实时环并排队写 FRAM。
fn commit_core_params(params: CoreParams, group: Option<ParamGroupId>) {
    rt_loop::notify_param_update_group(params, group);
    STORAGE.fram_save.signal(params);
}

/// 把 AM32 EEPROM 任务交给 `am32_esc_param_task`；上一个任务未完成或掩码为空时拒绝。
#[cfg(not(feature = "renode-sim"))]
fn queue_am32_job(mask: u8, job: am32_esc::Am32ParamJob) -> bool {
    if ESC4WAY.param_busy.load(Ordering::Acquire) || mask & 0x0F == 0 {
        return false;
    }
    ESC4WAY.param_job.signal(job);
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
        rt_loop::read_snapshot()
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
        rt_loop::p1_cpu_load_permille()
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
        TELEMETRY
            .link(sink)
            .banner_sent
            .swap(true, Ordering::AcqRel)
    }

    fn play_tone(&mut self, tone: rp_runtime::state::TonePattern) {
        safety_buzzer::play_tone(rt_loop::to_hal_tone(tone))
    }

    async fn get_core_params(&mut self) -> CoreParams {
        *PARAMS.core.lock().await
    }

    async fn get_ext_params(&mut self) -> ExtendedParams {
        *PARAMS.ext.lock().await
    }

    async fn set_core_param(&mut self, name: &str, value: f32) -> Option<(usize, CoreParams)> {
        let (idx, params) = {
            let mut p = PARAMS.core.lock().await;
            let idx = p.set_ap_by_name(name, value).ok()?;
            (idx, *p)
        };
        // 查不到分组的参数按全部分组处理，宁可多重建也不能漏掉。
        commit_core_params(params, CoreParams::group_for_name(name));
        Some((idx, params))
    }

    async fn set_ext_param(&mut self, name: &str, value: f32) -> Option<usize> {
        let idx = PARAMS.ext.lock().await.set_ap_by_name(name, value).ok()?;
        // FRAM 任务收到核心参数信号时会一并保存扩展参数。
        STORAGE.fram_save.signal(*PARAMS.core.lock().await);
        Some(idx)
    }

    async fn reset_params_to_defaults(&mut self) {
        let params = {
            let mut p = PARAMS.core.lock().await;
            p.reset_preserving_hw_ids();
            *p
        };
        commit_core_params(params, None);
    }

    async fn save_params_to_nv(&mut self) {
        STORAGE.fram_save.signal(*PARAMS.core.lock().await)
    }

    fn schedule_param_dump(&mut self, sink: MavLinkSink) {
        TELEMETRY
            .link(sink)
            .param_dump
            .store(true, Ordering::Relaxed)
    }

    fn schedule_param_echo(&mut self, sink: MavLinkSink, idx: usize) {
        TELEMETRY
            .link(sink)
            .param_idx
            .store(idx as u16, Ordering::Relaxed)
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
        rt_loop::request_mode_switch_from(AuthoritySource::GcsCommand, mode)
    }

    async fn log_mode_change(&mut self, custom_mode: u8, reason: u8) {
        let now_us = self.now_us();
        BLACKBOX.lock().await.log_mode(now_us, custom_mode, reason);
    }

    fn request_set_home(&mut self, lat_e7: i32, lon_e7: i32, alt_m: f32) {
        rt_loop::request_set_home(lat_e7, lon_e7, alt_m)
    }

    /// 地面站给位置目标即表示进入 Guided（起飞与两种 `SET_POSITION_TARGET_*` 都走这里）。
    /// P2 以 `GcsCommand` 身份仲裁：飞手摇杆、失效保护、安全开关或急停在场时一律拒绝。
    fn request_guided_target_ned(&mut self, target_ned: [f32; 3]) {
        rt_loop::request_guided_target_ned_from(AuthoritySource::GcsCommand, target_ned);
    }

    /// `SET_ATTITUDE_TARGET` 来自机载计算机：以 `CompanionOffboard`（500 ms 租约）身份仲裁，
    /// 只能在飞手 / 地面站已选定的 Guided 类模式里接管，不能把手动模式改成 GuidedNoGps。
    fn request_guided_attitude(&mut self, cmd: rp_runtime::state::GuidedAttitudeCommand) {
        rt_loop::request_guided_attitude_from(AuthoritySource::CompanionOffboard, cmd)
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
        CAL.pending_accel_face.swap(0, Ordering::Relaxed)
    }

    fn request_mag_cal_start(&mut self, autosave: bool) {
        CAL.mag_cmd.signal(MagCalCmd::Start { autosave })
    }

    fn request_mag_cal_accept(&mut self) {
        CAL.mag_cmd.signal(MagCalCmd::Accept)
    }

    fn request_mag_cal_cancel(&mut self) {
        CAL.mag_cmd.signal(MagCalCmd::Cancel)
    }

    fn request_reboot(&mut self, mode: u8) {
        STATUS.reboot_mode.store(mode, Ordering::Relaxed)
    }

    fn trigger_camera(&mut self) {
        STATUS.camera_trigger_seq.fetch_add(1, Ordering::Relaxed);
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
        STORAGE.log_dl_job.lock(|c| c.set(job))
    }

    fn stop_log_download_job(&mut self) {
        STORAGE.log_dl_job.lock(|c| {
            let mut job = c.get();
            job.active = false;
            c.set(job);
        })
    }

    async fn erase_logs(&mut self) {
        let params = *PARAMS.core.lock().await;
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

    /// 签名未配置时返回 `Disabled`；配置后按滚动签名时钟验签（GCS 时间戳以 2015 纪元计，
    /// 板上时钟从开机计，不能做对称比较）。
    fn verify_inbound_signature(
        &mut self,
        raw_frame: &[u8],
    ) -> rp_ap_compat::mavlink_signing::VerifyResult {
        let local_10us = self.now_us() / 10;
        SIGNING.lock(|g| {
            g.borrow_mut()
                .signer
                .verify_frame_rolling(raw_frame, local_10us)
        })
    }
}
