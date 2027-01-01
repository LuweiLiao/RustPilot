//! P2 500 Hz ESKF / 导航慢环任务（`TIM6_DAC`），兼管 IWDG1 喂狗与电池数据同步。

use core::sync::atomic::Ordering;

use embassy_time::Instant;
use rp_bus::TimestampUs;
use rp_drivers::ms5611::Ms5611Prom;
use rp_flight_core::{AuthoritySource, DenyReason};
use rp_params::CoreParams;
use rp_runtime::flight_kernel::{ModeRequestError, OffboardTarget, SlowLoopKernel};
use rp_runtime::state::{
    battery_voltage_range, mode_change_banner, DiagRecord, GnssSnapshot, MissionSyncCmd,
};
use rp_vehicles::{FlightMode, VehicleClass};

use super::control::{modify_control_input, read_control_input, read_ext_mag, read_gnss_fix};
use super::executors::{P2_DT_S, P2_FREQ_HZ};
use super::requests::{push_status_event, try_push_blackbox, try_push_diag};
use super::shared::*;
use super::snapshot::{apply_x7_wire_values, publish_snapshot};
use crate::periph;

#[embassy_executor::task]
pub async fn p2_eskf_fusion_task(
    baro_prom: Ms5611Prom,
    baro_ok: bool,
    _rm3100_spi1_ok: bool,
    initial_params: CoreParams,
) -> ! {
    let mut params = initial_params;
    let dtcm = init_p2_dtcm(P2DtcmState {
        slow: rp_runtime::flight_kernel::SlowLoopKernel::new(&params, P2_DT_S),
    });
    // `SlowLoopKernel::new` 固定按四旋翼和默认导航参数构造，这里套用 FRAM 里的参数。
    dtcm.slow.vehicle_class = VehicleClass::from_frame_class(params.frame_class);
    dtcm.slow.mode_mgr.apply_params(&params);
    dtcm.slow.failsafe.apply_params(&params);
    dtcm.slow.eskf.set_extended_enabled(params.ek3_enable);
    let mut p2_count: u32 = 0;
    let mut win_p2_max_exec_us: u32 = 0;
    #[cfg(not(feature = "renode-sim"))]
    let mut last_iwdg_p1_count = 0u32;

    loop {
        let pkt = LINK.imu_to_p2.wait().await;
        #[cfg(not(feature = "renode-sim"))]
        if pkt.p1_loop_count != last_iwdg_p1_count {
            rp_hal_stm32::boot::kick_iwdg();
            last_iwdg_p1_count = pkt.p1_loop_count;
        }
        let p2_start_us = Instant::now().as_micros();
        p2_count = p2_count.wrapping_add(1);

        // 1. Forward P2 commands and execute the shared slow-loop kernel.
        if let Some((p, gens)) = CMD.p2_params.try_take() {
            dtcm.slow.apply_params_with_generations(&p, &gens);
            params = p;
        }
        if CMD.baro_zero.swap(false, Ordering::AcqRel) {
            dtcm.slow.zero_baro();
        }
        // 所有模式与 Guided 目标都经 `ControlAuthorityArbiter`：飞手开关先于地面站 / 机载计算机 / 脚本。
        let now_req_us = Instant::now().as_micros();
        if let Some(mode) = CMD.pilot_mode.try_take() {
            switch_mode(&mut dtcm.slow, AuthoritySource::PilotRc, mode, now_req_us);
        }
        if let Some((source, mode)) = CMD.mode.try_take() {
            switch_mode(&mut dtcm.slow, source, mode, now_req_us);
        }
        if let Some((lat, lon, alt)) = CMD.home.try_take() {
            dtcm.slow.set_home(lat, lon, alt);
            push_status_event(6, "EKF3 IMU0 origin set");
        }
        if let Some((source, target)) = CMD.guided_target.try_take() {
            let t = OffboardTarget::PositionNed(target);
            guided_request(&mut dtcm.slow, source, t, now_req_us);
        }
        if let Some((source, command)) = CMD.guided_attitude.try_take() {
            let t = OffboardTarget::Attitude(command);
            guided_request(&mut dtcm.slow, source, t, now_req_us);
        }
        while let Ok(cmd) = QUEUES.mission.try_receive() {
            match cmd {
                MissionSyncCmd::Clear => dtcm.slow.clear_mission(),
                MissionSyncCmd::SetItem(item) => dtcm.slow.set_mission_item(item),
            }
        }
        while let Some((sector, distance)) = CMD.obstacle_sector.try_take() {
            dtcm.slow.update_obstacle_sector(sector, distance);
        }
        if let Some(observation) = CMD.landing_target.try_take() {
            dtcm.slow.update_landing_target(observation);
        }
        if let Some(target) = CMD.adsb.try_take() {
            dtcm.slow.update_adsb_target(target);
        }

        let pwr = rp_hal_stm32::power_adc::read_power_readings();
        let now_us = Instant::now().as_micros();
        let mut ctrl = read_control_input();
        if params.batt_monitor != 0 && pwr.timestamp_us != 0 {
            // 0 % 对应 BATT_CRT_VOLT：旧的“BATT_LOW_VOLT = 0 %”在 21.6 V 直接触发 BatteryCritical 降落。
            let (empty, full) = battery_voltage_range(params.batt_low_volt, params.batt_crt_volt);
            ctrl.battery = pwr.to_battery_status(empty, full);
        }
        let can_ts = periph::CAN_BATTERY.timestamp_us.load(Ordering::Acquire);
        let can_mv = periph::CAN_BATTERY.voltage_mv.load(Ordering::Acquire);
        if !pwr.batt_healthy
            && can_ts != 0
            && can_mv >= 3000
            && (now_us as u32).wrapping_sub(can_ts) < 2_000_000
        {
            ctrl.battery.voltage_v = can_mv as f32 * 0.001;
            ctrl.battery.current_a =
                periph::CAN_BATTERY.current_ma.load(Ordering::Acquire) as f32 * 0.001;
            ctrl.battery.healthy = true;
            ctrl.battery.timestamp = TimestampUs(now_us);
        }
        modify_control_input(|ci| ci.battery = ctrl.battery);
        let gnss = read_gnss_fix();
        let slow_input = rp_runtime::flight_kernel::SlowLoopInput {
            timestamp_us: pkt.timestamp_us,
            pkt,
            baro_prom,
            baro_ok,
            ext_mag: read_ext_mag(),
            gnss,
            ctrl,
            power: to_runtime_power(pwr),
            p2_exec_us: win_p2_max_exec_us,
            gcs_lost: false,
            crash_detected: false,
            position_healthy: gnss_position_gate(&gnss, now_us),
            baro2_pressure_pa: None,
            baro2_temp_c: 25.0,
        };
        let out = dtcm.slow.step(&slow_input);
        LINK.eskf_to_p1.lock(|c| c.set(out.anchor));
        let mut snap = out.snapshot;
        apply_x7_wire_values(
            &mut snap,
            slow_input.gnss.fix.pdop,
            dtcm.slow.eskf.baro_initialized(),
        );
        publish_snapshot(snap);
        for ev in out.status_events.into_iter().flatten() {
            push_status_event(ev.0, ev.1);
        }
        if let Some(bb) = out.blackbox_sample {
            let _ = try_push_blackbox(bb);
        }
        if let Some((mag, ts)) = out.raw_mag_for_cal {
            CELLS.raw_mag_cal.lock(|c| c.set((mag, ts)));
        }
        if out.auto_disarm_requested {
            modify_control_input(|ci| ci.arm_request = false);
            push_status_event(6, "Auto-disarm: landed");
        }
        let exec_us = Instant::now().as_micros().saturating_sub(p2_start_us) as u32;
        win_p2_max_exec_us = win_p2_max_exec_us.max(exec_us);

        // 1 Hz 投递诊断记录给 UART7 并复位 P2 统计窗
        if p2_count.is_multiple_of(P2_FREQ_HZ) {
            let rad2deg = 180.0 / core::f32::consts::PI;
            let _ = try_push_diag(DiagRecord {
                uptime_s: p2_count / P2_FREQ_HZ,
                p1_loops: snap.p1_loop_count,
                p2_loops: p2_count,
                roll_deg: snap.roll_rad * rad2deg,
                pitch_deg: snap.pitch_rad * rad2deg,
                yaw_deg: snap.yaw_rad * rad2deg,
                alt_m: snap.alt_m,
                pressure_hpa: snap.pressure_pa * 0.01,
                temp_c: snap.temp_c,
                active_imu: snap.active_imu,
                imu_mask: snap.healthy_mask,
                p1_jit_us: snap.p1_max_jitter_us,
                p1_cpu_us: snap.p1_max_cpu_us,
                p1_wall_us: snap.p1_max_wall_us,
                p2_exec_us: win_p2_max_exec_us,
                armed: snap.armed,
                usb_connected: QUEUES.usb_connected.load(Ordering::Relaxed),
            });
            win_p2_max_exec_us = 0;
        }
    }
}

/// GNSS 最新定位距今超过此值即不再放行位置类模式（10 Hz 接收机漏 10 帧）。
const GNSS_GATE_STALE_US: u64 = 1_000_000;

/// 板级位置门：GNSS 有效 3D 定位、已建立局部 NED 原点（`gps.rs` 连续 5 帧达标后才给）、
/// 且数据新鲜。室内无星时恒为 `false`，EKF 自身的 GNSS 融合状态再与它相与。
fn gnss_position_gate(g: &GnssSnapshot, now_us: u64) -> bool {
    let ts = g.fix.timestamp.as_u64();
    g.fix.valid_fix
        && g.local_ned.is_some()
        && ts != 0
        && now_us.saturating_sub(ts) <= GNSS_GATE_STALE_US
}

/// 按来源切换模式（经控制权仲裁），并播报结果。
fn switch_mode(slow: &mut SlowLoopKernel, source: AuthoritySource, mode: FlightMode, now_us: u64) {
    let prev = slow.mode_mgr.mode();
    match slow.submit_mode_request_from(source, mode, now_us) {
        Ok(()) if slow.mode_mgr.mode() != prev => {
            push_status_event(6, mode_change_banner(slow.mode_mgr.mode()))
        }
        Ok(()) => {}
        Err(e) => push_status_event(4, mode_reject_text(e)),
    }
}

/// Guided 目标连同它隐含的模式切换一起仲裁；被拒时播报原因，不装载目标。
fn guided_request(
    slow: &mut SlowLoopKernel,
    source: AuthoritySource,
    target: OffboardTarget,
    now_us: u64,
) {
    let prev = slow.mode_mgr.mode();
    match slow.request_guided_from(source, target, now_us) {
        Ok(()) if slow.mode_mgr.mode() != prev => {
            push_status_event(6, mode_change_banner(slow.mode_mgr.mode()))
        }
        Ok(()) => {}
        Err(e) => push_status_event(4, mode_reject_text(e)),
    }
}

const fn mode_reject_text(e: ModeRequestError) -> &'static str {
    match e {
        ModeRequestError::PrerequisitesNotMet => "Mode change rejected: sensor not ready",
        ModeRequestError::Denied(r) => match r {
            DenyReason::EmergencyStopActive => "Mode change denied: emergency stop",
            DenyReason::SafetySwitchEngaged => "Mode change denied: safety switch",
            DenyReason::FailsafeActive => "Mode change denied: failsafe active",
            DenyReason::PilotSticksActive => "Mode change denied: pilot sticks",
            DenyReason::PilotModeHeld | DenyReason::ModeHeld => "Mode change denied: mode held",
            DenyReason::PilotLockout => "Mode change denied: pilot override lockout",
            DenyReason::ModeRejectsSetpoints => "Setpoint denied: mode not Guided",
            DenyReason::HigherPriorityLease => "Mode change denied: higher priority lease",
            DenyReason::ManualModeRequiresHuman => "Mode change denied: manual needs pilot",
            DenyReason::NotLeasable | DenyReason::SwitchUnchanged => "Mode change denied",
        },
    }
}
