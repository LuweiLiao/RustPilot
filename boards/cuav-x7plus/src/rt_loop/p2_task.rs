//! P2 500 Hz ESKF / 导航慢环任务（`TIM6_DAC`），兼管 IWDG1 喂狗与电池数据同步。

use core::sync::atomic::Ordering;

use embassy_time::Instant;
use rp_bus::TimestampUs;
use rp_drivers::ms5611::Ms5611Prom;
use rp_params::CoreParams;
use rp_runtime::state::MissionSyncCmd;

use super::control::{modify_control_input, read_control_input, read_ext_mag, read_gnss_fix};
use super::executors::P2_DT_S;
use super::requests::{push_status_event, try_push_blackbox};
use super::shared::*;
use super::snapshot::{merge_runtime_snapshot, publish_snapshot, read_snapshot};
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
    let mut p2_count: u32 = 0;
    let mut win_p2_max_exec_us: u32 = 0;
    #[cfg(not(feature = "renode-sim"))]
    let mut last_iwdg_p1_count = 0u32;

    loop {
        let pkt = ESKF_IMU_SIGNAL.wait().await;
        #[cfg(not(feature = "renode-sim"))]
        if pkt.p1_loop_count != last_iwdg_p1_count {
            rp_hal_stm32::boot::kick_iwdg();
            last_iwdg_p1_count = pkt.p1_loop_count;
        }
        let p2_start_us = Instant::now().as_micros();
        p2_count = p2_count.wrapping_add(1);

        if p2_count == 1 {
            push_status_event(
                6,
                if dtcm.slow.eskf.extended_enabled() {
                    "EKF3 24-state P2 active"
                } else {
                    "EKF3 extension disabled by EK3_ENABLE"
                },
            );
        }

        // 1. Forward P2 commands and execute the shared slow-loop kernel.
        if let Some(p) = P2_PARAM_SIGNAL.try_take() {
            dtcm.slow.apply_params(&p);
            params = p;
        }
        if BARO_ZERO_REQ.swap(false, Ordering::AcqRel) {
            dtcm.slow.zero_baro();
        }
        if let Some(mode) = MODE_CMD_SIGNAL.try_take() {
            dtcm.slow.request_mode_switch(mode);
        }
        if let Some((lat, lon, alt)) = HOME_CMD_SIGNAL.try_take() {
            dtcm.slow.set_home(lat, lon, alt);
        }
        if let Some(target) = GUIDED_TARGET_SIGNAL.try_take() {
            dtcm.slow.set_guided_target_ned(target);
        }
        if let Some(command) = GUIDED_ATTITUDE_SIGNAL.try_take() {
            dtcm.slow.set_guided_attitude(command);
        }
        while let Ok(cmd) = MISSION_CMD_CH.try_receive() {
            match cmd {
                MissionSyncCmd::Clear => dtcm.slow.clear_mission(),
                MissionSyncCmd::SetItem(item) => dtcm.slow.set_mission_item(item),
            }
        }
        while let Some((sector, distance)) = OBSTACLE_SECTOR_SIGNAL.try_take() {
            dtcm.slow.update_obstacle_sector(sector, distance);
        }
        if let Some(observation) = LANDING_TARGET_SIGNAL.try_take() {
            dtcm.slow.update_landing_target(observation);
        }
        if let Some(target) = ADSB_SIGNAL.try_take() {
            dtcm.slow.update_adsb_target(target);
        }

        let pwr = rp_hal_stm32::power_adc::read_power_readings();
        let now_us = Instant::now().as_micros();
        let mut ctrl = read_control_input();
        if params.batt_monitor != 0 && pwr.timestamp_us != 0 {
            ctrl.battery = pwr.to_battery_status(params.batt_low_volt, params.batt_low_volt + 3.6);
        }
        let can_ts = periph::DRONECAN_BATTERY_TIMESTAMP_US.load(Ordering::Acquire);
        let can_mv = periph::DRONECAN_BATTERY_VOLTAGE_MV.load(Ordering::Acquire);
        if !pwr.batt_healthy
            && can_ts != 0
            && can_mv >= 3000
            && (now_us as u32).wrapping_sub(can_ts) < 2_000_000
        {
            ctrl.battery.voltage_v = can_mv as f32 * 0.001;
            ctrl.battery.current_a =
                periph::DRONECAN_BATTERY_CURRENT_MA.load(Ordering::Acquire) as f32 * 0.001;
            ctrl.battery.healthy = true;
            ctrl.battery.timestamp = TimestampUs(now_us);
        }
        modify_control_input(|ci| ci.battery = ctrl.battery);
        let slow_input = rp_runtime::flight_kernel::SlowLoopInput {
            timestamp_us: pkt.timestamp_us,
            pkt,
            baro_prom,
            baro_ok,
            ext_mag: read_ext_mag(),
            gnss: read_gnss_fix(),
            ctrl,
            power: to_runtime_power(pwr),
            p2_exec_us: win_p2_max_exec_us,
            gcs_lost: false,
            crash_detected: false,
            position_healthy: read_snapshot().imu_healthy,
            baro2_pressure_pa: None,
            baro2_temp_c: 25.0,
        };
        let out = dtcm.slow.step(&slow_input);
        ESKF_TO_P1.lock(|c| c.set(out.anchor));
        publish_snapshot(merge_runtime_snapshot(out.snapshot));
        for ev in out.status_events.into_iter().flatten() {
            push_status_event(ev.0, ev.1);
        }
        if let Some(bb) = out.blackbox_sample {
            let _ = try_push_blackbox(bb);
        }
        if let Some((mag, ts)) = out.raw_mag_for_cal {
            RAW_MAG_CAL_SAMPLE.lock(|c| c.set((mag, ts)));
        }
        if out.auto_disarm_requested {
            modify_control_input(|ci| ci.arm_request = false);
        }
        let exec_us = Instant::now().as_micros().saturating_sub(p2_start_us) as u32;
        win_p2_max_exec_us = win_p2_max_exec_us.max(exec_us);
    }
}
