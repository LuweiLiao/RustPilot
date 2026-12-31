//! 发给实时环的请求（模式、导航、标定、电机测试、AM32）与实时环发出的事件队列。

use core::sync::atomic::Ordering;

use rp_flight_core::{
    LandingTargetObservation, MotorTestController, MotorTestRejectReason, MotorTestRequest,
    TrafficTarget,
};
use rp_runtime::state::{
    Am32DirectionRequest, BlackboxSample, CalCommand, CalEvent, DiagRecord, GuidedAttitudeCommand,
    MissionSyncCmd, MotorTestCmd,
};
use rp_vehicles::FlightMode;

use super::shared::*;
use super::snapshot::read_snapshot;
use crate::safety_buzzer;

#[inline]
pub fn request_mode_switch(mode: FlightMode) {
    MODE_CMD_SIGNAL.signal(mode);
}

#[inline]
pub fn request_set_home(lat_e7: i32, lon_e7: i32, alt_m: f32) {
    HOME_CMD_SIGNAL.signal((lat_e7, lon_e7, alt_m));
}

#[inline]
pub fn request_guided_target_ned(target_ned: [f32; 3]) {
    GUIDED_TARGET_SIGNAL.signal(target_ned);
}

#[inline]
pub fn request_guided_attitude(command: GuidedAttitudeCommand) {
    GUIDED_ATTITUDE_SIGNAL.signal(command);
}

#[inline]
pub fn request_obstacle_sector(sector: usize, distance_m: f32) {
    OBSTACLE_SECTOR_SIGNAL.signal((sector, distance_m));
}

#[inline]
pub fn request_landing_target(observation: LandingTargetObservation) {
    LANDING_TARGET_SIGNAL.signal(observation);
}

#[inline]
pub fn request_adsb_target(target: TrafficTarget) {
    ADSB_SIGNAL.signal(target);
}

#[inline]
pub fn push_status_event(severity: u8, text: &'static str) {
    let _ = STATUS_EVENT_CH.try_send((severity, text));
}

#[inline]
pub fn try_recv_status_event() -> Option<(u8, &'static str)> {
    STATUS_EVENT_CH.try_receive().ok()
}

#[inline]
pub fn request_calibration(cmd: CalCommand) {
    if matches!(cmd, CalCommand::BaroZero) {
        BARO_ZERO_REQ.store(true, Ordering::Release);
        let _ = CAL_EVENT_CH.try_send(CalEvent::StatusMsg("Baro ground zeroed"));
    } else {
        CAL_CMD_SIGNAL.signal(cmd);
    }
}

pub async fn recv_cal_event() -> CalEvent {
    CAL_EVENT_CH.receive().await
}

/// 尚未接线：`X7GcsHost::start_motor_test` 目前直接返回成功，没有调用这里。
#[allow(dead_code)]
pub fn validate_and_start_motor_test(req: MotorTestRequest) -> Result<(), MotorTestRejectReason> {
    let snap = read_snapshot();
    let safety = safety_buzzer::is_safety_engaged();
    let mut probe = MotorTestController::new();
    probe.start(req, snap.armed, safety, snap.timestamp_us)?;
    MOTOR_TEST_SIGNAL.signal(MotorTestCmd::Start(req));
    Ok(())
}

#[allow(dead_code)]
pub fn stop_motor_test() {
    MOTOR_TEST_SIGNAL.signal(MotorTestCmd::Stop);
}

pub fn request_am32_direction(motor_mask: u8, reversed: bool) -> bool {
    let mask = motor_mask & 0x0F;
    if mask == 0 {
        return false;
    }
    AM32_DIRECTION_SIGNAL.signal(Am32DirectionRequest {
        motor_mask: mask,
        reversed,
    });
    true
}

#[cfg(not(feature = "renode-sim"))]
#[inline]
pub fn set_esc_passthrough_request(active: bool) {
    ESC_PASSTHROUGH_REQ.store(active, Ordering::Release);
    if !active {
        ESC_PASSTHROUGH_ACK.store(false, Ordering::Release);
    }
}

#[inline]
pub fn is_esc_passthrough_active() -> bool {
    ESC_PASSTHROUGH_ACK.load(Ordering::Acquire)
}

#[inline]
pub fn push_mission_sync(cmd: MissionSyncCmd) {
    let _ = MISSION_CMD_CH.try_send(cmd);
}

#[inline]
pub fn set_usb_connected_hint(connected: bool) {
    USB_CONNECTED_HINT.store(connected, Ordering::Relaxed);
}

/// 尚未接线：目前没有生产者，`diag_uart_task` 因此一直空等。
#[allow(dead_code)]
#[inline]
pub fn try_push_diag(rec: DiagRecord) -> bool {
    if DIAG_CHANNEL.try_send(rec).is_ok() {
        true
    } else {
        DIAG_DROPPED.fetch_add(1, Ordering::Relaxed);
        false
    }
}

#[inline]
pub fn try_push_blackbox(sample: BlackboxSample) -> bool {
    LOG_CHANNEL.try_send(sample).is_ok()
}

pub async fn recv_blackbox() -> BlackboxSample {
    LOG_CHANNEL.receive().await
}
