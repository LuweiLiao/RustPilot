//! 发给实时环的请求（模式、导航、标定、电机测试、AM32）与实时环发出的事件队列。

use core::sync::atomic::Ordering;

use rp_flight_core::{
    AuthoritySource, LandingTargetObservation, MotorTestController, MotorTestRejectReason,
    MotorTestRequest, TrafficTarget,
};
use rp_runtime::state::{
    Am32DirectionRequest, BlackboxSample, CalCommand, CalEvent, DiagRecord, GuidedAttitudeCommand,
    MissionSyncCmd, MotorTestCmd,
};
use rp_vehicles::FlightMode;

use super::shared::*;
use super::snapshot::read_snapshot;
use crate::safety_buzzer;

/// 按来源提交模式请求；P2 经 `ControlAuthorityArbiter` 仲裁后才切换。
#[inline]
pub fn request_mode_switch_from(source: AuthoritySource, mode: FlightMode) {
    if source == AuthoritySource::PilotRc {
        CMD.pilot_mode.signal(mode);
    } else {
        CMD.mode.signal((source, mode));
    }
}

#[inline]
pub fn request_set_home(lat_e7: i32, lon_e7: i32, alt_m: f32) {
    CMD.home.signal((lat_e7, lon_e7, alt_m));
}

/// Guided 位置目标；P2 以 `source` 身份申请进入 Guided 并装载目标，两步都要过仲裁。
#[inline]
pub fn request_guided_target_ned_from(source: AuthoritySource, target_ned: [f32; 3]) {
    CMD.guided_target.signal((source, target_ned));
}

/// Guided 姿态目标；需要时以 `source` 身份申请 GuidedNoGps，绝不越过飞手或失效保护。
#[inline]
pub fn request_guided_attitude_from(source: AuthoritySource, command: GuidedAttitudeCommand) {
    CMD.guided_attitude.signal((source, command));
}

#[inline]
pub fn request_obstacle_sector(sector: usize, distance_m: f32) {
    CMD.obstacle_sector.signal((sector, distance_m));
}

#[inline]
pub fn request_landing_target(observation: LandingTargetObservation) {
    CMD.landing_target.signal(observation);
}

#[inline]
pub fn request_adsb_target(target: TrafficTarget) {
    CMD.adsb.signal(target);
}

#[inline]
pub fn push_status_event(severity: u8, text: &'static str) {
    let _ = QUEUES.status_events.try_send((severity, text));
}

#[inline]
pub fn try_recv_status_event() -> Option<(u8, &'static str)> {
    QUEUES.status_events.try_receive().ok()
}

#[inline]
pub fn request_calibration(cmd: CalCommand) {
    if matches!(cmd, CalCommand::BaroZero) {
        CMD.baro_zero.store(true, Ordering::Release);
        let _ = QUEUES
            .cal_events
            .try_send(CalEvent::StatusMsg("Baro ground zeroed"));
    } else {
        CMD.calibration.signal(cmd);
    }
}

pub async fn recv_cal_event() -> CalEvent {
    QUEUES.cal_events.receive().await
}

/// 先用一次性控制器校验解锁/安全开关/参数范围，通过后才交给 P1 执行。
pub fn validate_and_start_motor_test(req: MotorTestRequest) -> Result<(), MotorTestRejectReason> {
    let snap = read_snapshot();
    let safety = safety_buzzer::is_safety_engaged();
    let mut probe = MotorTestController::new();
    probe.start(req, snap.armed, safety, snap.timestamp_us)?;
    CMD.motor_test.signal(MotorTestCmd::Start(req));
    Ok(())
}

#[allow(dead_code)]
pub fn stop_motor_test() {
    CMD.motor_test.signal(MotorTestCmd::Stop);
}

pub fn request_am32_direction(motor_mask: u8, reversed: bool) -> bool {
    let mask = motor_mask & 0x0F;
    if mask == 0 {
        return false;
    }
    CMD.am32_direction.signal(Am32DirectionRequest {
        motor_mask: mask,
        reversed,
    });
    true
}

#[cfg(not(feature = "renode-sim"))]
#[inline]
pub fn set_esc_passthrough_request(active: bool) {
    CMD.passthrough_req.store(active, Ordering::Release);
    if !active {
        CMD.passthrough_ack.store(false, Ordering::Release);
    }
}

#[inline]
pub fn is_esc_passthrough_active() -> bool {
    CMD.passthrough_ack.load(Ordering::Acquire)
}

#[inline]
pub fn push_mission_sync(cmd: MissionSyncCmd) {
    let _ = QUEUES.mission.try_send(cmd);
}

#[inline]
pub fn set_usb_connected_hint(connected: bool) {
    QUEUES.usb_connected.store(connected, Ordering::Relaxed);
}

/// 队列满时丢弃并计数，绝不阻塞 P2。
#[inline]
pub fn try_push_diag(rec: DiagRecord) -> bool {
    if QUEUES.diag.try_send(rec).is_ok() {
        true
    } else {
        QUEUES.diag_dropped.fetch_add(1, Ordering::Relaxed);
        false
    }
}

#[inline]
pub fn try_push_blackbox(sample: BlackboxSample) -> bool {
    QUEUES.blackbox.try_send(sample).is_ok()
}

pub async fn recv_blackbox() -> BlackboxSample {
    QUEUES.blackbox.receive().await
}
