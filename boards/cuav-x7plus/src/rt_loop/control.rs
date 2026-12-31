//! 控制输入、参数缓存与传感器旁路数据的读写接口。

use rp_bus::RcInput;
use rp_params::CoreParams;
use rp_protocols::ubx::GnssFix;
use rp_runtime::state::{ExtMagSample, GnssSnapshot, RtControlInput};

use super::shared::{
    AUX_SERVO_OVERRIDE, EXT_MAG_STATE, GNSS_STATE, P1_PARAM_SIGNAL, P2_PARAM_SIGNAL,
    RAW_MAG_CAL_SAMPLE, RT_CTRL_IN, RT_PARAMS_CACHE,
};
use super::snapshot::read_snapshot;
use crate::safety_buzzer;

/// 供 Mission Planner `MAV_CMD_DO_SET_SERVO (183)` 测试辅助舵机通道 5..=8（仅未解锁且安全开关关闭时生效，绝不触碰主电机 1..=4）
pub fn set_aux_servo_override(ch_1based: u8, pwm_us: u16) -> bool {
    if !(5..=8).contains(&ch_1based) || !(800..=2200).contains(&pwm_us) {
        return false;
    }
    let snap = read_snapshot();
    if snap.armed || safety_buzzer::is_safety_engaged() {
        return false;
    }
    AUX_SERVO_OVERRIDE.lock(|c| {
        let mut cur = c.get();
        cur[(ch_1based - 5) as usize] = pwm_us;
        c.set(cur);
    });
    true
}

#[allow(dead_code)]
#[inline]
pub fn publish_control_input(input: RtControlInput) {
    RT_CTRL_IN.lock(|c| c.set(input));
}

#[inline]
pub fn read_control_input() -> RtControlInput {
    RT_CTRL_IN.lock(|c| c.get())
}

/// Thread Mode and the P1 executor share control requests through one atomic
/// critical section so a stale whole-struct write cannot restore a cleared arm
/// request.
#[inline]
pub fn modify_control_input<F: FnOnce(&mut RtControlInput)>(f: F) {
    RT_CTRL_IN.lock(|c| {
        let mut input = c.get();
        f(&mut input);
        c.set(input);
    });
}

#[inline]
pub fn set_emergency_stop(active: bool) {
    modify_control_input(|input| input.emergency_stop = active);
}

#[inline]
pub fn publish_rc_input(rc: RcInput, ch_us: [u16; 16]) {
    RT_CTRL_IN.lock(|c| {
        let mut cur = c.get();
        cur.rc = rc;
        cur.rc_channels_us = ch_us;
        c.set(cur);
    });
}

#[inline]
pub fn set_arm_request(arm: bool) {
    RT_CTRL_IN.lock(|c| {
        let mut cur = c.get();
        cur.arm_request = arm;
        c.set(cur);
    });
}

#[inline]
pub fn mark_rc_failsafe() {
    RT_CTRL_IN.lock(|c| {
        let mut cur = c.get();
        cur.rc.failsafe = true;
        cur.rc.link_quality = 0;
        c.set(cur);
    });
}

#[inline]
pub fn publish_ext_mag(mag_ut: [f32; 3], mag_mgauss: [i16; 3], timestamp_us: u64) {
    EXT_MAG_STATE.lock(|c| {
        c.set(ExtMagSample {
            mag_ut,
            mag_mgauss,
            timestamp_us,
        })
    });
}

#[inline]
pub fn read_ext_mag() -> ExtMagSample {
    EXT_MAG_STATE.lock(|c| c.get())
}

#[inline]
pub fn read_raw_mag_for_cal() -> ([f32; 3], u64) {
    RAW_MAG_CAL_SAMPLE.lock(|c| c.get())
}

#[inline]
pub fn publish_gnss_fix(fix: GnssFix, local_ned: Option<[f32; 3]>) {
    GNSS_STATE.lock(|c| c.set(GnssSnapshot { fix, local_ned }));
}

#[inline]
pub fn read_gnss_fix() -> GnssSnapshot {
    GNSS_STATE.lock(|c| c.get())
}

#[inline]
pub fn notify_param_update(params: CoreParams) {
    RT_PARAMS_CACHE.lock(|c| c.set(params));
    P1_PARAM_SIGNAL.signal(params);
    P2_PARAM_SIGNAL.signal(params);
}

#[inline]
pub fn read_current_params() -> CoreParams {
    RT_PARAMS_CACHE.lock(|c| c.get())
}
