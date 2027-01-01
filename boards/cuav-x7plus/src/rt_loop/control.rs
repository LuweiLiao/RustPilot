//! 控制输入、参数缓存与传感器旁路数据的读写接口。

use rp_bus::RcInput;
use rp_params::{CoreParams, ParamGroupId};
use rp_protocols::ubx::GnssFix;
use rp_runtime::state::{ExtMagSample, GnssSnapshot, RtControlInput};

use super::executors::P1_PERIOD_US;
use super::shared::{CELLS, CMD, LINK};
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
    CELLS.aux_servo.lock(|c| {
        let mut cur = c.get();
        cur[(ch_1based - 5) as usize] = pwm_us;
        c.set(cur);
    });
    true
}

#[allow(dead_code)]
#[inline]
pub fn publish_control_input(input: RtControlInput) {
    CELLS.ctrl_in.lock(|c| c.set(input));
}

#[inline]
pub fn read_control_input() -> RtControlInput {
    CELLS.ctrl_in.lock(|c| c.get())
}

/// Thread Mode and the P1 executor share control requests through one atomic
/// critical section so a stale whole-struct write cannot restore a cleared arm
/// request.
#[inline]
pub fn modify_control_input<F: FnOnce(&mut RtControlInput)>(f: F) {
    CELLS.ctrl_in.lock(|c| {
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
    CELLS.ctrl_in.lock(|c| {
        let mut cur = c.get();
        cur.rc = rc;
        cur.rc_channels_us = ch_us;
        c.set(cur);
    });
}

#[inline]
pub fn set_arm_request(arm: bool) {
    CELLS.ctrl_in.lock(|c| {
        let mut cur = c.get();
        cur.arm_request = arm;
        c.set(cur);
    });
}

#[inline]
pub fn mark_rc_failsafe() {
    CELLS.ctrl_in.lock(|c| {
        let mut cur = c.get();
        cur.rc.failsafe = true;
        cur.rc.link_quality = 0;
        c.set(cur);
    });
}

/// EKF 是否已用磁罗盘完成初始化（取自 P2 下发给 P1 的锚点）。
#[inline]
pub fn ekf_mag_aligned() -> bool {
    LINK.eskf_to_p1.lock(|c| c.get()).mag_ok
}

#[inline]
pub fn publish_ext_mag(mag_ut: [f32; 3], mag_mgauss: [i16; 3], timestamp_us: u64) {
    CELLS.ext_mag.lock(|c| {
        c.set(ExtMagSample {
            mag_ut,
            mag_mgauss,
            timestamp_us,
        })
    });
}

#[inline]
pub fn read_ext_mag() -> ExtMagSample {
    CELLS.ext_mag.lock(|c| c.get())
}

#[inline]
pub fn read_raw_mag_for_cal() -> ([f32; 3], u64) {
    CELLS.raw_mag_cal.lock(|c| c.get())
}

#[inline]
pub fn publish_gnss_fix(fix: GnssFix, local_ned: Option<[f32; 3]>) {
    CELLS.gnss.lock(|c| c.set(GnssSnapshot { fix, local_ned }));
}

#[inline]
pub fn read_gnss_fix() -> GnssSnapshot {
    CELLS.gnss.lock(|c| c.get())
}

/// 整体参数变更（恢复默认、标定结果等）：所有分组代号都递增。
#[inline]
pub fn notify_param_update(params: CoreParams) {
    notify_param_update_group(params, None);
}

/// 单个参数变更：只递增它所在分组的代号（`None` 表示全部分组），P1 / P2 只重建该分组。
pub fn notify_param_update_group(params: CoreParams, group: Option<ParamGroupId>) {
    let gens = CELLS.param_gens.lock(|c| {
        let mut g = c.get();
        match group {
            Some(id) => g.bump(id),
            None => g.bump_all(),
        }
        c.set(g);
        g
    });
    CELLS.params.lock(|c| c.set(params));
    CMD.p1_params.signal((params, gens));
    CMD.p2_params.signal((params, gens));
}

/// P1 最近 1 s 窗口内单拍最长 CPU 时间占周期的千分比（`0..=1000`）。
pub fn p1_cpu_load_permille() -> u16 {
    let cpu_us = u64::from(read_snapshot().p1_max_cpu_us);
    (cpu_us.saturating_mul(1000) / P1_PERIOD_US.max(1)).min(1000) as u16
}

#[inline]
pub fn read_current_params() -> CoreParams {
    CELLS.params.lock(|c| c.get())
}
