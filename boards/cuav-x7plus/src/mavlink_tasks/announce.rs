//! USB 链路上的状态播报：EKF 对齐、RC 锁定/失控与 PreArm 门禁提示。

use core::fmt::Write as FmtWrite;
use core::sync::atomic::Ordering;

use heapless::String;
use rp_ap_compat::mavlink_ext::{
    MAV_SEVERITY_ERROR, MAV_SEVERITY_INFO, MAV_SEVERITY_NOTICE, MAV_SEVERITY_WARNING,
};

use crate::board_state::{push_statustext_to, MavLinkSink};
use crate::{periph, rt_loop};

/// 一次 USB 连接内已播报过的内容。
#[derive(Default)]
pub(super) struct UsbAnnouncer {
    ekf_aligned_sent: bool,
    last_rc_locked: Option<bool>,
    prearm_announced_once: bool,
    last_prearm_tick: u32,
    note_str: String<50>,
}

impl UsbAnnouncer {
    /// 每个 50 ms 遥测节拍调用一次。
    pub(super) fn poll(
        &mut self,
        tick_idx: u32,
        snap: &rt_loop::RtSnapshot,
        sys_id: u8,
        seq: &mut u8,
    ) {
        let mut say = |severity: u8, text: &str| {
            push_statustext_to(MavLinkSink::Usb, sys_id, seq, severity, text);
        };

        // EKF 对齐完成提示（连接后且姿态收敛）
        if !self.ekf_aligned_sent
            && tick_idx >= 8
            && snap.attitude_healthy
            && snap.p2_loop_count >= 150
        {
            self.ekf_aligned_sent = true;
            say(MAV_SEVERITY_INFO, "EKF3 IMU0 tilt alignment complete");
            if rt_loop::ekf_mag_aligned() || snap.position_healthy {
                say(MAV_SEVERITY_INFO, "EKF3 IMU0 yaw alignment complete");
            }
        }

        // RC 锁定 / 失控状态变化提示
        if tick_idx >= 12 {
            let rc_locked = !snap.rc_failsafe && periph::RC.frames_rx.load(Ordering::Relaxed) > 0;
            if self.last_rc_locked != Some(rc_locked) {
                self.last_rc_locked = Some(rc_locked);
                if rc_locked {
                    self.note_str.clear();
                    let _ = write!(
                        self.note_str,
                        "RC: {} locked (16ch)",
                        periph::rc_link_mode_str()
                    );
                    say(MAV_SEVERITY_INFO, self.note_str.as_str());
                } else if tick_idx > 20 {
                    say(MAV_SEVERITY_WARNING, "RC Failsafe: Active");
                }
            }
        }

        // PreArm 门禁自检提示（连接 1.5s 后首次播报，未解锁存在拦阻时每 30s 播报一次）
        if !snap.armed
            && ((tick_idx >= 30 && !self.prearm_announced_once)
                || (self.prearm_announced_once
                    && snap.prearm_mask != 0
                    && tick_idx.wrapping_sub(self.last_prearm_tick) >= 600))
        {
            self.prearm_announced_once = true;
            self.last_prearm_tick = tick_idx;
            if snap.prearm_mask != 0 {
                say(
                    MAV_SEVERITY_ERROR,
                    rt_loop::prearm_reason_text(snap.prearm_mask),
                );
            } else {
                say(
                    MAV_SEVERITY_NOTICE,
                    "PreArm: All checks passed, ready to arm",
                );
            }
        }
    }
}
