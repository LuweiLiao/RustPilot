//! 周期遥测调度：按链路类型与节拍决定发送哪一组消息。

mod health;
mod motion;
mod slow;

use super::oneshot::send;
use super::{emit_home_position, TelemetryBoardInfo, TelemetryLinkKind, TelemetrySnapshotInput};
use crate::encode_attitude;
use health::emit_health;
use motion::emit_motion;
use rp_params::CoreParams;
use slow::emit_slow;

/// 周期遥测共用的发送端：序号、回调与帧缓冲
struct Tx<'a, F: FnMut(&[u8])> {
    seq: &'a mut u8,
    emit: F,
    out: [u8; 280],
}

impl<F: FnMut(&[u8])> Tx<'_, F> {
    /// 用当前序号编码一帧；编码成功才发送并递增序号
    fn put(&mut self, encode: impl FnOnce(u8, &mut [u8]) -> Option<usize>) {
        let n = encode(*self.seq, &mut self.out);
        send(self.seq, &mut self.emit, &self.out, n);
    }
}

#[allow(clippy::too_many_arguments)]
pub fn emit_periodic_telemetry<F: FnMut(&[u8])>(
    kind: TelemetryLinkKind,
    tick: u32,
    boot_ms: u32,
    sys_id: u8,
    seq: &mut u8,
    s: &TelemetrySnapshotInput,
    p: &CoreParams,
    board: &TelemetryBoardInfo,
    emit: F,
) {
    let every = match kind {
        TelemetryLinkKind::PrimaryUsb => 1,
        _ => 2,
    };
    let hb_div = match kind {
        TelemetryLinkKind::PrimaryUsb => 20,
        TelemetryLinkKind::TelemRadio => 5,
        TelemetryLinkKind::RenodeCoSim => 10,
    };
    let scaled_div = match kind {
        TelemetryLinkKind::PrimaryUsb => 2,
        _ => 2,
    };
    let mut heading_f = s.yaw_rad * 57.29578 * 100.0;
    while heading_f < 0.0 {
        heading_f += 36000.0;
    }
    while heading_f >= 36000.0 {
        heading_f -= 36000.0;
    }
    let heading = heading_f as u16;
    let mut tx = Tx {
        seq,
        emit,
        out: [0u8; 280],
    };
    tx.put(|seq, out| {
        encode_attitude(
            sys_id,
            1,
            seq,
            boot_ms,
            s.roll_rad,
            s.pitch_rad,
            s.yaw_rad,
            s.gyro_rad_s[0],
            s.gyro_rad_s[1],
            s.gyro_rad_s[2],
            out,
        )
    });
    if tick.is_multiple_of(every) {
        emit_motion(
            &mut tx, sys_id, tick, boot_ms, scaled_div, heading, s, board,
        );
    }
    if tick.is_multiple_of(hb_div) {
        emit_health(&mut tx, sys_id, boot_ms, heading, s, p, board);
    }
    if tick % 10 == 3 {
        emit_slow(&mut tx, sys_id, s);
    }
    if tick % 100 == 10 && (s.home_valid || s.gps_has_origin) {
        emit_home_position(sys_id, tx.seq, s, &mut tx.emit);
    }
}
