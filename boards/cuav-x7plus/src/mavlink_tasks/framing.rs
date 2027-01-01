//! 字节流上的 MAVLink v1/v2 帧重组与分发（USB 与 TELEM1 链路共用）。

use core::sync::atomic::{AtomicU32, Ordering};

use rp_ap_compat::mavlink_ardupilot::MAVLINK_V1_STX;
use rp_ap_compat::MAVLINK_V2_STX;
use rp_runtime::gcs::{InboundOutcome, SigningRejectCounters};

use crate::board_state::{MavLinkSink, X7GcsHost, SIGNING};

pub(super) struct MavFrameAssembler {
    acc: [u8; 280],
    len: usize,
}

impl MavFrameAssembler {
    pub(super) const fn new() -> Self {
        Self {
            acc: [0; 280],
            len: 0,
        }
    }

    /// 丢弃未拼完的半帧（链路空闲超时或字节流被其他协议接管时调用）。
    pub(super) fn reset(&mut self) {
        self.len = 0;
    }

    /// 跳过前 `skip` 字节，并对齐到下一个帧头。
    fn resync_next_stx(&mut self, skip: usize) {
        let start = skip.min(self.len);
        if let Some(rel) = self.acc[start..self.len]
            .iter()
            .position(|&x| x == MAVLINK_V2_STX || x == MAVLINK_V1_STX)
        {
            let pos = start + rel;
            let rem = self.len - pos;
            self.acc.copy_within(pos..self.len, 0);
            self.len = rem;
        } else {
            self.len = 0;
        }
    }

    /// 喂入一个字节，并分发由此凑齐的所有完整帧。
    pub(super) async fn feed(
        &mut self,
        b: u8,
        reply_seq: &mut u8,
        sink: MavLinkSink,
        rx_frames: &AtomicU32,
    ) {
        if self.len == 0 && b != MAVLINK_V2_STX && b != MAVLINK_V1_STX {
            return;
        }
        if self.len < self.acc.len() {
            self.acc[self.len] = b;
            self.len += 1;
        } else {
            self.resync_next_stx(1);
            if self.len < self.acc.len() {
                self.acc[self.len] = b;
                self.len += 1;
            }
        }

        loop {
            if self.len < 3 {
                break;
            }
            let expect = if self.acc[0] == MAVLINK_V2_STX {
                if (self.acc[2] & !0x01) != 0 {
                    self.resync_next_stx(1);
                    continue;
                }
                let sig_len = if (self.acc[2] & 0x01) != 0 { 13 } else { 0 };
                12 + (self.acc[1] as usize) + sig_len
            } else if self.acc[0] == MAVLINK_V1_STX {
                8 + (self.acc[1] as usize)
            } else {
                self.resync_next_stx(1);
                continue;
            };
            if expect > self.acc.len() {
                self.resync_next_stx(1);
                continue;
            }
            if self.len < expect {
                break;
            }
            let mut frame_copy = [0u8; 280];
            frame_copy[..expect].copy_from_slice(&self.acc[..expect]);
            let frame = &frame_copy[..expect];
            // 服务、机载计算机（SET_ATTITUDE_TARGET / SET_POSITION_TARGET_*）与地面站帧
            // 一律先过签名门禁再分发；被拒的帧静默丢弃并计数。
            let mut host = X7GcsHost;
            let mut rejects = SigningRejectCounters::default();
            let outcome = rp_runtime::gcs::dispatch_inbound_frame(
                &mut host,
                frame,
                reply_seq,
                sink,
                &mut rejects,
            )
            .await;
            match outcome {
                InboundOutcome::Dispatched => {
                    rx_frames.fetch_add(1, Ordering::Relaxed);
                    self.resync_next_stx(expect);
                }
                InboundOutcome::Rejected(_) => {
                    SIGNING.lock(|g| merge_rejects(&mut g.borrow_mut().rejects, &rejects));
                    self.resync_next_stx(expect);
                }
                InboundOutcome::Unknown => self.resync_next_stx(1),
            }
        }
    }
}

fn merge_rejects(total: &mut SigningRejectCounters, add: &SigningRejectCounters) {
    total.invalid_length = total.invalid_length.saturating_add(add.invalid_length);
    total.invalid_signature = total
        .invalid_signature
        .saturating_add(add.invalid_signature);
    total.replay = total.replay.saturating_add(add.replay);
    total.timestamp_skew = total.timestamp_skew.saturating_add(add.timestamp_skew);
    total.unsigned_rejected = total
        .unsigned_rejected
        .saturating_add(add.unsigned_rejected);
}
