//! 字节流上的 MAVLink v1/v2 帧重组与分发（USB 与 TELEM1 链路共用）。

use core::sync::atomic::{AtomicU32, Ordering};

use rp_ap_compat::mavlink_ardupilot::MAVLINK_V1_STX;
use rp_ap_compat::mavlink_gcs::decode_gcs_mavlink_v2;
use rp_ap_compat::{decode_common_inbound, decode_service_inbound, MAVLINK_V2_STX};

use crate::board_state::{MavLinkSink, X7GcsHost};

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
            if let Some(service) = decode_service_inbound(frame) {
                rx_frames.fetch_add(1, Ordering::Relaxed);
                let mut host = X7GcsHost;
                rp_runtime::gcs::handle_service_frame(&mut host, service);
                self.resync_next_stx(expect);
            } else if let Some(common) = decode_common_inbound(frame) {
                rx_frames.fetch_add(1, Ordering::Relaxed);
                let mut host = X7GcsHost;
                rp_runtime::gcs::handle_common_offboard_frame(&mut host, common);
                self.resync_next_stx(expect);
            } else if let Some(parsed) = decode_gcs_mavlink_v2(frame) {
                rx_frames.fetch_add(1, Ordering::Relaxed);
                let mut host = X7GcsHost;
                rp_runtime::gcs::handle_gcs_frame(&mut host, parsed, frame, reply_seq, sink).await;
                self.resync_next_stx(expect);
            } else {
                self.resync_next_stx(1);
            }
        }
    }
}
