//! MAVLink 字节流拆帧。

use rp_ap_compat::mavlink_ardupilot::MAVLINK_V1_STX;
use rp_ap_compat::mavlink_gcs::decode_gcs_mavlink_v2;
use rp_ap_compat::MAVLINK_V2_STX;

/// MAVLink v1 (`0xFE`) + v2 (`0xFD`) 流式拆帧器（用于 TCP 5760 字节流与 UDP 报文）
#[derive(Clone, Debug)]
pub struct MavStreamParser {
    buf: Vec<u8>,
}

impl Default for MavStreamParser {
    fn default() -> Self {
        Self::new()
    }
}

impl MavStreamParser {
    pub fn new() -> Self {
        Self {
            buf: Vec::with_capacity(512),
        }
    }

    /// 喂入任意长度字节流，返回所有解析出的合法 MAVLink 原始完整帧
    pub fn push_bytes(&mut self, bytes: &[u8]) -> Vec<Vec<u8>> {
        let mut out = Vec::new();
        for &b in bytes {
            if self.buf.is_empty() && b != MAVLINK_V2_STX && b != MAVLINK_V1_STX {
                continue;
            }
            if self.buf.len() >= 296 {
                self.resync(1);
            }
            self.buf.push(b);

            loop {
                if self.buf.len() < 3 {
                    break;
                }
                let expect = if self.buf[0] == MAVLINK_V2_STX {
                    if (self.buf[2] & !0x01) != 0 {
                        self.resync(1);
                        continue;
                    }
                    let sig_len = if (self.buf[2] & 0x01) != 0 { 13 } else { 0 };
                    12 + (self.buf[1] as usize) + sig_len
                } else if self.buf[0] == MAVLINK_V1_STX {
                    8 + (self.buf[1] as usize)
                } else {
                    self.resync(1);
                    continue;
                };
                if expect > 296 {
                    self.resync(1);
                    continue;
                }
                if self.buf.len() < expect {
                    break;
                }
                let frame = self.buf[..expect].to_vec();
                if decode_gcs_mavlink_v2(&frame).is_some() {
                    out.push(frame);
                    self.resync(expect);
                } else {
                    self.resync(1);
                }
            }
        }
        out
    }

    fn resync(&mut self, skip: usize) {
        let start = skip.min(self.buf.len());
        if let Some(rel) = self.buf[start..]
            .iter()
            .position(|&x| x == MAVLINK_V2_STX || x == MAVLINK_V1_STX)
        {
            let pos = start + rel;
            self.buf.drain(..pos);
        } else {
            self.buf.clear();
        }
    }
}
