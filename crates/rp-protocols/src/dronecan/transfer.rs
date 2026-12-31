//! 多帧传输层：接收重组器与发送拆分器。

use rp_bus::TimestampUs;
use rp_pal::CanFrame;

use super::data_types::TRANSFER_TIMEOUT_US;
use super::frame::{transfer_crc16, CanId, TailByte};

/// 单流静态多帧传输重组器（零堆分配，支持单帧与多帧 CRC16 校验）
#[derive(Clone, Debug)]
pub struct TransferReassembler<const MAX_PAYLOAD: usize> {
    active: bool,
    expected_toggle: bool,
    transfer_id: u8,
    source_node_id: u8,
    data_type_id: u16,
    expected_crc: u16,
    last_rx_time: TimestampUs,
    len: usize,
    payload: [u8; MAX_PAYLOAD],
    crc_errors: u32,
    toggle_errors: u32,
    overflow_errors: u32,
}

impl<const MAX_PAYLOAD: usize> TransferReassembler<MAX_PAYLOAD> {
    pub const fn new() -> Self {
        Self {
            active: false,
            expected_toggle: false,
            transfer_id: 0,
            source_node_id: 0,
            data_type_id: 0,
            expected_crc: 0,
            last_rx_time: TimestampUs(0),
            len: 0,
            payload: [0u8; MAX_PAYLOAD],
            crc_errors: 0,
            toggle_errors: 0,
            overflow_errors: 0,
        }
    }

    #[inline]
    pub const fn crc_errors(&self) -> u32 {
        self.crc_errors
    }

    #[inline]
    pub const fn toggle_errors(&self) -> u32 {
        self.toggle_errors
    }

    #[inline]
    pub const fn overflow_errors(&self) -> u32 {
        self.overflow_errors
    }

    /// 喂入一帧经典 CAN 帧（1..=8 字节），当完整传输完成且通过 CRC16 校验时返回载荷切片
    pub fn feed_frame(&mut self, frame: &CanFrame, data_type_signature: u64) -> Option<&[u8]> {
        if !frame.extended || frame.len == 0 || frame.len > 8 {
            return None;
        }
        let frame_len = frame.len as usize;
        let tail = TailByte::decode(frame.data[frame_len - 1]);
        let can_id = CanId::decode(frame.id);
        let body_len = frame_len - 1;

        // 1) 单帧传输（SOT=1, EOT=1, TOGGLE=0，无 CRC16）
        if tail.sot && tail.eot {
            if tail.toggle || body_len > MAX_PAYLOAD {
                if body_len > MAX_PAYLOAD {
                    self.overflow_errors = self.overflow_errors.saturating_add(1);
                } else {
                    self.toggle_errors = self.toggle_errors.saturating_add(1);
                }
                self.active = false;
                return None;
            }
            self.payload[..body_len].copy_from_slice(&frame.data[..body_len]);
            self.len = body_len;
            self.active = false;
            self.source_node_id = can_id.source_node_id;
            self.data_type_id = can_id.data_type_id;
            self.transfer_id = tail.transfer_id;
            self.last_rx_time = frame.timestamp;
            return Some(&self.payload[..self.len]);
        }

        // 2) 多帧传输首帧（SOT=1, EOT=0, TOGGLE=0，前 2 字节为小端 CRC16）
        if tail.sot {
            if tail.toggle || body_len < 2 {
                self.toggle_errors = self.toggle_errors.saturating_add(1);
                self.active = false;
                return None;
            }
            let first_data_len = body_len - 2;
            if first_data_len > MAX_PAYLOAD {
                self.overflow_errors = self.overflow_errors.saturating_add(1);
                self.active = false;
                return None;
            }
            self.expected_crc = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            self.payload[..first_data_len].copy_from_slice(&frame.data[2..2 + first_data_len]);
            self.len = first_data_len;
            self.active = true;
            self.expected_toggle = true;
            self.transfer_id = tail.transfer_id;
            self.source_node_id = can_id.source_node_id;
            self.data_type_id = can_id.data_type_id;
            self.last_rx_time = frame.timestamp;
            return None;
        }

        // 3) 多帧后续帧（SOT=0）
        if !self.active {
            return None;
        }
        if frame.timestamp.saturating_sub(self.last_rx_time) > TRANSFER_TIMEOUT_US {
            self.active = false;
            return None;
        }
        if can_id.source_node_id != self.source_node_id
            || can_id.data_type_id != self.data_type_id
            || tail.transfer_id != self.transfer_id
        {
            return None;
        }
        if tail.toggle != self.expected_toggle {
            self.toggle_errors = self.toggle_errors.saturating_add(1);
            self.active = false;
            return None;
        }
        if self.len + body_len > MAX_PAYLOAD {
            self.overflow_errors = self.overflow_errors.saturating_add(1);
            self.active = false;
            return None;
        }

        self.payload[self.len..self.len + body_len].copy_from_slice(&frame.data[..body_len]);
        self.len += body_len;
        self.expected_toggle = !self.expected_toggle;
        self.last_rx_time = frame.timestamp;

        if tail.eot {
            self.active = false;
            let calc_crc = transfer_crc16(data_type_signature, &self.payload[..self.len]);
            if calc_crc == self.expected_crc {
                return Some(&self.payload[..self.len]);
            }
            self.crc_errors = self.crc_errors.saturating_add(1);
        }
        None
    }
}

impl<const MAX_PAYLOAD: usize> Default for TransferReassembler<MAX_PAYLOAD> {
    fn default() -> Self {
        Self::new()
    }
}

/// DroneCAN 多帧发送拆分器（自动管理 5-bit `transfer_id` 滚动）
#[derive(Copy, Clone, Debug, Default)]
pub struct TransferEncoder {
    next_transfer_id: u8,
}

impl TransferEncoder {
    pub const fn new() -> Self {
        Self {
            next_transfer_id: 0,
        }
    }

    #[inline]
    pub const fn next_transfer_id(&self) -> u8 {
        self.next_transfer_id
    }

    /// 将载荷编码为 1 帧或多帧经典 CAN 帧写入 `out`，并推进 `transfer_id`，返回写入帧数
    pub fn encode(
        &mut self,
        can_id: CanId,
        data_type_signature: u64,
        payload: &[u8],
        now: TimestampUs,
        out: &mut [CanFrame],
    ) -> Option<usize> {
        let tid = self.next_transfer_id & 0x1F;
        let count = encode_transfer_with_tid(can_id, data_type_signature, payload, tid, now, out)?;
        self.next_transfer_id = (tid + 1) & 0x1F;
        Some(count)
    }
}

/// 无状态传输分帧编码器（指定 `transfer_id`），返回写入 `out` 的 CAN 帧数量
pub fn encode_transfer_with_tid(
    can_id: CanId,
    data_type_signature: u64,
    payload: &[u8],
    transfer_id: u8,
    now: TimestampUs,
    out: &mut [CanFrame],
) -> Option<usize> {
    let raw_id = can_id.encode();
    let tid = transfer_id & 0x1F;

    // 单帧快速路径（<= 7 字节，无 CRC16）
    if payload.len() <= 7 {
        if out.is_empty() {
            return None;
        }
        let mut data = [0u8; 64];
        data[..payload.len()].copy_from_slice(payload);
        data[payload.len()] = TailByte {
            sot: true,
            eot: true,
            toggle: false,
            transfer_id: tid,
        }
        .encode();
        out[0] = CanFrame {
            id: raw_id,
            extended: true,
            fd: false,
            len: (payload.len() + 1) as u8,
            data,
            timestamp: now,
        };
        return Some(1);
    }

    // 多帧路径：首帧带 2 字节 LE CRC16 + 5 字节载荷，后续每帧最多 7 字节载荷
    let total_stream_bytes = payload.len() + 2;
    let total_frames = total_stream_bytes.div_ceil(7);
    if out.len() < total_frames {
        return None;
    }

    let crc = transfer_crc16(data_type_signature, payload).to_le_bytes();
    let mut offset = 0usize;
    let mut frame_idx = 0usize;
    let mut toggle = false;

    while frame_idx < total_frames {
        let mut data = [0u8; 64];
        let mut written = 0usize;
        if frame_idx == 0 {
            data[0] = crc[0];
            data[1] = crc[1];
            written = 2;
            let take = (payload.len() - offset).min(5);
            data[2..2 + take].copy_from_slice(&payload[offset..offset + take]);
            offset += take;
            written += take;
        } else {
            let take = (payload.len() - offset).min(7);
            data[..take].copy_from_slice(&payload[offset..offset + take]);
            offset += take;
            written += take;
        }

        let sot = frame_idx == 0;
        let eot = frame_idx + 1 == total_frames;
        data[written] = TailByte {
            sot,
            eot,
            toggle,
            transfer_id: tid,
        }
        .encode();

        out[frame_idx] = CanFrame {
            id: raw_id,
            extended: true,
            fd: false,
            len: (written + 1) as u8,
            data,
            timestamp: now,
        };

        toggle = !toggle;
        frame_idx += 1;
    }

    Some(total_frames)
}
