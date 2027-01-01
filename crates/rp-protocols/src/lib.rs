#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 外部总线与通信协议层（纯 `no_std`）：
//! DroneCAN / VESC CAN / CRSF-ELRS / SBUS / u-blox UBX / MSP DisplayPort。

pub mod dronecan;
pub mod rc;
pub mod ubx;

use rp_bus::{RcInput, TimestampUs};
use rp_pal::CanFrame;

/// 支持的 RC 接收机协议解析器契约
pub trait RcReceiverParser {
    fn feed_byte(&mut self, byte: u8, now: TimestampUs) -> Option<RcInput>;
}

/// CAN 外设协议节点契约（同时覆盖 DroneCAN 与 VESC CAN）
pub trait CanDeviceProtocol {
    fn on_rx_frame(&mut self, frame: &CanFrame);
    fn next_tx_frame(&mut self, now: TimestampUs) -> Option<CanFrame>;
}

/// VESC CAN 扩展帧指令编码器（纯 no_std，零堆分配）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum VescCanPacketId {
    SetDuty = 0,
    SetCurrent = 1,
    SetCurrentBrake = 2,
    SetRpm = 3,
    SetPos = 4,
    Status1 = 9,
}

/// 构造 VESC CAN 扩展帧（如 `SetDuty` 或 `SetCurrent`）
pub fn encode_vesc_set_current(vesc_id: u8, current_a: f32, now: TimestampUs) -> CanFrame {
    let scaled = (current_a * 1000.0) as i32;
    let mut data = [0u8; 64];
    data[0..4].copy_from_slice(&scaled.to_be_bytes());
    CanFrame {
        id: ((VescCanPacketId::SetCurrent as u32) << 8) | (vesc_id as u32),
        extended: true,
        fd: false,
        len: 4,
        data,
        timestamp: now,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vesc_can_current_frame_matches_big_endian_spec() {
        let f = encode_vesc_set_current(12, 15.5, TimestampUs(100));
        assert_eq!(f.id, (1 << 8) | 12);
        assert_eq!(f.len, 4);
        assert_eq!(&f.data[0..4], &15_500i32.to_be_bytes());
    }
}

pub mod serial_mgr;
