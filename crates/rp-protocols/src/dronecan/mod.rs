//! 纯 `no_std` DroneCAN / UAVCAN v0 协议栈（零堆分配、零 `unsafe`）。
//!
//! 严格对齐 UAVCAN v0 / DroneCAN 官方规范（与 `libcanard` 线级兼容）：
//! - 29-bit CAN 扩展帧 ID 编解码（Message / Service）
//! - 尾字节分帧协议（`SOT / EOT / TOGGLE / transfer_id`）与 `CRC-16/CCITT-FALSE`（`0x1021`，初值 `0xFFFF`，支持 `data_type_signature` 种子）
//! - 静态多帧接收重组器 [`TransferReassembler`] 与多帧发送拆分器 [`TransferEncoder`]
//! - 纯 `no_std` IEEE 754 binary16 编解码（[`f16_to_f32`] / [`f32_to_f16`]）
//! - [`DroneCanNode`] 实现 [`CanDeviceProtocol`]：
//!   - 周期发射 1 Hz `uavcan.protocol.NodeStatus`（DTID `341`）
//!   - 编码 `uavcan.equipment.esc.RawCommand`（DTID `1030`，最多 8 路 14-bit 有符号油门）
//!   - 解码 `uavcan.equipment.gnss.Fix2`（`1063`）、`uavcan.equipment.ahrs.MagneticFieldStrength`（`1001`）、
//!     `uavcan.equipment.air_data.StaticPressure`（`1028`）、`uavcan.equipment.power.BatteryInfo`（`1092`）、
//!     `uavcan.protocol.dynamic_node_id.Allocation`（`1`）
//!
//! 本文件只做门面与 [`DroneCanNode`] 状态机，编解码实现位于子模块。

use rp_bus::{EventRing, TimestampUs};
use rp_pal::CanFrame;

use crate::CanDeviceProtocol;

mod data_types;
mod dsdl;
mod dsdl_actuator;
mod dsdl_node;
mod dsdl_sensors;
mod frame;
#[cfg(test)]
mod tests;
mod transfer;

pub use data_types::{
    DTID_BATTERY_INFO, DTID_DYNAMIC_NODE_ID_ALLOCATION, DTID_ESC_RAW_COMMAND, DTID_GNSS_FIX2,
    DTID_MAGNETIC_FIELD_STRENGTH, DTID_NODE_STATUS, DTID_STATIC_PRESSURE, NODE_STATUS_PERIOD_US,
    SIG_BATTERY_INFO, SIG_DYNAMIC_NODE_ID_ALLOCATION, SIG_ESC_RAW_COMMAND, SIG_GNSS_FIX2,
    SIG_MAGNETIC_FIELD_STRENGTH, SIG_NODE_STATUS, SIG_STATIC_PRESSURE, TRANSFER_TIMEOUT_US,
};
pub use dsdl::{dsdl_decode_scalar, dsdl_encode_scalar, f16_to_f32, f32_to_f16, sign_extend_i64};
pub use dsdl_actuator::{decode_esc_raw_command, encode_esc_raw_command};
pub use dsdl_node::{DroneCanAllocation, NodeHealth, NodeMode, NodeStatus};
pub use dsdl_sensors::{
    DroneCanBatteryInfo, DroneCanGnssFix2, DroneCanMag, DroneCanStaticPressure,
};
pub use frame::{crc16_ccitt_false_update, transfer_crc16, CanId, TailByte};
pub use transfer::{encode_transfer_with_tid, TransferEncoder, TransferReassembler};

/// 完整纯 `no_std` DroneCAN 飞控节点实现（零堆分配）
#[derive(Clone, Debug)]
pub struct DroneCanNode {
    node_id: u8,
    health: NodeHealth,
    mode: NodeMode,
    sub_mode: u8,
    vendor_status: u16,
    boot_time: Option<TimestampUs>,
    last_node_status_tx: Option<TimestampUs>,
    node_status_enc: TransferEncoder,
    esc_cmd_enc: TransferEncoder,
    tx_queue: EventRing<CanFrame, 32>,
    rx_fix2: TransferReassembler<128>,
    rx_mag: TransferReassembler<64>,
    rx_baro: TransferReassembler<16>,
    rx_batt: TransferReassembler<64>,
    rx_alloc: TransferReassembler<32>,
    last_fix2: Option<DroneCanGnssFix2>,
    last_mag: Option<DroneCanMag>,
    last_static_pressure: Option<DroneCanStaticPressure>,
    last_battery: Option<DroneCanBatteryInfo>,
    last_allocation: Option<DroneCanAllocation>,
    rx_frames: u32,
    tx_frames: u32,
}

impl DroneCanNode {
    pub fn new(node_id: u8) -> Self {
        Self {
            node_id: node_id.clamp(1, 127),
            health: NodeHealth::Ok,
            mode: NodeMode::Operational,
            sub_mode: 0,
            vendor_status: 0,
            boot_time: None,
            last_node_status_tx: None,
            node_status_enc: TransferEncoder::new(),
            esc_cmd_enc: TransferEncoder::new(),
            tx_queue: EventRing::new(),
            rx_fix2: TransferReassembler::new(),
            rx_mag: TransferReassembler::new(),
            rx_baro: TransferReassembler::new(),
            rx_batt: TransferReassembler::new(),
            rx_alloc: TransferReassembler::new(),
            last_fix2: None,
            last_mag: None,
            last_static_pressure: None,
            last_battery: None,
            last_allocation: None,
            rx_frames: 0,
            tx_frames: 0,
        }
    }

    #[inline]
    pub const fn node_id(&self) -> u8 {
        self.node_id
    }

    #[inline]
    pub fn set_health(&mut self, health: NodeHealth) {
        self.health = health;
    }

    #[inline]
    pub fn set_mode(&mut self, mode: NodeMode) {
        self.mode = mode;
    }

    #[inline]
    pub fn set_sub_mode(&mut self, sub_mode: u8) {
        self.sub_mode = sub_mode & 0x07;
    }

    #[inline]
    pub fn set_vendor_status(&mut self, code: u16) {
        self.vendor_status = code;
    }

    /// 将最多 8 路电调 14-bit 有符号指令（`-8192..=8191`）编码为 `esc.RawCommand (1030)` 并入队发送
    pub fn queue_esc_raw_command(&mut self, commands: &[i16], now: TimestampUs) -> usize {
        let mut payload = [0u8; 14];
        let payload_len = encode_esc_raw_command(commands, &mut payload);
        if payload_len == 0 {
            return 0;
        }
        let can_id = CanId::message(5, DTID_ESC_RAW_COMMAND, self.node_id);
        let mut frames = [CanFrame::default(); 4];
        let Some(n) = self.esc_cmd_enc.encode(
            can_id,
            SIG_ESC_RAW_COMMAND,
            &payload[..payload_len],
            now,
            &mut frames,
        ) else {
            return 0;
        };
        let mut pushed = 0usize;
        for f in &frames[..n] {
            if self.tx_queue.push(*f) {
                pushed += 1;
            }
        }
        pushed
    }

    #[inline]
    pub const fn last_fix2(&self) -> Option<DroneCanGnssFix2> {
        self.last_fix2
    }

    #[inline]
    pub const fn last_mag(&self) -> Option<DroneCanMag> {
        self.last_mag
    }

    #[inline]
    pub const fn last_static_pressure(&self) -> Option<DroneCanStaticPressure> {
        self.last_static_pressure
    }

    #[inline]
    pub const fn last_battery(&self) -> Option<DroneCanBatteryInfo> {
        self.last_battery
    }

    #[inline]
    pub const fn last_allocation(&self) -> Option<DroneCanAllocation> {
        self.last_allocation
    }

    #[inline]
    pub const fn rx_frames(&self) -> u32 {
        self.rx_frames
    }

    #[inline]
    pub const fn tx_frames(&self) -> u32 {
        self.tx_frames
    }

    #[inline]
    pub const fn tx_queue_len(&self) -> usize {
        self.tx_queue.len()
    }
}

impl Default for DroneCanNode {
    fn default() -> Self {
        Self::new(10)
    }
}

impl CanDeviceProtocol for DroneCanNode {
    fn on_rx_frame(&mut self, frame: &CanFrame) {
        if !frame.extended || frame.len == 0 || frame.len > 8 {
            return;
        }
        self.rx_frames = self.rx_frames.saturating_add(1);
        let id = CanId::decode(frame.id);
        if id.service_not_msg {
            return;
        }

        // 匿名消息（source_node_id == 0）的真实 DTID 仅占低 2 位（例如 dynamic_node_id.Allocation = 1）
        let effective_dtid = if id.source_node_id == 0 {
            id.data_type_id & 0x0003
        } else {
            id.data_type_id
        };

        match effective_dtid {
            DTID_GNSS_FIX2 => {
                if let Some(payload) = self.rx_fix2.feed_frame(frame, SIG_GNSS_FIX2) {
                    if let Some(fix) =
                        DroneCanGnssFix2::decode(payload, id.source_node_id, frame.timestamp)
                    {
                        self.last_fix2 = Some(fix);
                    }
                }
            }
            DTID_MAGNETIC_FIELD_STRENGTH => {
                if let Some(payload) = self.rx_mag.feed_frame(frame, SIG_MAGNETIC_FIELD_STRENGTH) {
                    if let Some(mag) =
                        DroneCanMag::decode(payload, id.source_node_id, frame.timestamp)
                    {
                        self.last_mag = Some(mag);
                    }
                }
            }
            DTID_STATIC_PRESSURE => {
                if let Some(payload) = self.rx_baro.feed_frame(frame, SIG_STATIC_PRESSURE) {
                    if let Some(baro) =
                        DroneCanStaticPressure::decode(payload, id.source_node_id, frame.timestamp)
                    {
                        self.last_static_pressure = Some(baro);
                    }
                }
            }
            DTID_BATTERY_INFO => {
                if let Some(payload) = self.rx_batt.feed_frame(frame, SIG_BATTERY_INFO) {
                    if let Some(batt) =
                        DroneCanBatteryInfo::decode(payload, id.source_node_id, frame.timestamp)
                    {
                        self.last_battery = Some(batt);
                    }
                }
            }
            DTID_DYNAMIC_NODE_ID_ALLOCATION => {
                if let Some(payload) = self
                    .rx_alloc
                    .feed_frame(frame, SIG_DYNAMIC_NODE_ID_ALLOCATION)
                {
                    if let Some(alloc) =
                        DroneCanAllocation::decode(payload, id.source_node_id, frame.timestamp)
                    {
                        self.last_allocation = Some(alloc);
                    }
                }
            }
            _ => {}
        }
    }

    fn next_tx_frame(&mut self, now: TimestampUs) -> Option<CanFrame> {
        let boot = *self.boot_time.get_or_insert(now);
        let due_status = match self.last_node_status_tx {
            None => true,
            Some(last) => now.saturating_sub(last) >= NODE_STATUS_PERIOD_US,
        };

        if due_status {
            let status = NodeStatus {
                uptime_sec: (now.saturating_sub(boot) / 1_000_000) as u32,
                health: self.health,
                mode: self.mode,
                sub_mode: self.sub_mode,
                vendor_specific_status_code: self.vendor_status,
            };
            let payload = status.encode();
            let can_id = CanId::message(16, DTID_NODE_STATUS, self.node_id);
            let mut frames = [CanFrame::default(); 1];
            if self
                .node_status_enc
                .encode(can_id, SIG_NODE_STATUS, &payload, now, &mut frames)
                == Some(1)
                && self.tx_queue.push(frames[0])
            {
                self.last_node_status_tx = Some(now);
            }
        }

        let frame = self.tx_queue.pop();
        if frame.is_some() {
            self.tx_frames = self.tx_frames.saturating_add(1);
        }
        frame
    }
}
