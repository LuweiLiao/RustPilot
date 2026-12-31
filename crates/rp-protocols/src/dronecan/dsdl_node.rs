//! 节点协议消息：`NodeStatus` 与动态节点 ID `Allocation` 编解码。

use rp_bus::TimestampUs;

use super::dsdl::{dsdl_decode_scalar, dsdl_encode_scalar};

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum NodeHealth {
    #[default]
    Ok = 0,
    Warning = 1,
    Error = 2,
    Critical = 3,
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum NodeMode {
    #[default]
    Operational = 0,
    Initialization = 1,
    Maintenance = 2,
    SoftwareUpdate = 3,
    Offline = 7,
}

/// `uavcan.protocol.NodeStatus`（DTID `341`，7 字节载荷）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct NodeStatus {
    pub uptime_sec: u32,
    pub health: NodeHealth,
    pub mode: NodeMode,
    pub sub_mode: u8,
    pub vendor_specific_status_code: u16,
}

impl NodeStatus {
    pub fn encode(&self) -> [u8; 7] {
        let mut buf = [0u8; 7];
        dsdl_encode_scalar(&mut buf, 0, 32, self.uptime_sec as u64);
        dsdl_encode_scalar(&mut buf, 32, 2, (self.health as u8) as u64);
        dsdl_encode_scalar(&mut buf, 34, 3, (self.mode as u8) as u64);
        dsdl_encode_scalar(&mut buf, 37, 3, (self.sub_mode & 0x07) as u64);
        dsdl_encode_scalar(&mut buf, 40, 16, self.vendor_specific_status_code as u64);
        buf
    }

    pub fn decode(payload: &[u8]) -> Option<Self> {
        if payload.len() < 7 {
            return None;
        }
        let uptime_sec = dsdl_decode_scalar(payload, 0, 32) as u32;
        let health = match dsdl_decode_scalar(payload, 32, 2) as u8 {
            0 => NodeHealth::Ok,
            1 => NodeHealth::Warning,
            2 => NodeHealth::Error,
            _ => NodeHealth::Critical,
        };
        let mode = match dsdl_decode_scalar(payload, 34, 3) as u8 {
            0 => NodeMode::Operational,
            1 => NodeMode::Initialization,
            2 => NodeMode::Maintenance,
            3 => NodeMode::SoftwareUpdate,
            _ => NodeMode::Offline,
        };
        let sub_mode = dsdl_decode_scalar(payload, 37, 3) as u8;
        let vendor_specific_status_code = dsdl_decode_scalar(payload, 40, 16) as u16;
        Some(Self {
            uptime_sec,
            health,
            mode,
            sub_mode,
            vendor_specific_status_code,
        })
    }
}

/// `uavcan.protocol.dynamic_node_id.Allocation`（DTID `1`）解码快照
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct DroneCanAllocation {
    pub rx_timestamp: TimestampUs,
    pub source_node_id: u8,
    pub allocated_node_id: u8,
    pub first_part_of_unique_id: bool,
    pub unique_id: [u8; 16],
    pub unique_id_len: u8,
}

impl DroneCanAllocation {
    pub fn encode(&self, out: &mut [u8; 17]) -> usize {
        let len = (self.unique_id_len as usize).min(16);
        out[0] = ((self.allocated_node_id & 0x7F) << 1) | (self.first_part_of_unique_id as u8);
        out[1..1 + len].copy_from_slice(&self.unique_id[..len]);
        1 + len
    }

    pub fn decode(payload: &[u8], source_node_id: u8, rx_timestamp: TimestampUs) -> Option<Self> {
        if payload.is_empty() {
            return None;
        }
        let allocated_node_id = (payload[0] >> 1) & 0x7F;
        let first_part_of_unique_id = (payload[0] & 0x01) != 0;
        let uid_len = (payload.len() - 1).min(16);
        let mut unique_id = [0u8; 16];
        unique_id[..uid_len].copy_from_slice(&payload[1..1 + uid_len]);
        Some(Self {
            rx_timestamp,
            source_node_id,
            allocated_node_id,
            first_part_of_unique_id,
            unique_id,
            unique_id_len: uid_len as u8,
        })
    }
}
