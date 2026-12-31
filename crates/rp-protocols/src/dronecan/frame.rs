//! CAN 帧级线格式：29-bit 扩展 ID、尾字节与传输 CRC-16/CCITT-FALSE。

/// DroneCAN / UAVCAN v0 29-bit CAN 扩展标识符语义结构
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct CanId {
    /// 优先级 `0..=31`（0 最高）
    pub priority: u8,
    /// 数据类型 ID（Message 为 16-bit，Service 为 8-bit）
    pub data_type_id: u16,
    /// 源节点 ID（`0..=127`，`0` 表示匿名消息）
    pub source_node_id: u8,
    /// `true` 表示 Service 帧，`false` 表示 Message 广播帧
    pub service_not_msg: bool,
    /// 目标节点 ID（仅 Service 帧有效，`1..=127`）
    pub dest_node_id: u8,
    /// `true` 表示 Service Request，`false` 表示 Service Response（仅 Service 帧有效）
    pub request_not_response: bool,
}

impl CanId {
    pub const fn message(priority: u8, data_type_id: u16, source_node_id: u8) -> Self {
        Self {
            priority: priority & 0x1F,
            data_type_id,
            source_node_id: source_node_id & 0x7F,
            service_not_msg: false,
            dest_node_id: 0,
            request_not_response: false,
        }
    }

    pub const fn service(
        priority: u8,
        service_type_id: u8,
        request_not_response: bool,
        dest_node_id: u8,
        source_node_id: u8,
    ) -> Self {
        Self {
            priority: priority & 0x1F,
            data_type_id: service_type_id as u16,
            source_node_id: source_node_id & 0x7F,
            service_not_msg: true,
            dest_node_id: dest_node_id & 0x7F,
            request_not_response,
        }
    }

    /// 编码为 29-bit CAN 扩展标识符
    pub const fn encode(self) -> u32 {
        let prio = ((self.priority & 0x1F) as u32) << 24;
        let src = (self.source_node_id & 0x7F) as u32;
        if self.service_not_msg {
            let dtid = ((self.data_type_id & 0xFF) as u32) << 16;
            let req = (self.request_not_response as u32) << 15;
            let dst = ((self.dest_node_id & 0x7F) as u32) << 8;
            prio | dtid | req | dst | (1 << 7) | src
        } else {
            let dtid = (self.data_type_id as u32) << 8;
            prio | dtid | src
        }
    }

    /// 从 29-bit CAN 扩展标识符解码
    pub const fn decode(raw: u32) -> Self {
        let priority = ((raw >> 24) & 0x1F) as u8;
        let service_not_msg = ((raw >> 7) & 0x01) != 0;
        let source_node_id = (raw & 0x7F) as u8;
        if service_not_msg {
            Self {
                priority,
                data_type_id: ((raw >> 16) & 0xFF) as u16,
                source_node_id,
                service_not_msg: true,
                dest_node_id: ((raw >> 8) & 0x7F) as u8,
                request_not_response: ((raw >> 15) & 0x01) != 0,
            }
        } else {
            Self {
                priority,
                data_type_id: ((raw >> 8) & 0xFFFF) as u16,
                source_node_id,
                service_not_msg: false,
                dest_node_id: 0,
                request_not_response: false,
            }
        }
    }
}

/// UAVCAN v0 帧尾控制字节
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct TailByte {
    pub sot: bool,
    pub eot: bool,
    pub toggle: bool,
    pub transfer_id: u8,
}

impl TailByte {
    pub const fn encode(self) -> u8 {
        ((self.sot as u8) << 7)
            | ((self.eot as u8) << 6)
            | ((self.toggle as u8) << 5)
            | (self.transfer_id & 0x1F)
    }

    pub const fn decode(raw: u8) -> Self {
        Self {
            sot: (raw & 0x80) != 0,
            eot: (raw & 0x40) != 0,
            toggle: (raw & 0x20) != 0,
            transfer_id: raw & 0x1F,
        }
    }
}

/// 增量计算 `CRC-16/CCITT-FALSE`（多项式 `0x1021`，初值 `0xFFFF`，MSB-first，无反转）
pub fn crc16_ccitt_false_update(mut crc: u16, data: &[u8]) -> u16 {
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// 计算带 `data_type_signature` 种子（小端 8 字节）的 DroneCAN 多帧传输校验和
pub fn transfer_crc16(data_type_signature: u64, payload: &[u8]) -> u16 {
    let seeded = crc16_ccitt_false_update(0xFFFF, &data_type_signature.to_le_bytes());
    crc16_ccitt_false_update(seeded, payload)
}
