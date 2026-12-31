//! MAVFTP 操作码与载荷线缆编解码。

use core::fmt;

pub const MAV_FTP_HEADER_LEN: usize = 12;

pub const MAV_FTP_MAX_DATA_LEN: usize = 239;

pub const MAV_FTP_PAYLOAD_LEN: usize = 251;

/// MAVLink FTP 操作码（官方 `common.xml` `MAV_FTP_OPCODE`）
pub const FTP_OP_NONE: u8 = 0;

pub const FTP_OP_TERMINATE_SESSION: u8 = 1;

pub const FTP_OP_RESET_SESSIONS: u8 = 2;

pub const FTP_OP_LIST_DIRECTORY: u8 = 3;

pub const FTP_OP_OPEN_FILE_RO: u8 = 4;

pub const FTP_OP_READ_FILE: u8 = 5;

pub const FTP_OP_CREATE_FILE: u8 = 6;

pub const FTP_OP_WRITE_FILE: u8 = 7;

pub const FTP_OP_REMOVE_FILE: u8 = 8;

pub const FTP_OP_CREATE_DIRECTORY: u8 = 9;

pub const FTP_OP_REMOVE_DIRECTORY: u8 = 10;

pub const FTP_OP_OPEN_FILE_WO: u8 = 11;

pub const FTP_OP_TRUNCATE_FILE: u8 = 12;

pub const FTP_OP_RENAME: u8 = 13;

/// 官方 `MAV_FTP_OPCODE_CALCFILECRC = 14`（0x0E）
pub const FTP_OP_CALC_FILE_CRC32: u8 = 14;

pub const FTP_OP_BURST_READ_FILE: u8 = 15;

pub const FTP_OP_ACK: u8 = 128;

pub const FTP_OP_NAK: u8 = 129;

/// 12 字节 MAVFTP 报文头 + 至多 239 字节数据
#[derive(Copy, Clone, PartialEq, Eq)]
pub struct FtpPacket {
    pub seq_number: u16,
    pub session: u8,
    pub opcode: u8,
    pub size: u8,
    pub req_opcode: u8,
    pub burst_complete: u8,
    pub padding: u8,
    pub offset: u32,
    pub data: [u8; MAV_FTP_MAX_DATA_LEN],
}

impl fmt::Debug for FtpPacket {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let valid = (self.size as usize).min(MAV_FTP_MAX_DATA_LEN);
        f.debug_struct("FtpPacket")
            .field("seq_number", &self.seq_number)
            .field("session", &self.session)
            .field("opcode", &self.opcode)
            .field("size", &self.size)
            .field("req_opcode", &self.req_opcode)
            .field("burst_complete", &self.burst_complete)
            .field("offset", &self.offset)
            .field("data", &&self.data[..valid])
            .finish()
    }
}

impl Default for FtpPacket {
    fn default() -> Self {
        Self::new()
    }
}

impl FtpPacket {
    pub const fn new() -> Self {
        Self {
            seq_number: 0,
            session: 0,
            opcode: FTP_OP_NONE,
            size: 0,
            req_opcode: FTP_OP_NONE,
            burst_complete: 0,
            padding: 0,
            offset: 0,
            data: [0u8; MAV_FTP_MAX_DATA_LEN],
        }
    }

    pub fn decode(raw: &[u8; MAV_FTP_PAYLOAD_LEN]) -> Self {
        let mut data = [0u8; MAV_FTP_MAX_DATA_LEN];
        data.copy_from_slice(&raw[MAV_FTP_HEADER_LEN..MAV_FTP_PAYLOAD_LEN]);
        Self {
            seq_number: u16::from_le_bytes([raw[0], raw[1]]),
            session: raw[2],
            opcode: raw[3],
            size: raw[4],
            req_opcode: raw[5],
            burst_complete: raw[6],
            padding: raw[7],
            offset: u32::from_le_bytes([raw[8], raw[9], raw[10], raw[11]]),
            data,
        }
    }

    pub fn encode(&self, out: &mut [u8; MAV_FTP_PAYLOAD_LEN]) {
        out.fill(0);
        out[0..2].copy_from_slice(&self.seq_number.to_le_bytes());
        out[2] = self.session;
        out[3] = self.opcode;
        out[4] = self.size;
        out[5] = self.req_opcode;
        out[6] = self.burst_complete;
        out[7] = self.padding;
        out[8..12].copy_from_slice(&self.offset.to_le_bytes());
        let n = (self.size as usize).min(MAV_FTP_MAX_DATA_LEN);
        out[MAV_FTP_HEADER_LEN..MAV_FTP_HEADER_LEN + n].copy_from_slice(&self.data[..n]);
    }

    /// 便捷构造：发送请求包（用于单元测试与本地客户端）
    pub fn request(seq_number: u16, session: u8, opcode: u8, offset: u32, payload: &[u8]) -> Self {
        let mut pkt = Self::new();
        pkt.seq_number = seq_number;
        pkt.session = session;
        pkt.opcode = opcode;
        pkt.offset = offset;
        let n = payload.len().min(MAV_FTP_MAX_DATA_LEN);
        pkt.size = n as u8;
        pkt.data[..n].copy_from_slice(&payload[..n]);
        pkt
    }

    /// 返回有效数据切片
    pub fn data_slice(&self) -> &[u8] {
        let n = (self.size as usize).min(MAV_FTP_MAX_DATA_LEN);
        &self.data[..n]
    }
}
