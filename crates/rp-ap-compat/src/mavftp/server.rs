//! MAVFTP 服务端：会话表与请求分发。

mod read_ops;
mod write_ops;

use super::{
    FtpError, FtpPacket, VirtualFs, FTP_OP_ACK, FTP_OP_BURST_READ_FILE, FTP_OP_CALC_FILE_CRC32,
    FTP_OP_CREATE_DIRECTORY, FTP_OP_CREATE_FILE, FTP_OP_LIST_DIRECTORY, FTP_OP_NAK, FTP_OP_NONE,
    FTP_OP_OPEN_FILE_RO, FTP_OP_OPEN_FILE_WO, FTP_OP_READ_FILE, FTP_OP_REMOVE_DIRECTORY,
    FTP_OP_REMOVE_FILE, FTP_OP_RENAME, FTP_OP_RESET_SESSIONS, FTP_OP_TERMINATE_SESSION,
    FTP_OP_TRUNCATE_FILE, FTP_OP_WRITE_FILE, MAV_FTP_MAX_DATA_LEN, MAV_FTP_PAYLOAD_LEN,
};
use crate::mavlink_ext::{
    decode_file_transfer_protocol, encode_file_transfer_protocol, FileTransferProtocol,
};

#[derive(Copy, Clone, Debug, Default)]
struct OpenSession {
    active: bool,
    writable: bool,
    handle: u16,
    file_size: u32,
}

/// 纯 `no_std` MAVLink FTP 服务端状态机
#[derive(Clone, Debug)]
pub struct MavFtpServer<const MAX_SESSIONS: usize = 4> {
    sessions: [OpenSession; MAX_SESSIONS],
}

impl<const MAX_SESSIONS: usize> Default for MavFtpServer<MAX_SESSIONS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_SESSIONS: usize> MavFtpServer<MAX_SESSIONS> {
    pub const fn new() -> Self {
        Self {
            sessions: [OpenSession {
                active: false,
                writable: false,
                handle: 0,
                file_size: 0,
            }; MAX_SESSIONS],
        }
    }

    /// 当前打开的活动会话数量
    pub fn active_session_count(&self) -> usize {
        self.sessions.iter().filter(|s| s.active).count()
    }

    /// 关闭全部会话
    pub fn reset_sessions(&mut self) {
        for s in &mut self.sessions {
            s.active = false;
            s.writable = false;
            s.handle = 0;
            s.file_size = 0;
        }
    }

    /// 处理一条解码后的 MAVFTP 请求并返回响应包（只读模式，向后兼容）
    pub fn handle_packet<F: VirtualFs>(&mut self, fs: &F, req: &FtpPacket) -> FtpPacket {
        let mut reply = FtpPacket::new();
        reply.seq_number = req.seq_number.wrapping_add(1);
        reply.session = req.session;
        reply.req_opcode = req.opcode;

        if (req.size as usize) > MAV_FTP_MAX_DATA_LEN {
            return make_nak(reply, FtpError::InvalidDataSize);
        }

        match req.opcode {
            FTP_OP_NONE => {
                reply.opcode = FTP_OP_ACK;
                reply
            }
            FTP_OP_RESET_SESSIONS => {
                self.reset_sessions();
                reply.opcode = FTP_OP_ACK;
                reply
            }
            FTP_OP_TERMINATE_SESSION => {
                let idx = req.session as usize;
                if idx < MAX_SESSIONS {
                    self.sessions[idx].active = false;
                    self.sessions[idx].writable = false;
                    self.sessions[idx].handle = 0;
                    self.sessions[idx].file_size = 0;
                }
                reply.opcode = FTP_OP_ACK;
                reply
            }
            FTP_OP_LIST_DIRECTORY => self.handle_list_directory(fs, req, reply),
            FTP_OP_OPEN_FILE_RO => self.handle_open_file_ro(fs, req, reply),
            FTP_OP_READ_FILE => self.handle_read_file(fs, req, reply, false),
            FTP_OP_BURST_READ_FILE => self.handle_read_file(fs, req, reply, true),
            FTP_OP_CALC_FILE_CRC32 => self.handle_calc_crc32(fs, req, reply),
            FTP_OP_CREATE_FILE
            | FTP_OP_WRITE_FILE
            | FTP_OP_REMOVE_FILE
            | FTP_OP_CREATE_DIRECTORY
            | FTP_OP_REMOVE_DIRECTORY
            | FTP_OP_OPEN_FILE_WO
            | FTP_OP_TRUNCATE_FILE
            | FTP_OP_RENAME => make_nak(reply, FtpError::FileProtected),
            _ => make_nak(reply, FtpError::UnknownCommand),
        }
    }

    /// 处理一条解码后的 MAVFTP 请求并返回响应包（支持全部读写操作码）
    pub fn handle_packet_mut<F: VirtualFs>(&mut self, fs: &mut F, req: &FtpPacket) -> FtpPacket {
        let mut reply = FtpPacket::new();
        reply.seq_number = req.seq_number.wrapping_add(1);
        reply.session = req.session;
        reply.req_opcode = req.opcode;

        if (req.size as usize) > MAV_FTP_MAX_DATA_LEN {
            return make_nak(reply, FtpError::InvalidDataSize);
        }

        match req.opcode {
            FTP_OP_NONE => {
                reply.opcode = FTP_OP_ACK;
                reply
            }
            FTP_OP_RESET_SESSIONS => {
                let mut first_err: Option<FtpError> = None;
                for s in &mut self.sessions {
                    let prev = *s;
                    s.active = false;
                    s.writable = false;
                    s.handle = 0;
                    s.file_size = 0;
                    if prev.active && prev.writable {
                        if let Err(err) = fs.finish_write(prev.handle) {
                            if first_err.is_none() {
                                first_err = Some(err);
                            }
                        }
                    }
                }
                match first_err {
                    Some(err) => make_nak(reply, err),
                    None => {
                        reply.opcode = FTP_OP_ACK;
                        reply
                    }
                }
            }
            FTP_OP_TERMINATE_SESSION => {
                let idx = req.session as usize;
                if idx < MAX_SESSIONS {
                    let prev = self.sessions[idx];
                    self.sessions[idx] = OpenSession {
                        active: false,
                        writable: false,
                        handle: 0,
                        file_size: 0,
                    };
                    if prev.active && prev.writable {
                        if let Err(err) = fs.finish_write(prev.handle) {
                            return make_nak(reply, err);
                        }
                    }
                }
                reply.opcode = FTP_OP_ACK;
                reply
            }
            FTP_OP_LIST_DIRECTORY => self.handle_list_directory(fs, req, reply),
            FTP_OP_OPEN_FILE_RO => self.handle_open_file_ro(fs, req, reply),
            FTP_OP_READ_FILE => self.handle_read_file(fs, req, reply, false),
            FTP_OP_BURST_READ_FILE => self.handle_read_file(fs, req, reply, true),
            FTP_OP_CALC_FILE_CRC32 => self.handle_calc_crc32(fs, req, reply),
            FTP_OP_CREATE_FILE => self.handle_open_file_wo(fs, req, reply, true),
            FTP_OP_OPEN_FILE_WO => self.handle_open_file_wo(fs, req, reply, false),
            FTP_OP_WRITE_FILE => self.handle_write_file(fs, req, reply),
            FTP_OP_REMOVE_FILE => self.handle_remove_file(fs, req, reply),
            FTP_OP_TRUNCATE_FILE => self.handle_truncate_file(fs, req, reply),
            FTP_OP_CREATE_DIRECTORY | FTP_OP_REMOVE_DIRECTORY | FTP_OP_RENAME => {
                make_nak(reply, FtpError::FileProtected)
            }
            _ => make_nak(reply, FtpError::UnknownCommand),
        }
    }

    /// 处理原始 251 字节 `FILE_TRANSFER_PROTOCOL.payload`（只读模式）
    pub fn handle_raw_payload<F: VirtualFs>(
        &mut self,
        fs: &F,
        req_payload: &[u8; MAV_FTP_PAYLOAD_LEN],
        resp_payload: &mut [u8; MAV_FTP_PAYLOAD_LEN],
    ) {
        let req = FtpPacket::decode(req_payload);
        let resp = self.handle_packet(fs, &req);
        resp.encode(resp_payload);
    }

    /// 处理原始 251 字节 `FILE_TRANSFER_PROTOCOL.payload`（读写模式）
    pub fn handle_raw_payload_mut<F: VirtualFs>(
        &mut self,
        fs: &mut F,
        req_payload: &[u8; MAV_FTP_PAYLOAD_LEN],
        resp_payload: &mut [u8; MAV_FTP_PAYLOAD_LEN],
    ) {
        let req = FtpPacket::decode(req_payload);
        let resp = self.handle_packet_mut(fs, &req);
        resp.encode(resp_payload);
    }

    /// 端到端单步便捷接口：解码入站 MAVLink v2 `FILE_TRANSFER_PROTOCOL` 帧并编码回包（只读模式）
    pub fn handle_mavlink_frame<F: VirtualFs>(
        &mut self,
        fs: &F,
        my_sys_id: u8,
        my_comp_id: u8,
        mav_seq: u8,
        rx_frame: &[u8],
        tx_out: &mut [u8],
    ) -> Option<usize> {
        let (src_sys, src_comp, rx_ftp) = decode_file_transfer_protocol(rx_frame)?;
        let mut resp_ftp = FileTransferProtocol {
            target_network: rx_ftp.target_network,
            target_system: src_sys,
            target_component: src_comp,
            payload: [0u8; MAV_FTP_PAYLOAD_LEN],
        };
        self.handle_raw_payload(fs, &rx_ftp.payload, &mut resp_ftp.payload);
        encode_file_transfer_protocol(my_sys_id, my_comp_id, mav_seq, &resp_ftp, tx_out)
    }

    /// 端到端单步便捷接口：解码入站 MAVLink v2 `FILE_TRANSFER_PROTOCOL` 帧并编码回包（读写模式）
    pub fn handle_mavlink_frame_mut<F: VirtualFs>(
        &mut self,
        fs: &mut F,
        my_sys_id: u8,
        my_comp_id: u8,
        mav_seq: u8,
        rx_frame: &[u8],
        tx_out: &mut [u8],
    ) -> Option<usize> {
        let (src_sys, src_comp, rx_ftp) = decode_file_transfer_protocol(rx_frame)?;
        let mut resp_ftp = FileTransferProtocol {
            target_network: rx_ftp.target_network,
            target_system: src_sys,
            target_component: src_comp,
            payload: [0u8; MAV_FTP_PAYLOAD_LEN],
        };
        self.handle_raw_payload_mut(fs, &rx_ftp.payload, &mut resp_ftp.payload);
        encode_file_transfer_protocol(my_sys_id, my_comp_id, mav_seq, &resp_ftp, tx_out)
    }

    fn alloc_session_slot(&self, preferred: u8) -> Option<usize> {
        if (preferred as usize) < MAX_SESSIONS && !self.sessions[preferred as usize].active {
            Some(preferred as usize)
        } else {
            self.sessions.iter().position(|s| !s.active)
        }
    }
}

fn make_nak(mut reply: FtpPacket, err: FtpError) -> FtpPacket {
    reply.opcode = FTP_OP_NAK;
    reply.size = 1;
    reply.data.fill(0);
    reply.data[0] = err as u8;
    reply
}

fn extract_path(req: &FtpPacket) -> Option<&str> {
    if req.size == 0 {
        return None;
    }
    let raw = &req.data[..(req.size as usize).min(MAV_FTP_MAX_DATA_LEN)];
    let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
    if end == 0 {
        return None;
    }
    let s = core::str::from_utf8(&raw[..end]).ok()?;
    let trimmed = if s.len() > 1 {
        s.trim_end_matches('/')
    } else {
        s
    };
    Some(if trimmed.is_empty() { "/" } else { trimmed })
}
