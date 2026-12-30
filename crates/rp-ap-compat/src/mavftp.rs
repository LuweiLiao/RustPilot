//! 纯 `no_std` MAVLink FTP (`MAVFTP`) 服务端状态机（零堆分配）。
//!
//! 严格对齐官方 MAVLink `FILE_TRANSFER_PROTOCOL` (msg 110) 子协议及 ArduPilot `GCS_FTP.cpp`：
//! - 12 字节头：`seq_number(u16), session(u8), opcode(u8), size(u8), req_opcode(u8),
//!   burst_complete(u8), padding(u8), offset(u32)` + 至多 239 字节数据
//! - `reply.seq_number = req.seq_number.wrapping_add(1)`（匹配 Mission Planner / QGC / MAVProxy）
//! - `ListDirectory (3)` 输出标准 `D<dir>\0` / `F<name>\t<size>\0` 条目格式
//! - 支持 `TerminateSession (1)`、`ResetSessions (2)`、`ListDirectory (3)`、
//!   `OpenFileRO (4)`、`ReadFile (5)`、`CalcFileCRC32 (14)`、`BurstReadFile (15)`

use core::fmt;

use crate::mavlink_ext::{
    decode_file_transfer_protocol, encode_file_transfer_protocol, FileTransferProtocol,
};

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

/// MAVLink FTP 错误码（官方 `common.xml` `MAV_FTP_ERR`）
#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum FtpError {
    None = 0,
    Fail = 1,
    FailErrno = 2,
    InvalidDataSize = 3,
    InvalidSession = 4,
    NoSessionsAvailable = 5,
    Eof = 6,
    UnknownCommand = 7,
    FileExists = 8,
    FileProtected = 9,
    FileNotFound = 10,
}

/// 虚拟目录项（零堆分配，固定 32 字节文件名缓冲）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct DirEntry {
    pub is_dir: bool,
    pub name: [u8; 32],
    pub name_len: usize,
    pub size: u32,
}

impl DirEntry {
    pub fn dir(name: &str) -> Self {
        let mut buf = [0u8; 32];
        let b = name.as_bytes();
        let n = b.len().min(buf.len());
        buf[..n].copy_from_slice(&b[..n]);
        Self {
            is_dir: true,
            name: buf,
            name_len: n,
            size: 0,
        }
    }

    pub fn file(name: &str, size: u32) -> Self {
        let mut buf = [0u8; 32];
        let b = name.as_bytes();
        let n = b.len().min(buf.len());
        buf[..n].copy_from_slice(&b[..n]);
        Self {
            is_dir: false,
            name: buf,
            name_len: n,
            size,
        }
    }

    pub fn name_bytes(&self) -> &[u8] {
        &self.name[..self.name_len]
    }
}

/// 供 MAVFTP 服务端访问的纯 `no_std` 虚拟只读文件系统契约
pub trait VirtualFs {
    /// 按 0-based `index` 枚举目录 `path` 下的条目：
    /// - `Ok(Some(entry))`: 第 `index` 条目
    /// - `Ok(None)`: 目录存在且已到达末尾（服务端回复 `NAK(EOF)`）
    /// - `Err(FtpError::FileNotFound)`: 目录不存在
    fn list_dir_entry(&self, path: &str, index: usize) -> Result<Option<DirEntry>, FtpError>;

    /// 以只读模式打开 `path`，返回 `(file_handle, file_size_bytes)`
    fn open_read(&self, path: &str) -> Result<(u16, u32), FtpError>;

    /// 从已打开文件句柄的 `offset` 字节处读取至 `dst`，返回实际读取字节数（0 表示 EOF）
    fn read_file(&self, handle: u16, offset: u32, dst: &mut [u8]) -> Result<usize, FtpError>;

    /// 计算 `path` 文件的标准 IEEE CRC32 校验值
    fn calc_crc32(&self, path: &str) -> Result<u32, FtpError>;
}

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

#[derive(Copy, Clone, Debug, Default)]
struct OpenSession {
    active: bool,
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
            s.handle = 0;
            s.file_size = 0;
        }
    }

    /// 处理一条解码后的 MAVFTP 请求并返回响应包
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

    /// 处理原始 251 字节 `FILE_TRANSFER_PROTOCOL.payload`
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

    /// 端到端单步便捷接口：解码入站 MAVLink v2 `FILE_TRANSFER_PROTOCOL` 帧并编码回包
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

    fn handle_list_directory<F: VirtualFs>(
        &self,
        fs: &F,
        req: &FtpPacket,
        mut reply: FtpPacket,
    ) -> FtpPacket {
        reply.offset = req.offset;
        let path = match extract_path(req) {
            Some(p) => p,
            None => return make_nak(reply, FtpError::InvalidDataSize),
        };

        let mut cursor: usize = 0;
        let mut entry_idx = req.offset as usize;
        let mut entry_buf = [0u8; 64];

        loop {
            match fs.list_dir_entry(path, entry_idx) {
                Ok(Some(entry)) => {
                    let formatted_len = format_dir_entry(&entry, &mut entry_buf);
                    if formatted_len == 0 || formatted_len > MAV_FTP_MAX_DATA_LEN {
                        entry_idx += 1;
                        continue;
                    }
                    if cursor + formatted_len > MAV_FTP_MAX_DATA_LEN {
                        break;
                    }
                    reply.data[cursor..cursor + formatted_len]
                        .copy_from_slice(&entry_buf[..formatted_len]);
                    cursor += formatted_len;
                    entry_idx += 1;
                }
                Ok(None) => {
                    break;
                }
                Err(err) => {
                    return make_nak(reply, err);
                }
            }
        }

        if cursor == 0 {
            return make_nak(reply, FtpError::Eof);
        }

        reply.opcode = FTP_OP_ACK;
        reply.size = cursor as u8;
        reply
    }

    fn handle_open_file_ro<F: VirtualFs>(
        &mut self,
        fs: &F,
        req: &FtpPacket,
        mut reply: FtpPacket,
    ) -> FtpPacket {
        let path = match extract_path(req) {
            Some(p) => p,
            None => return make_nak(reply, FtpError::InvalidDataSize),
        };

        let (handle, file_size) = match fs.open_read(path) {
            Ok(info) => info,
            Err(err) => return make_nak(reply, err),
        };

        // 优先尝试沿用客户端建议的 session 槽位，否则分配首个空闲槽位
        let slot = if (req.session as usize) < MAX_SESSIONS && !self.sessions[req.session as usize].active
        {
            Some(req.session as usize)
        } else {
            self.sessions.iter().position(|s| !s.active)
        };

        let sid = match slot {
            Some(idx) => idx,
            None => return make_nak(reply, FtpError::NoSessionsAvailable),
        };

        self.sessions[sid] = OpenSession {
            active: true,
            handle,
            file_size,
        };

        reply.opcode = FTP_OP_ACK;
        reply.session = sid as u8;
        reply.size = 4;
        reply.data[0..4].copy_from_slice(&file_size.to_le_bytes());
        reply
    }

    fn handle_read_file<F: VirtualFs>(
        &self,
        fs: &F,
        req: &FtpPacket,
        mut reply: FtpPacket,
        burst: bool,
    ) -> FtpPacket {
        reply.offset = req.offset;
        if burst {
            reply.burst_complete = 1;
        }
        let sid = req.session as usize;
        if sid >= MAX_SESSIONS || !self.sessions[sid].active {
            return make_nak(reply, FtpError::InvalidSession);
        }
        let session = self.sessions[sid];
        if req.offset >= session.file_size {
            return make_nak(reply, FtpError::Eof);
        }

        let want = if req.size == 0 {
            MAV_FTP_MAX_DATA_LEN
        } else {
            (req.size as usize).min(MAV_FTP_MAX_DATA_LEN)
        };
        let remaining = (session.file_size - req.offset) as usize;
        let to_read = want.min(remaining);

        match fs.read_file(session.handle, req.offset, &mut reply.data[..to_read]) {
            Ok(0) => make_nak(reply, FtpError::Eof),
            Ok(n) => {
                reply.opcode = FTP_OP_ACK;
                reply.size = n as u8;
                reply
            }
            Err(err) => make_nak(reply, err),
        }
    }

    fn handle_calc_crc32<F: VirtualFs>(
        &self,
        fs: &F,
        req: &FtpPacket,
        mut reply: FtpPacket,
    ) -> FtpPacket {
        let path = match extract_path(req) {
            Some(p) => p,
            None => return make_nak(reply, FtpError::InvalidDataSize),
        };
        match fs.calc_crc32(path) {
            Ok(crc) => {
                reply.opcode = FTP_OP_ACK;
                reply.size = 4;
                reply.data[0..4].copy_from_slice(&crc.to_le_bytes());
                reply
            }
            Err(err) => make_nak(reply, err),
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

/// 按 MAVLink FTP 规范格式化单条目录项：
/// - 目录：`D<name>\0`
/// - 文件：`F<name>\t<size>\0`
fn format_dir_entry(entry: &DirEntry, out: &mut [u8; 64]) -> usize {
    let mut pos = 0usize;
    let name = entry.name_bytes();
    if entry.is_dir {
        if 1 + name.len() + 1 > out.len() {
            return 0;
        }
        out[pos] = b'D';
        pos += 1;
        out[pos..pos + name.len()].copy_from_slice(name);
        pos += name.len();
        out[pos] = 0;
        pos += 1;
    } else {
        let mut num_buf = [0u8; 10];
        let num_str = format_u32_decimal(entry.size, &mut num_buf);
        if 1 + name.len() + 1 + num_str.len() + 1 > out.len() {
            return 0;
        }
        out[pos] = b'F';
        pos += 1;
        out[pos..pos + name.len()].copy_from_slice(name);
        pos += name.len();
        out[pos] = b'\t';
        pos += 1;
        out[pos..pos + num_str.len()].copy_from_slice(num_str);
        pos += num_str.len();
        out[pos] = 0;
        pos += 1;
    }
    pos
}

fn format_u32_decimal(mut val: u32, buf: &mut [u8; 10]) -> &[u8] {
    if val == 0 {
        buf[9] = b'0';
        return &buf[9..10];
    }
    let mut idx = 10usize;
    while val > 0 && idx > 0 {
        idx -= 1;
        buf[idx] = b'0' + (val % 10) as u8;
        val /= 10;
    }
    &buf[idx..10]
}

#[cfg(test)]
mod tests {
    use super::*;
    use rp_params::crc32_ieee;

    struct MockFs {
        log_data: [u8; 1024],
        board_txt: &'static [u8],
    }

    impl MockFs {
        fn new() -> Self {
            let mut log_data = [0u8; 1024];
            for (i, b) in log_data.iter_mut().enumerate() {
                *b = ((i * 37 + 13) & 0xFF) as u8;
            }
            log_data[0] = 0xA3;
            log_data[1] = 0x95;
            log_data[2] = 0x80;
            Self {
                log_data,
                board_txt: b"CUAV-X7Plus RustPilot\n",
            }
        }
    }

    impl VirtualFs for MockFs {
        fn list_dir_entry(&self, path: &str, index: usize) -> Result<Option<DirEntry>, FtpError> {
            match path {
                "/" => match index {
                    0 => Ok(Some(DirEntry::dir("LOGS"))),
                    1 => Ok(Some(DirEntry::dir("SYS"))),
                    _ => Ok(None),
                },
                "/LOGS" => match index {
                    0 => Ok(Some(DirEntry::file("00000001.BIN", self.log_data.len() as u32))),
                    _ => Ok(None),
                },
                "/SYS" => match index {
                    0 => Ok(Some(DirEntry::file("BOARD.TXT", self.board_txt.len() as u32))),
                    _ => Ok(None),
                },
                _ => Err(FtpError::FileNotFound),
            }
        }

        fn open_read(&self, path: &str) -> Result<(u16, u32), FtpError> {
            match path {
                "/LOGS/00000001.BIN" => Ok((1, self.log_data.len() as u32)),
                "/SYS/BOARD.TXT" => Ok((2, self.board_txt.len() as u32)),
                _ => Err(FtpError::FileNotFound),
            }
        }

        fn read_file(&self, handle: u16, offset: u32, dst: &mut [u8]) -> Result<usize, FtpError> {
            let src: &[u8] = match handle {
                1 => &self.log_data,
                2 => self.board_txt,
                _ => return Err(FtpError::InvalidSession),
            };
            let off = offset as usize;
            if off >= src.len() {
                return Ok(0);
            }
            let n = dst.len().min(src.len() - off);
            dst[..n].copy_from_slice(&src[off..off + n]);
            Ok(n)
        }

        fn calc_crc32(&self, path: &str) -> Result<u32, FtpError> {
            match path {
                "/LOGS/00000001.BIN" => Ok(crc32_ieee(&self.log_data)),
                "/SYS/BOARD.TXT" => Ok(crc32_ieee(self.board_txt)),
                _ => Err(FtpError::FileNotFound),
            }
        }
    }

    #[test]
    fn mavftp_end_to_end_list_open_read_crc_and_sessions() {
        let fs = MockFs::new();
        let mut srv: MavFtpServer<4> = MavFtpServer::new();

        // 1. ListDirectory("/")
        let r = srv.handle_packet(&fs, &FtpPacket::request(10, 0, FTP_OP_LIST_DIRECTORY, 0, b"/"));
        assert_eq!(r.opcode, FTP_OP_ACK);
        assert_eq!(r.req_opcode, FTP_OP_LIST_DIRECTORY);
        assert_eq!(r.seq_number, 11);
        assert_eq!(r.data_slice(), b"DLOGS\0DSYS\0");

        // offset=2 -> EOF
        let r = srv.handle_packet(&fs, &FtpPacket::request(11, 0, FTP_OP_LIST_DIRECTORY, 2, b"/"));
        assert_eq!(r.opcode, FTP_OP_NAK);
        assert_eq!(r.data_slice(), &[FtpError::Eof as u8]);

        // 2. ListDirectory("/LOGS")
        let r = srv.handle_packet(
            &fs,
            &FtpPacket::request(12, 0, FTP_OP_LIST_DIRECTORY, 0, b"/LOGS"),
        );
        assert_eq!(r.opcode, FTP_OP_ACK);
        assert_eq!(r.data_slice(), b"F00000001.BIN\t1024\0");

        // 不存在的目录 -> FileNotFound
        let r = srv.handle_packet(
            &fs,
            &FtpPacket::request(13, 0, FTP_OP_LIST_DIRECTORY, 0, b"/MISSING"),
        );
        assert_eq!(r.opcode, FTP_OP_NAK);
        assert_eq!(r.data_slice(), &[FtpError::FileNotFound as u8]);

        // 3. OpenFileRO("/LOGS/00000001.BIN")
        let r = srv.handle_packet(
            &fs,
            &FtpPacket::request(14, 0, FTP_OP_OPEN_FILE_RO, 0, b"/LOGS/00000001.BIN"),
        );
        assert_eq!(r.opcode, FTP_OP_ACK);
        assert_eq!(r.size, 4);
        let file_size = u32::from_le_bytes(r.data[0..4].try_into().unwrap());
        assert_eq!(file_size, 1024);
        let sid = r.session;
        assert_eq!(srv.active_session_count(), 1);

        // 4. 分块 ReadFile 直到 EOF
        let mut downloaded = [0u8; 1024];
        let mut offset = 0u32;
        let mut seq = 15u16;
        loop {
            let mut req = FtpPacket::new();
            req.seq_number = seq;
            req.session = sid;
            req.opcode = FTP_OP_READ_FILE;
            req.size = MAV_FTP_MAX_DATA_LEN as u8;
            req.offset = offset;
            let resp = srv.handle_packet(&fs, &req);
            assert_eq!(resp.seq_number, seq.wrapping_add(1));
            seq = seq.wrapping_add(1);

            if resp.opcode == FTP_OP_NAK {
                assert_eq!(resp.data[0], FtpError::Eof as u8);
                break;
            }
            assert_eq!(resp.opcode, FTP_OP_ACK);
            assert_eq!(resp.offset, offset);
            let n = resp.size as usize;
            downloaded[offset as usize..offset as usize + n].copy_from_slice(&resp.data[..n]);
            offset += n as u32;
        }
        assert_eq!(offset, 1024);
        assert_eq!(downloaded, fs.log_data);

        // 5. CalcFileCRC32 与 IEEE CRC32 完全一致
        let r = srv.handle_packet(
            &fs,
            &FtpPacket::request(seq, 0, FTP_OP_CALC_FILE_CRC32, 0, b"/LOGS/00000001.BIN"),
        );
        assert_eq!(r.opcode, FTP_OP_ACK);
        assert_eq!(r.size, 4);
        let crc = u32::from_le_bytes(r.data[0..4].try_into().unwrap());
        assert_eq!(crc, crc32_ieee(&fs.log_data));
        assert_eq!(crc, crc32_ieee(&downloaded));

        // 6. TerminateSession & InvalidSession
        let r = srv.handle_packet(
            &fs,
            &FtpPacket::request(50, sid, FTP_OP_TERMINATE_SESSION, 0, &[]),
        );
        assert_eq!(r.opcode, FTP_OP_ACK);
        assert_eq!(srv.active_session_count(), 0);

        let r = srv.handle_packet(&fs, &FtpPacket::request(51, sid, FTP_OP_READ_FILE, 0, &[]));
        assert_eq!(r.opcode, FTP_OP_NAK);
        assert_eq!(r.data[0], FtpError::InvalidSession as u8);

        // 7. ResetSessions 清理多会话
        let _ = srv.handle_packet(
            &fs,
            &FtpPacket::request(60, 0, FTP_OP_OPEN_FILE_RO, 0, b"/SYS/BOARD.TXT"),
        );
        let _ = srv.handle_packet(
            &fs,
            &FtpPacket::request(61, 1, FTP_OP_OPEN_FILE_RO, 0, b"/LOGS/00000001.BIN"),
        );
        assert_eq!(srv.active_session_count(), 2);
        let r = srv.handle_packet(&fs, &FtpPacket::request(62, 0, FTP_OP_RESET_SESSIONS, 0, &[]));
        assert_eq!(r.opcode, FTP_OP_ACK);
        assert_eq!(srv.active_session_count(), 0);
    }

    #[test]
    fn mavlink_framed_ftp_roundtrip() {
        let fs = MockFs::new();
        let mut srv: MavFtpServer<4> = MavFtpServer::new();

        let req_pkt = FtpPacket::request(1, 0, FTP_OP_LIST_DIRECTORY, 0, b"/");
        let mut req_ftp = FileTransferProtocol {
            target_network: 0,
            target_system: 1,
            target_component: 1,
            payload: [0u8; MAV_FTP_PAYLOAD_LEN],
        };
        req_pkt.encode(&mut req_ftp.payload);

        let mut rx_wire = [0u8; 280];
        let rx_n = encode_file_transfer_protocol(255, 190, 0, &req_ftp, &mut rx_wire).unwrap();

        let mut tx_wire = [0u8; 280];
        let tx_n = srv
            .handle_mavlink_frame(&fs, 1, 1, 5, &rx_wire[..rx_n], &mut tx_wire)
            .unwrap();

        let (sys, comp, resp_ftp) = decode_file_transfer_protocol(&tx_wire[..tx_n]).unwrap();
        assert_eq!(sys, 1);
        assert_eq!(comp, 1);
        assert_eq!(resp_ftp.target_system, 255);
        assert_eq!(resp_ftp.target_component, 190);
        let resp_pkt = FtpPacket::decode(&resp_ftp.payload);
        assert_eq!(resp_pkt.opcode, FTP_OP_ACK);
        assert_eq!(resp_pkt.seq_number, 2);
        assert_eq!(resp_pkt.data_slice(), b"DLOGS\0DSYS\0");
    }

    #[test]
    fn burst_read_file_returns_chunk_with_burst_complete_and_eof() {
        let fs = MockFs::new();
        let mut srv: MavFtpServer<4> = MavFtpServer::new();
        let open = srv.handle_packet(
            &fs,
            &FtpPacket::request(1, 0, FTP_OP_OPEN_FILE_RO, 0, b"/SYS/BOARD.TXT"),
        );
        assert_eq!(open.opcode, FTP_OP_ACK);
        let sid = open.session;

        let mut req = FtpPacket::new();
        req.seq_number = 2;
        req.session = sid;
        req.opcode = FTP_OP_BURST_READ_FILE;
        req.size = MAV_FTP_MAX_DATA_LEN as u8;
        req.offset = 0;
        let resp = srv.handle_packet(&fs, &req);
        assert_eq!(resp.opcode, FTP_OP_ACK);
        assert_eq!(resp.burst_complete, 1);
        assert_eq!(resp.data_slice(), fs.board_txt);

        // 读取超界偏移返回 EOF 且 burst_complete = 1
        req.seq_number = 3;
        req.offset = fs.board_txt.len() as u32;
        let eof = srv.handle_packet(&fs, &req);
        assert_eq!(eof.opcode, FTP_OP_NAK);
        assert_eq!(eof.burst_complete, 1);
        assert_eq!(eof.data[0], FtpError::Eof as u8);
    }
}
