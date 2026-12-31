//! MAVFTP 只读操作：列目录、打开、读取与 CRC32。

use super::super::{
    DirEntry, FtpError, FtpPacket, MavFtpServer, VirtualFs, FTP_OP_ACK, MAV_FTP_MAX_DATA_LEN,
};
use super::{extract_path, make_nak, OpenSession};

impl<const MAX_SESSIONS: usize> MavFtpServer<MAX_SESSIONS> {
    pub(super) fn handle_list_directory<F: VirtualFs>(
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

    pub(super) fn handle_open_file_ro<F: VirtualFs>(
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
        let sid = match self.alloc_session_slot(req.session) {
            Some(idx) => idx,
            None => return make_nak(reply, FtpError::NoSessionsAvailable),
        };

        self.sessions[sid] = OpenSession {
            active: true,
            writable: false,
            handle,
            file_size,
        };

        reply.opcode = FTP_OP_ACK;
        reply.session = sid as u8;
        reply.size = 4;
        reply.data[0..4].copy_from_slice(&file_size.to_le_bytes());
        reply
    }

    pub(super) fn handle_read_file<F: VirtualFs>(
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
        if sid >= MAX_SESSIONS || !self.sessions[sid].active || self.sessions[sid].writable {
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

    pub(super) fn handle_calc_crc32<F: VirtualFs>(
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
