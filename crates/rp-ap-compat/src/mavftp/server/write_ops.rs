//! MAVFTP 写操作：创建、写入、删除与截断。

use super::super::{FtpError, FtpPacket, MavFtpServer, VirtualFs, FTP_OP_ACK};
use super::{extract_path, make_nak, OpenSession};

impl<const MAX_SESSIONS: usize> MavFtpServer<MAX_SESSIONS> {
    pub(super) fn handle_open_file_wo<F: VirtualFs>(
        &mut self,
        fs: &mut F,
        req: &FtpPacket,
        mut reply: FtpPacket,
        create: bool,
    ) -> FtpPacket {
        let path = match extract_path(req) {
            Some(p) => p,
            None => return make_nak(reply, FtpError::InvalidDataSize),
        };

        let sid = match self.alloc_session_slot(req.session) {
            Some(idx) => idx,
            None => return make_nak(reply, FtpError::NoSessionsAvailable),
        };

        let handle = match if create {
            fs.create_file(path)
        } else {
            fs.open_write(path)
        } {
            Ok(h) => h,
            Err(err) => return make_nak(reply, err),
        };

        self.sessions[sid] = OpenSession {
            active: true,
            writable: true,
            handle,
            file_size: 0,
        };

        reply.opcode = FTP_OP_ACK;
        reply.session = sid as u8;
        reply.size = 0;
        reply
    }

    pub(super) fn handle_write_file<F: VirtualFs>(
        &mut self,
        fs: &mut F,
        req: &FtpPacket,
        mut reply: FtpPacket,
    ) -> FtpPacket {
        reply.offset = req.offset;
        let sid = req.session as usize;
        if sid >= MAX_SESSIONS || !self.sessions[sid].active {
            return make_nak(reply, FtpError::InvalidSession);
        }
        if !self.sessions[sid].writable {
            return make_nak(reply, FtpError::FileProtected);
        }
        let handle = self.sessions[sid].handle;
        let data = req.data_slice();
        match fs.write_file(handle, req.offset, data) {
            Ok(written) => {
                let end = req.offset.saturating_add(written as u32);
                if end > self.sessions[sid].file_size {
                    self.sessions[sid].file_size = end;
                }
                reply.opcode = FTP_OP_ACK;
                reply.size = 0;
                reply
            }
            Err(err) => make_nak(reply, err),
        }
    }

    pub(super) fn handle_remove_file<F: VirtualFs>(
        &self,
        fs: &mut F,
        req: &FtpPacket,
        mut reply: FtpPacket,
    ) -> FtpPacket {
        let path = match extract_path(req) {
            Some(p) => p,
            None => return make_nak(reply, FtpError::InvalidDataSize),
        };
        match fs.remove_file(path) {
            Ok(()) => {
                reply.opcode = FTP_OP_ACK;
                reply.size = 0;
                reply
            }
            Err(err) => make_nak(reply, err),
        }
    }

    pub(super) fn handle_truncate_file<F: VirtualFs>(
        &self,
        fs: &mut F,
        req: &FtpPacket,
        mut reply: FtpPacket,
    ) -> FtpPacket {
        reply.offset = req.offset;
        let path = match extract_path(req) {
            Some(p) => p,
            None => return make_nak(reply, FtpError::InvalidDataSize),
        };
        match fs.truncate_file(path, req.offset) {
            Ok(()) => {
                reply.opcode = FTP_OP_ACK;
                reply.size = 0;
                reply
            }
            Err(err) => make_nak(reply, err),
        }
    }
}
