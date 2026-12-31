//! MAVFTP 写操作与会话复位测试。

use super::super::{
    DirEntry, FtpError, FtpPacket, MavFtpServer, VirtualFs, FTP_OP_ACK, FTP_OP_CREATE_FILE,
    FTP_OP_NAK, FTP_OP_OPEN_FILE_WO, FTP_OP_READ_FILE, FTP_OP_REMOVE_FILE, FTP_OP_RESET_SESSIONS,
    FTP_OP_TERMINATE_SESSION, FTP_OP_TRUNCATE_FILE, FTP_OP_WRITE_FILE, MAV_FTP_PAYLOAD_LEN,
};
use super::MockFs;
use crate::mavlink_ext::{
    decode_file_transfer_protocol, encode_file_transfer_protocol, FileTransferProtocol,
};
use rp_params::crc32_ieee;

struct MockWritableFs {
    buf: [u8; 512],
    len: usize,
    write_len: usize,
    commits: u32,
    exists: bool,
}

impl MockWritableFs {
    fn new() -> Self {
        Self {
            buf: [0u8; 512],
            len: 0,
            write_len: 0,
            commits: 0,
            exists: false,
        }
    }
}

impl VirtualFs for MockWritableFs {
    fn list_dir_entry(&self, path: &str, index: usize) -> Result<Option<DirEntry>, FtpError> {
        match path {
            "/" => match index {
                0 => Ok(Some(DirEntry::dir("SCRIPTS"))),
                _ => Ok(None),
            },
            "/SCRIPTS" => match index {
                0 if self.exists => Ok(Some(DirEntry::file("MAIN.WASM", self.len as u32))),
                _ => Ok(None),
            },
            _ => Err(FtpError::FileNotFound),
        }
    }

    fn open_read(&self, path: &str) -> Result<(u16, u32), FtpError> {
        if path == "/SCRIPTS/MAIN.WASM" && self.exists {
            Ok((10, self.len as u32))
        } else {
            Err(FtpError::FileNotFound)
        }
    }

    fn read_file(&self, handle: u16, offset: u32, dst: &mut [u8]) -> Result<usize, FtpError> {
        if handle != 10 || !self.exists {
            return Err(FtpError::InvalidSession);
        }
        let off = offset as usize;
        if off >= self.len {
            return Ok(0);
        }
        let n = dst.len().min(self.len - off);
        dst[..n].copy_from_slice(&self.buf[off..off + n]);
        Ok(n)
    }

    fn calc_crc32(&self, path: &str) -> Result<u32, FtpError> {
        if path == "/SCRIPTS/MAIN.WASM" && self.exists {
            Ok(crc32_ieee(&self.buf[..self.len]))
        } else {
            Err(FtpError::FileNotFound)
        }
    }

    fn create_file(&mut self, path: &str) -> Result<u16, FtpError> {
        if path == "/SCRIPTS/MAIN.WASM" {
            self.buf.fill(0);
            self.write_len = 0;
            Ok(10)
        } else {
            Err(FtpError::FileProtected)
        }
    }

    fn write_file(&mut self, handle: u16, offset: u32, data: &[u8]) -> Result<usize, FtpError> {
        if handle != 10 {
            return Err(FtpError::InvalidSession);
        }
        let off = offset as usize;
        let end = off
            .checked_add(data.len())
            .ok_or(FtpError::InvalidDataSize)?;
        if end > self.buf.len() {
            return Err(FtpError::InvalidDataSize);
        }
        self.buf[off..end].copy_from_slice(data);
        self.write_len = self.write_len.max(end);
        Ok(data.len())
    }

    fn remove_file(&mut self, path: &str) -> Result<(), FtpError> {
        if path == "/SCRIPTS/MAIN.WASM" && self.exists {
            self.buf.fill(0);
            self.len = 0;
            self.write_len = 0;
            self.exists = false;
            Ok(())
        } else {
            Err(FtpError::FileNotFound)
        }
    }

    fn truncate_file(&mut self, path: &str, length: u32) -> Result<(), FtpError> {
        if path != "/SCRIPTS/MAIN.WASM" || !self.exists {
            return Err(FtpError::FileNotFound);
        }
        let new_len = length as usize;
        if new_len > self.buf.len() {
            return Err(FtpError::InvalidDataSize);
        }
        self.len = new_len;
        self.write_len = new_len;
        Ok(())
    }

    fn finish_write(&mut self, handle: u16) -> Result<(), FtpError> {
        if handle != 10 {
            return Err(FtpError::InvalidSession);
        }
        self.len = self.write_len;
        self.exists = true;
        self.commits += 1;
        Ok(())
    }
}

#[test]
fn mavftp_write_create_truncate_remove_and_reset_commit() {
    let mut fs = MockWritableFs::new();
    let mut srv: MavFtpServer<4> = MavFtpServer::new();

    // 1. CreateFile -> multi-chunk WriteFile -> TerminateSession
    let r = srv.handle_packet_mut(
        &mut fs,
        &FtpPacket::request(1, 0, FTP_OP_CREATE_FILE, 0, b"/SCRIPTS/MAIN.WASM"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    let sid = r.session;
    assert_eq!(srv.active_session_count(), 1);

    let chunk1 = [0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00];
    let chunk2 = [0xAA; 200];
    let r = srv.handle_packet_mut(
        &mut fs,
        &FtpPacket::request(2, sid, FTP_OP_WRITE_FILE, 0, &chunk1),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    let r = srv.handle_packet_mut(
        &mut fs,
        &FtpPacket::request(3, sid, FTP_OP_WRITE_FILE, chunk1.len() as u32, &chunk2),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert_eq!(fs.commits, 0);

    // ReadFile on write session is rejected
    let r = srv.handle_packet_mut(
        &mut fs,
        &FtpPacket::request(4, sid, FTP_OP_READ_FILE, 0, &[]),
    );
    assert_eq!(r.opcode, FTP_OP_NAK);
    assert_eq!(r.data[0], FtpError::InvalidSession as u8);

    // TerminateSession triggers finish_write
    let r = srv.handle_packet_mut(
        &mut fs,
        &FtpPacket::request(5, sid, FTP_OP_TERMINATE_SESSION, 0, &[]),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert_eq!(fs.commits, 1);
    assert_eq!(fs.len, 208);

    // 2. TruncateFile shrinks file to 16 bytes
    let r = srv.handle_packet_mut(
        &mut fs,
        &FtpPacket::request(6, 0, FTP_OP_TRUNCATE_FILE, 16, b"/SCRIPTS/MAIN.WASM"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert_eq!(fs.len, 16);

    // 3. OpenFileWO + WriteFile + ResetSessions also commits
    let r = srv.handle_packet_mut(
        &mut fs,
        &FtpPacket::request(7, 0, FTP_OP_OPEN_FILE_WO, 0, b"/SCRIPTS/MAIN.WASM"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    let sid2 = r.session;
    let r = srv.handle_packet_mut(
        &mut fs,
        &FtpPacket::request(8, sid2, FTP_OP_WRITE_FILE, 0, b"WASM_V2"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    let r = srv.handle_packet_mut(
        &mut fs,
        &FtpPacket::request(9, 0, FTP_OP_RESET_SESSIONS, 0, &[]),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert_eq!(fs.commits, 2);
    assert_eq!(&fs.buf[..fs.len], b"WASM_V2");

    // 4. RemoveFile via MAVLink v2 framed path
    let req_pkt = FtpPacket::request(10, 0, FTP_OP_REMOVE_FILE, 0, b"/SCRIPTS/MAIN.WASM");
    let mut req_ftp = FileTransferProtocol {
        target_network: 0,
        target_system: 1,
        target_component: 1,
        payload: [0u8; MAV_FTP_PAYLOAD_LEN],
    };
    req_pkt.encode(&mut req_ftp.payload);
    let mut rx_wire = [0u8; 280];
    let rx_n = encode_file_transfer_protocol(255, 190, 1, &req_ftp, &mut rx_wire).unwrap();
    let mut tx_wire = [0u8; 280];
    let tx_n = srv
        .handle_mavlink_frame_mut(&mut fs, 1, 1, 2, &rx_wire[..rx_n], &mut tx_wire)
        .unwrap();
    let (_, _, resp_ftp) = decode_file_transfer_protocol(&tx_wire[..tx_n]).unwrap();
    let resp_pkt = FtpPacket::decode(&resp_ftp.payload);
    assert_eq!(resp_pkt.opcode, FTP_OP_ACK);
    assert!(!fs.exists);

    // 5. Default read-only MockFs rejects write opcodes cleanly with FileProtected
    let mut ro_fs = MockFs::new();
    let r = srv.handle_packet_mut(
        &mut ro_fs,
        &FtpPacket::request(11, 0, FTP_OP_CREATE_FILE, 0, b"/LOGS/NEW.BIN"),
    );
    assert_eq!(r.opcode, FTP_OP_NAK);
    assert_eq!(r.data[0], FtpError::FileProtected as u8);
}
