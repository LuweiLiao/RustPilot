//! MAVFTP 只读操作与 MAVLink 封装往返测试。

mod write_ops;

use super::{
    DirEntry, FtpError, FtpPacket, MavFtpServer, VirtualFs, FTP_OP_ACK, FTP_OP_BURST_READ_FILE,
    FTP_OP_CALC_FILE_CRC32, FTP_OP_LIST_DIRECTORY, FTP_OP_NAK, FTP_OP_OPEN_FILE_RO,
    FTP_OP_READ_FILE, FTP_OP_RESET_SESSIONS, FTP_OP_TERMINATE_SESSION, MAV_FTP_MAX_DATA_LEN,
    MAV_FTP_PAYLOAD_LEN,
};
use crate::mavlink_ext::{
    decode_file_transfer_protocol, encode_file_transfer_protocol, FileTransferProtocol,
};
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
                0 => Ok(Some(DirEntry::file(
                    "00000001.BIN",
                    self.log_data.len() as u32,
                ))),
                _ => Ok(None),
            },
            "/SYS" => match index {
                0 => Ok(Some(DirEntry::file(
                    "BOARD.TXT",
                    self.board_txt.len() as u32,
                ))),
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
    let r = srv.handle_packet(
        &fs,
        &FtpPacket::request(10, 0, FTP_OP_LIST_DIRECTORY, 0, b"/"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert_eq!(r.req_opcode, FTP_OP_LIST_DIRECTORY);
    assert_eq!(r.seq_number, 11);
    assert_eq!(r.data_slice(), b"DLOGS\0DSYS\0");

    // offset=2 -> EOF
    let r = srv.handle_packet(
        &fs,
        &FtpPacket::request(11, 0, FTP_OP_LIST_DIRECTORY, 2, b"/"),
    );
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
    let r = srv.handle_packet(
        &fs,
        &FtpPacket::request(62, 0, FTP_OP_RESET_SESSIONS, 0, &[]),
    );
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
