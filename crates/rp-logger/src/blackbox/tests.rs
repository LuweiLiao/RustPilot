//! 单一职责：黑匣子存储与 MAVFTP 视图单元测试。

use super::*;
use rp_ap_compat::dataflash::{DF_HEAD1, DF_HEAD2, DF_MSG_FMT};
use rp_ap_compat::dataflash::{DF_LEN_FMT, DF_LEN_IMU, DF_LEN_MSG, DF_LEN_PARM, DF_STANDARD_FMTS};
use rp_ap_compat::mavftp::{FtpError, VirtualFs};
use rp_ap_compat::mavftp::{
    FtpPacket, MavFtpServer, FTP_OP_ACK, FTP_OP_CALC_FILE_CRC32, FTP_OP_CREATE_FILE,
    FTP_OP_LIST_DIRECTORY, FTP_OP_NAK, FTP_OP_OPEN_FILE_RO, FTP_OP_READ_FILE, FTP_OP_REMOVE_FILE,
    FTP_OP_TERMINATE_SESSION, FTP_OP_TRUNCATE_FILE, FTP_OP_WRITE_FILE, MAV_FTP_MAX_DATA_LEN,
};
use rp_params::{crc32_ieee, CoreParams};

#[test]
fn blackbox_logs_drains_512b_blocks_and_downloads_via_mavftp() {
    let mut bb: BlackboxStore<16384> = BlackboxStore::new();
    bb.set_board_info("CUAV-X7Plus | STM32H743 @ 480MHz | SD=RamOnly\n");
    bb.write_boot_header(&CoreParams::default(), "RustPilot: Boot Ready");

    // 写入多类传感器与控制记录（含新增 GPS/MODE/EV/VIBE/XKF1），并模拟异步任务按 512B 扇区边写边刷
    let mut drained = [0u8; 16384];
    let mut drained_len = 0usize;
    let mut sector = [0u8; 512];
    while bb.drain_block_512(&mut sector) {
        drained[drained_len..drained_len + 512].copy_from_slice(&sector);
        drained_len += 512;
    }

    let pwm = [1500u16; 16];
    for i in 0..8u64 {
        let t = (i + 1) * 20_000;
        assert!(bb.log_imu(t, [0.01, -0.02, 0.03], [0.0, 0.0, -9.80665], 0));
        assert!(bb.log_baro(t, 12.3, 101_280.0, 2750));
        assert!(bb.log_mag(t, [210, -40, 425]));
        assert!(bb.log_att(t, 0.0, 0.5, 0.0, -0.4, 0.0, 12.0));
        assert!(bb.log_rcou(t, &pwm));
        assert!(bb.log_gps(
            t,
            3,
            14,
            3,
            0.9,
            312_304_160,
            1_214_737_010,
            25_000,
            3.2,
            -0.1
        ));
        assert!(bb.log_mode(t, 5, 1));
        assert!(bb.log_ev(t, 10));
        assert!(bb.log_vibe(t, [3.1, 2.8, 5.4], 0));
        assert!(bb.log_xkf1(t, [0.5, -0.4, 12.0], [1.2, -0.3, 0.05]));
        while bb.drain_block_512(&mut sector) {
            drained[drained_len..drained_len + 512].copy_from_slice(&sector);
            drained_len += 512;
        }
    }
    assert!(bb.ram_used_bytes() > 2500);
    assert_eq!(bb.ram_dropped_bytes(), 0);
    assert_eq!(bb.sd_dropped_bytes(), 0);

    // 1. 验证 512B 扇区连续刷出，首块字节与 RAM 视图完全一致且以 0xA3 0x95 0x80 开头
    assert!(drained_len >= 2048);
    assert_eq!(&drained[0..3], &[DF_HEAD1, DF_HEAD2, DF_MSG_FMT]);
    assert_eq!(&drained[..drained_len], &bb.ram_bytes()[..drained_len]);
    // 剩余不足 512B 的字节仍留在暂存环
    assert!(bb.sd_pending_bytes() < 512);
    assert!(!bb.drain_block_512(&mut sector));

    // 2. 通过 MavFtpServer 端到端浏览并下载完整 /LOGS/00000001.BIN
    let mut ftp: MavFtpServer<4> = MavFtpServer::new();

    let r = ftp.handle_packet(
        &bb,
        &FtpPacket::request(1, 0, FTP_OP_LIST_DIRECTORY, 0, b"/"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert_eq!(r.data_slice(), b"DLOGS\0DSYS\0DAPM\0DSCRIPTS\0");

    let r = ftp.handle_packet(
        &bb,
        &FtpPacket::request(2, 0, FTP_OP_LIST_DIRECTORY, 0, b"/LOGS"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert!(r.data_slice().starts_with(b"F00000001.BIN\t"));

    let r = ftp.handle_packet(
        &bb,
        &FtpPacket::request(3, 0, FTP_OP_OPEN_FILE_RO, 0, b"/LOGS/00000001.BIN"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    let sid = r.session;
    let expected_size = u32::from_le_bytes(r.data[0..4].try_into().unwrap()) as usize;
    assert_eq!(expected_size, bb.ram_used_bytes());

    let mut downloaded = [0u8; 16384];
    let mut offset = 0usize;
    let mut seq = 4u16;
    loop {
        let mut req = FtpPacket::new();
        req.seq_number = seq;
        req.session = sid;
        req.opcode = FTP_OP_READ_FILE;
        req.size = MAV_FTP_MAX_DATA_LEN as u8;
        req.offset = offset as u32;
        let resp = ftp.handle_packet(&bb, &req);
        seq = seq.wrapping_add(1);
        if resp.opcode == FTP_OP_NAK {
            assert_eq!(resp.data[0], FtpError::Eof as u8);
            break;
        }
        assert_eq!(resp.opcode, FTP_OP_ACK);
        let n = resp.size as usize;
        downloaded[offset..offset + n].copy_from_slice(&resp.data[..n]);
        offset += n;
    }
    assert_eq!(offset, expected_size);
    assert_eq!(&downloaded[0..3], &[0xA3, 0x95, 0x80]);
    assert_eq!(&downloaded[..offset], bb.ram_bytes());

    // 3. 校验下载文件的 IEEE CRC32 与 CalcFileCRC32 一致
    let r = ftp.handle_packet(
        &bb,
        &FtpPacket::request(seq, 0, FTP_OP_CALC_FILE_CRC32, 0, b"/LOGS/00000001.BIN"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    let remote_crc = u32::from_le_bytes(r.data[0..4].try_into().unwrap());
    assert_eq!(remote_crc, crc32_ieee(&downloaded[..offset]));

    // 4. 按 DataFlash FMT 表逐帧遍历整个下载的 .bin，验证所有 13 种帧头与长度零错位
    let mut lengths = [0usize; 256];
    let mut counts = [0usize; 256];
    let mut pos = 0usize;
    let mut frame_count = 0usize;
    while pos < offset {
        assert_eq!(downloaded[pos], DF_HEAD1, "bad magic1 at offset {pos}");
        assert_eq!(downloaded[pos + 1], DF_HEAD2, "bad magic2 at offset {pos}");
        let msg_type = downloaded[pos + 2];
        counts[msg_type as usize] += 1;
        if msg_type == DF_MSG_FMT {
            let decl_type = downloaded[pos + 3] as usize;
            let decl_len = downloaded[pos + 4] as usize;
            lengths[decl_type] = decl_len;
            pos += DF_LEN_FMT;
        } else {
            let len = lengths[msg_type as usize];
            assert!(len >= 3, "unknown msg_type {msg_type:#x} at offset {pos}");
            pos += len;
        }
        frame_count += 1;
    }
    assert_eq!(pos, offset);
    assert!(frame_count > 100);
    assert_eq!(counts[DF_MSG_FMT as usize], DF_STANDARD_FMTS.len());
    for spec in DF_STANDARD_FMTS {
        assert!(
            counts[spec.msg_type as usize] > 0,
            "expected at least one {} record in downloaded .bin",
            spec.name
        );
    }

    // 5. 关闭会话并验证 /SYS/BOARD.TXT 可读
    let r = ftp.handle_packet(
        &bb,
        &FtpPacket::request(seq + 1, sid, FTP_OP_TERMINATE_SESSION, 0, &[]),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);

    let r = ftp.handle_packet(
        &bb,
        &FtpPacket::request(seq + 2, 0, FTP_OP_OPEN_FILE_RO, 0, b"/SYS/BOARD.TXT"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    let bsid = r.session;
    let bsize = u32::from_le_bytes(r.data[0..4].try_into().unwrap()) as usize;
    let mut req = FtpPacket::new();
    req.seq_number = seq + 3;
    req.session = bsid;
    req.opcode = FTP_OP_READ_FILE;
    req.size = MAV_FTP_MAX_DATA_LEN as u8;
    let r = ftp.handle_packet(&bb, &req);
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert_eq!(r.size as usize, bsize);
    assert_eq!(
        r.data_slice(),
        b"CUAV-X7Plus | STM32H743 @ 480MHz | SD=RamOnly\n"
    );
}

#[test]
fn ram_view_stops_cleanly_at_record_boundary_when_full() {
    const CAP: usize = 16384;
    let mut bb: BlackboxStore<CAP> = BlackboxStore::new();
    bb.write_boot_header(&CoreParams::default(), "Boot");
    // 开机头占 13*89 + param_count*31 + 75 字节
    let boot_len =
        DF_STANDARD_FMTS.len() * DF_LEN_FMT + CoreParams::param_count() * DF_LEN_PARM + DF_LEN_MSG;
    assert!(boot_len + DF_LEN_IMU * 2 < CAP);
    assert_eq!(bb.ram_used_bytes(), boot_len);
    assert_eq!(bb.ram_dropped_bytes(), 0);

    let expected_fit = (CAP - boot_len) / DF_LEN_IMU;
    let overflow_recs = 6usize;
    let total_writes = expected_fit + overflow_recs;

    // 先把开机头从 SD 暂存环刷出，再写入 total_writes 条 39B IMU 记录
    let mut sector = [0u8; 512];
    while bb.drain_block_512(&mut sector) {}
    for i in 0..total_writes as u64 {
        bb.log_imu(i * 2000, [0.0; 3], [0.0, 0.0, -9.8], 0);
        while bb.drain_block_512(&mut sector) {}
    }
    assert_eq!(bb.ram_used_bytes(), boot_len + expected_fit * DF_LEN_IMU);
    assert_eq!(bb.ram_dropped_bytes(), (overflow_recs * DF_LEN_IMU) as u64);
    assert_eq!(bb.sd_dropped_bytes(), 0);
    // 首字节仍是合法 FMT 魔数
    assert_eq!(&bb.ram_bytes()[0..3], &[0xA3, 0x95, 0x80]);
}

#[test]
fn blackbox_new_is_all_zero_for_bss_and_virtual_fs_falls_back_to_default_board_info() {
    let bb: BlackboxStore<1024> = BlackboxStore::new();
    // 验证所有字段全零（保证静态实例化置于 .bss 而非 .data）
    assert_eq!(bb.sd_pending_bytes(), 0);
    assert_eq!(bb.sd_dropped_bytes(), 0);
    assert!(bb.ram_buf.iter().all(|&b| b == 0));
    assert_eq!(bb.ram_len, 0);
    assert_eq!(bb.ram_dropped_bytes, 0);
    assert!(bb.board_info.iter().all(|&b| b == 0));
    assert_eq!(bb.board_info_len, 0);
    assert_eq!(bb.total_records, 0);
    assert!(bb.script_buf.iter().all(|&b| b == 0));
    assert_eq!(bb.script_len, 0);
    assert_eq!(bb.script_write_len, 0);
    assert_eq!(bb.script_revision, 0);
    assert!(!bb.script_dirty);
    assert!(!bb.has_script());
    assert!(bb.script_bytes().is_empty());

    // 未调用 set_board_info 时，VirtualFS 仍返回只读常量默认诊断信息
    assert_eq!(bb.board_info_bytes(), DEFAULT_BOARD_INFO);
    let entry = bb.list_dir_entry("/SYS", 0).unwrap().unwrap();
    assert_eq!(entry.name_bytes(), b"BOARD.TXT");
    assert_eq!(entry.size as usize, DEFAULT_BOARD_INFO.len());

    let (handle, size) = bb.open_read("/SYS/BOARD.TXT").unwrap();
    assert_eq!(size as usize, DEFAULT_BOARD_INFO.len());
    let mut out = [0u8; 256];
    let n = bb.read_file(handle, 0, &mut out).unwrap();
    assert_eq!(&out[..n], DEFAULT_BOARD_INFO);
    assert_eq!(
        bb.calc_crc32("/SYS/BOARD.TXT").unwrap(),
        crc32_ieee(DEFAULT_BOARD_INFO)
    );
}

#[test]
fn mavftp_end_to_end_wasm_script_upload_read_crc_truncate_and_remove() {
    let mut bb: BlackboxStore<2048> = BlackboxStore::new();
    let mut ftp: MavFtpServer<4> = MavFtpServer::new();

    // 0. 校验 ArduPilot 兼容目录树：/APM -> LOGS + SCRIPTS，初始 /APM/SCRIPTS 为空
    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(1, 0, FTP_OP_LIST_DIRECTORY, 0, b"/APM"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert_eq!(r.data_slice(), b"DLOGS\0DSCRIPTS\0");

    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(2, 0, FTP_OP_LIST_DIRECTORY, 0, b"/APM/SCRIPTS"),
    );
    assert_eq!(r.opcode, FTP_OP_NAK);
    assert_eq!(r.data[0], FtpError::Eof as u8);

    // 1. CreateFile("/APM/SCRIPTS/MAIN.WASM")
    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(3, 0, FTP_OP_CREATE_FILE, 0, b"/APM/SCRIPTS/MAIN.WASM"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    let sid = r.session;

    // 2. 分多片（> 239B x 3）写入 640 字节 Wasm 模块
    let mut wasm = [0u8; 640];
    wasm[0..8].copy_from_slice(&[0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00]);
    for (i, b) in wasm.iter_mut().enumerate().skip(8) {
        *b = ((i * 19 + 5) & 0xFF) as u8;
    }

    let mut seq = 4u16;
    let mut off = 0usize;
    while off < wasm.len() {
        let end = (off + MAV_FTP_MAX_DATA_LEN).min(wasm.len());
        let r = ftp.handle_packet_mut(
            &mut bb,
            &FtpPacket::request(seq, sid, FTP_OP_WRITE_FILE, off as u32, &wasm[off..end]),
        );
        assert_eq!(r.opcode, FTP_OP_ACK);
        seq = seq.wrapping_add(1);
        off = end;
    }

    // 超出 4 KiB 限制的写入必须被干净拒绝
    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq, sid, FTP_OP_WRITE_FILE, SCRIPT_MAX_BYTES as u32, b"X"),
    );
    assert_eq!(r.opcode, FTP_OP_NAK);
    assert_eq!(r.data[0], FtpError::InvalidDataSize as u8);
    seq = seq.wrapping_add(1);

    // TerminateSession 前尚未提交热重载
    assert_eq!(bb.script_revision(), 0);
    assert!(!bb.has_script());

    // 3. TerminateSession 提交脚本并触发 revision == 1
    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq, sid, FTP_OP_TERMINATE_SESSION, 0, &[]),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    seq = seq.wrapping_add(1);

    assert_eq!(bb.script_revision(), 1);
    assert!(bb.has_script());
    assert_eq!(bb.script_bytes(), &wasm[..]);

    // 4. ListDirectory("/APM/SCRIPTS") 与 "/SCRIPTS" 均暴露 MAIN.WASM
    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq, 0, FTP_OP_LIST_DIRECTORY, 0, b"/APM/SCRIPTS"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert_eq!(r.data_slice(), b"FMAIN.WASM\t640\0");
    seq = seq.wrapping_add(1);

    // 5. OpenFileRO + ReadFile（大小写无关路径）+ CalcFileCRC32
    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq, 0, FTP_OP_OPEN_FILE_RO, 0, b"/apm/scripts/main.wasm"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    let rsid = r.session;
    let rsize = u32::from_le_bytes(r.data[0..4].try_into().unwrap()) as usize;
    assert_eq!(rsize, wasm.len());
    seq = seq.wrapping_add(1);

    let mut downloaded = [0u8; 640];
    let mut roff = 0usize;
    loop {
        let mut req = FtpPacket::new();
        req.seq_number = seq;
        req.session = rsid;
        req.opcode = FTP_OP_READ_FILE;
        req.size = MAV_FTP_MAX_DATA_LEN as u8;
        req.offset = roff as u32;
        let resp = ftp.handle_packet_mut(&mut bb, &req);
        seq = seq.wrapping_add(1);
        if resp.opcode == FTP_OP_NAK {
            assert_eq!(resp.data[0], FtpError::Eof as u8);
            break;
        }
        assert_eq!(resp.opcode, FTP_OP_ACK);
        let n = resp.size as usize;
        downloaded[roff..roff + n].copy_from_slice(&resp.data[..n]);
        roff += n;
    }
    assert_eq!(roff, wasm.len());
    assert_eq!(downloaded, wasm);

    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq, rsid, FTP_OP_TERMINATE_SESSION, 0, &[]),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    seq = seq.wrapping_add(1);

    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq, 0, FTP_OP_CALC_FILE_CRC32, 0, b"/APM/SCRIPTS/MAIN.WASM"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    let remote_crc = u32::from_le_bytes(r.data[0..4].try_into().unwrap());
    assert_eq!(remote_crc, crc32_ieee(&wasm));
    seq = seq.wrapping_add(1);

    // 6. TruncateFile 截断后 revision 递增
    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq, 0, FTP_OP_TRUNCATE_FILE, 128, b"/SCRIPTS/main.wasm"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert_eq!(bb.script_bytes().len(), 128);
    assert_eq!(bb.script_bytes(), &wasm[..128]);
    assert_eq!(bb.script_revision(), 2);
    seq = seq.wrapping_add(1);

    // 7. RemoveFile 删除后文件不可见、不可读且 has_script == false
    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq, 0, FTP_OP_REMOVE_FILE, 0, b"/APM/SCRIPTS/MAIN.WASM"),
    );
    assert_eq!(r.opcode, FTP_OP_ACK);
    assert!(!bb.has_script());
    assert_eq!(bb.script_revision(), 3);
    seq = seq.wrapping_add(1);

    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq, 0, FTP_OP_LIST_DIRECTORY, 0, b"/APM/SCRIPTS"),
    );
    assert_eq!(r.opcode, FTP_OP_NAK);
    assert_eq!(r.data[0], FtpError::Eof as u8);
    seq = seq.wrapping_add(1);

    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq, 0, FTP_OP_OPEN_FILE_RO, 0, b"/APM/SCRIPTS/MAIN.WASM"),
    );
    assert_eq!(r.opcode, FTP_OP_NAK);
    assert_eq!(r.data[0], FtpError::FileNotFound as u8);

    // 8. 直接 API set_script_bytes 与只读路径保护校验
    assert!(bb.set_script_bytes(b"\0asm\x01\0\0\0"));
    assert_eq!(bb.script_revision(), 4);
    assert_eq!(bb.script_bytes(), b"\0asm\x01\0\0\0");
    assert!(!bb.set_script_bytes(&[0u8; SCRIPT_MAX_BYTES + 1]));
    assert_eq!(bb.script_revision(), 4);

    let r = ftp.handle_packet_mut(
        &mut bb,
        &FtpPacket::request(seq + 1, 0, FTP_OP_REMOVE_FILE, 0, b"/APM/LOGS/00000001.BIN"),
    );
    assert_eq!(r.opcode, FTP_OP_NAK);
    assert_eq!(r.data[0], FtpError::FileProtected as u8);
}
