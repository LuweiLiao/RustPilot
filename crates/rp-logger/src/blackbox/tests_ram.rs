//! 单一职责：RAM 视图边界与 `.bss` 零初始化测试。

use super::*;
use rp_ap_compat::dataflash::{
    DF_EXTENDED_FMTS, DF_LEN_FMT, DF_LEN_IMU, DF_LEN_MSG, DF_LEN_PARM, DF_STANDARD_FMTS,
};
use rp_ap_compat::mavftp::VirtualFs;
use rp_params::{crc32_ieee, CoreParams};

#[test]
fn ram_view_stops_cleanly_at_record_boundary_when_full() {
    const CAP: usize = 16384;
    let mut bb: BlackboxStore<CAP> = BlackboxStore::new();
    bb.write_boot_header(&CoreParams::default(), "Boot");
    // 开机头占 17*89 + param_count*31 + 75 字节
    let boot_len = (DF_STANDARD_FMTS.len() + DF_EXTENDED_FMTS.len()) * DF_LEN_FMT
        + CoreParams::param_count() * DF_LEN_PARM
        + DF_LEN_MSG;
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
