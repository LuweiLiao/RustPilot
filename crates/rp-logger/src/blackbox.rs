//! 双模式无堆黑匣子存储 `BlackboxStore<const RAM_CAP: usize>`（纯 `no_std`）。
//!
//! 设计架构：
//! 1. **SDMMC 512B 扇区暂存环 (`sd_stage`)**：所有日志记录按整帧写入定长暂存缓冲，
//!    低优先级异步任务通过 [`BlackboxStore::drain_block_512`] 按 512 字节整块刷出至 SDMMC，
//!    完全不阻塞 500 Hz 实时控制环；
//! 2. **片上紧凑 RAM 回退日志视图 (`ram_buf`)**：同步保留从 `0xA3 0x95 0x80`（`FMT` 表）起始的
//!    整帧对齐 `.bin` 字节流，并直接实现 [`rp_ap_compat::mavftp::VirtualFs`]，对外暴露
//!    `/LOGS/00000001.BIN` 与 `/SYS/BOARD.TXT`。即使未插 microSD 卡，Mission Planner / QGC
//!    也可通过 MAVFTP 直接拉取标准 ArduPilot `.bin` 日志并用 `replay-bench` / PlotJuggler 打开。

use core::fmt;

use rp_ap_compat::dataflash::{
    df_encode_att, df_encode_baro, df_encode_ev, df_encode_fmt_spec, df_encode_gps, df_encode_imu,
    df_encode_mag, df_encode_mode, df_encode_msg, df_encode_parm, df_encode_rcou, df_encode_vibe,
    df_encode_xkf1, DF_LEN_ATT, DF_LEN_BARO, DF_LEN_EV, DF_LEN_FMT, DF_LEN_GPS, DF_LEN_IMU,
    DF_LEN_MAG, DF_LEN_MODE, DF_LEN_MSG, DF_LEN_PARM, DF_LEN_RCOU, DF_LEN_VIBE, DF_LEN_XKF1,
    DF_STANDARD_FMTS,
};
use rp_ap_compat::mavftp::{DirEntry, FtpError, VirtualFs};
use rp_params::{crc32_ieee, CoreParams};

use crate::DataFlashRing;

/// SDMMC 512 字节扇区暂存环默认容量（8 个扇区 = 4096 字节）
const SD_STAGE_CAP: usize = 4096;

/// 虚拟文件 `/SYS/BOARD.TXT` 最大长度
const BOARD_INFO_CAP: usize = 256;

const HANDLE_LOG_BIN: u16 = 1;
const HANDLE_BOARD_TXT: u16 = 2;

const DEFAULT_BOARD_INFO: &[u8] =
    b"RustPilot Blackbox VirtualFS\nBoard: CUAV-X7Plus (STM32H743)\nLogFormat: ArduPilot DataFlash .bin\n";

/// 双模式黑匣子存储（SDMMC 512B 扇区刷盘 + 片上 RAM 回退 MAVFTP `.bin` 视图）
#[derive(Clone)]
pub struct BlackboxStore<const RAM_CAP: usize> {
    sd_stage: DataFlashRing<SD_STAGE_CAP>,
    ram_buf: [u8; RAM_CAP],
    ram_len: usize,
    ram_dropped_bytes: u64,
    board_info: [u8; BOARD_INFO_CAP],
    board_info_len: usize,
    total_records: u64,
}

impl<const RAM_CAP: usize> fmt::Debug for BlackboxStore<RAM_CAP> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("BlackboxStore")
            .field("ram_cap", &RAM_CAP)
            .field("ram_len", &self.ram_len)
            .field("ram_dropped_bytes", &self.ram_dropped_bytes)
            .field("sd_pending_bytes", &self.sd_stage.used_bytes())
            .field("sd_dropped_bytes", &self.sd_stage.dropped_bytes())
            .field("total_records", &self.total_records)
            .finish()
    }
}

impl<const RAM_CAP: usize> Default for BlackboxStore<RAM_CAP> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const RAM_CAP: usize> BlackboxStore<RAM_CAP> {
    /// 常量构造函数（全零初始化，确保 `static BLACKBOX` 落入 `.bss` 而非 `.data`，节省 37 KB MCU Flash）
    pub const fn new() -> Self {
        Self {
            sd_stage: DataFlashRing::new(),
            ram_buf: [0u8; RAM_CAP],
            ram_len: 0,
            ram_dropped_bytes: 0,
            board_info: [0u8; BOARD_INFO_CAP],
            board_info_len: 0,
            total_records: 0,
        }
    }

    /// 设置 `/SYS/BOARD.TXT` 暴露给地面站的硬件与探测诊断信息
    pub fn set_board_info(&mut self, text: &str) {
        let bytes = text.as_bytes();
        let n = bytes.len().min(BOARD_INFO_CAP);
        self.board_info.fill(0);
        self.board_info[..n].copy_from_slice(&bytes[..n]);
        self.board_info_len = n;
    }

    /// 返回 `/SYS/BOARD.TXT` 当前内容（若未显式设置，则返回只读常量默认诊断文本）
    pub fn board_info_bytes(&self) -> &[u8] {
        if self.board_info_len == 0 {
            DEFAULT_BOARD_INFO
        } else {
            &self.board_info[..self.board_info_len]
        }
    }

    /// 写入标准 ArduPilot DataFlash 开机头（全量 `FMT` 表 + 全量 `PARM` + 启动 `MSG`）
    ///
    /// 调用时会重置当前会话的片上 RAM 视图与 SD 暂存环，确保文件首字节恒为 `0xA3 0x95 0x80`。
    pub fn write_boot_header(&mut self, params: &CoreParams, msg: &str) {
        self.write_boot_header_at(0, params, msg);
    }

    /// 带指定时间戳（微秒）写入开机头
    pub fn write_boot_header_at(&mut self, time_us: u64, params: &CoreParams, msg: &str) {
        self.sd_stage = DataFlashRing::new();
        self.ram_len = 0;
        self.ram_dropped_bytes = 0;
        self.total_records = 0;

        let mut fmt = [0u8; DF_LEN_FMT];
        for spec in DF_STANDARD_FMTS {
            df_encode_fmt_spec(spec, &mut fmt);
            self.push_record(&fmt);
        }

        let mut parm = [0u8; DF_LEN_PARM];
        for i in 0..CoreParams::param_count() {
            if let Some((meta, val)) = params.get_ap_by_index(i) {
                df_encode_parm(time_us, meta.ap_name, val, &mut parm);
                self.push_record(&parm);
            }
        }

        if !msg.is_empty() {
            self.log_msg(time_us, msg);
        }
    }

    /// 原子级写入一条完整 DataFlash 帧至 SD 暂存环与片上 RAM 视图
    pub fn push_record(&mut self, record: &[u8]) -> bool {
        let sd_ok = self.sd_stage.push_record(record);
        let ram_ok = if record.len() <= RAM_CAP.saturating_sub(self.ram_len) {
            self.ram_buf[self.ram_len..self.ram_len + record.len()].copy_from_slice(record);
            self.ram_len += record.len();
            true
        } else {
            self.ram_dropped_bytes = self.ram_dropped_bytes.saturating_add(record.len() as u64);
            false
        };
        self.total_records = self.total_records.saturating_add(1);
        sd_ok || ram_ok
    }

    /// 记录 `IMU`（格式 `QffffffI`，角速度 rad/s，加速度 m/s²，传感器实例号 `instance`）
    pub fn log_imu(
        &mut self,
        time_us: u64,
        gyr_rad_s: [f32; 3],
        acc_mps2: [f32; 3],
        instance: u32,
    ) -> bool {
        let mut rec = [0u8; DF_LEN_IMU];
        df_encode_imu(
            time_us,
            gyr_rad_s[0],
            gyr_rad_s[1],
            gyr_rad_s[2],
            acc_mps2[0],
            acc_mps2[1],
            acc_mps2[2],
            instance,
            &mut rec,
        );
        self.push_record(&rec)
    }

    /// 记录 `BARO`（格式 `Qffh`，海拔 m，绝对气压 Pa，温度 cdegC）
    pub fn log_baro(&mut self, time_us: u64, alt_m: f32, press_pa: f32, temp_cdegc: i16) -> bool {
        let mut rec = [0u8; DF_LEN_BARO];
        df_encode_baro(time_us, alt_m, press_pa, temp_cdegc, &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `MAG`（格式 `Qhhh`，磁场 mGauss）
    pub fn log_mag(&mut self, time_us: u64, mag_mgauss: [i16; 3]) -> bool {
        let mut rec = [0u8; DF_LEN_MAG];
        df_encode_mag(time_us, mag_mgauss[0], mag_mgauss[1], mag_mgauss[2], &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `ATT`（格式 `Qffffff`，目标与当前欧拉角，单位度）
    #[allow(clippy::too_many_arguments)]
    pub fn log_att(
        &mut self,
        time_us: u64,
        des_roll_deg: f32,
        roll_deg: f32,
        des_pitch_deg: f32,
        pitch_deg: f32,
        des_yaw_deg: f32,
        yaw_deg: f32,
    ) -> bool {
        let mut rec = [0u8; DF_LEN_ATT];
        df_encode_att(
            time_us,
            des_roll_deg,
            roll_deg,
            des_pitch_deg,
            pitch_deg,
            des_yaw_deg,
            yaw_deg,
            &mut rec,
        );
        self.push_record(&rec)
    }

    /// 记录 `RCOU`（格式 `QHHHH`，4 通道 PWM 输出）
    pub fn log_rcou(&mut self, time_us: u64, pwm: &[u16; 16]) -> bool {
        let mut rec = [0u8; DF_LEN_RCOU];
        df_encode_rcou(time_us, pwm[0], pwm[1], pwm[2], pwm[3], &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `MSG`（格式 `QZ`，最多 64 字节文本消息）
    pub fn log_msg(&mut self, time_us: u64, msg: &str) -> bool {
        let mut rec = [0u8; DF_LEN_MSG];
        df_encode_msg(time_us, msg, &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `GPS`（格式 `QBBBfiiiff`，定位状态、星数、Fix、HDOP、degE7 经纬度、mm 高度、地速与垂速）
    #[allow(clippy::too_many_arguments)]
    pub fn log_gps(
        &mut self,
        time_us: u64,
        status: u8,
        nsats: u8,
        fix: u8,
        hdop: f32,
        lat_e7: i32,
        lng_e7: i32,
        alt_mm: i32,
        spd_mps: f32,
        vz_mps: f32,
    ) -> bool {
        let mut rec = [0u8; DF_LEN_GPS];
        df_encode_gps(
            time_us, status, nsats, fix, hdop, lat_e7, lng_e7, alt_mm, spd_mps, vz_mps, &mut rec,
        );
        self.push_record(&rec)
    }

    /// 记录 `MODE`（格式 `QBB`，飞行模式与切换原因）
    pub fn log_mode(&mut self, time_us: u64, mode: u8, reason: u8) -> bool {
        let mut rec = [0u8; DF_LEN_MODE];
        df_encode_mode(time_us, mode, reason, &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `EV`（格式 `QB`，离散飞行事件 ID）
    pub fn log_ev(&mut self, time_us: u64, id: u8) -> bool {
        let mut rec = [0u8; DF_LEN_EV];
        df_encode_ev(time_us, id, &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `VIBE`（格式 `QfffI`，三轴振动加速度 m/s² 与削波计数）
    pub fn log_vibe(&mut self, time_us: u64, vibe_mps2: [f32; 3], clip: u32) -> bool {
        let mut rec = [0u8; DF_LEN_VIBE];
        df_encode_vibe(
            time_us,
            vibe_mps2[0],
            vibe_mps2[1],
            vibe_mps2[2],
            clip,
            &mut rec,
        );
        self.push_record(&rec)
    }

    /// 记录 `XKF1`（格式 `Qffffff`，ESKF 欧拉角 deg 与 NED 速度 m/s）
    pub fn log_xkf1(
        &mut self,
        time_us: u64,
        rpy_deg: [f32; 3],
        vel_ned_mps: [f32; 3],
    ) -> bool {
        let mut rec = [0u8; DF_LEN_XKF1];
        df_encode_xkf1(
            time_us,
            rpy_deg[0],
            rpy_deg[1],
            rpy_deg[2],
            vel_ned_mps[0],
            vel_ned_mps[1],
            vel_ned_mps[2],
            &mut rec,
        );
        self.push_record(&rec)
    }

    /// 从 SDMMC 暂存环中弹出一个完整 512 字节扇区供异步落盘。
    ///
    /// 若待刷数据不足 512 字节，返回 `false` 且不消耗缓冲。
    pub fn drain_block_512(&mut self, out: &mut [u8; 512]) -> bool {
        if self.sd_stage.used_bytes() < 512 {
            return false;
        }
        let n = self.sd_stage.drain_into(out);
        n == 512
    }

    /// 停机/上锁收尾刷出不足 512 字节的尾部扇区（尾部补零），无数据返回 `None`
    pub fn flush_partial_block_512(&mut self, out: &mut [u8; 512]) -> Option<usize> {
        if self.sd_stage.used_bytes() == 0 {
            return None;
        }
        out.fill(0);
        let n = self.sd_stage.drain_into(out);
        Some(n)
    }

    /// 在 `RamOnly` 无卡模式下可丢弃已暂存的 SD 扇区，避免暂存环反复报满
    pub fn clear_sd_stage(&mut self) {
        self.sd_stage = DataFlashRing::new();
    }

    pub const fn sd_pending_bytes(&self) -> usize {
        self.sd_stage.used_bytes()
    }

    pub const fn sd_dropped_bytes(&self) -> u64 {
        self.sd_stage.dropped_bytes()
    }

    pub const fn ram_used_bytes(&self) -> usize {
        self.ram_len
    }

    pub const fn ram_capacity(&self) -> usize {
        RAM_CAP
    }

    pub const fn ram_dropped_bytes(&self) -> u64 {
        self.ram_dropped_bytes
    }

    pub fn ram_bytes(&self) -> &[u8] {
        &self.ram_buf[..self.ram_len]
    }

    pub const fn total_records(&self) -> u64 {
        self.total_records
    }
}

fn normalize_virtual_path(path: &str) -> &str {
    let trimmed = path.trim_end_matches('/');
    if trimmed.is_empty() {
        "/"
    } else {
        trimmed
    }
}

impl<const RAM_CAP: usize> VirtualFs for BlackboxStore<RAM_CAP> {
    fn list_dir_entry(&self, path: &str, index: usize) -> Result<Option<DirEntry>, FtpError> {
        match normalize_virtual_path(path) {
            "/" => match index {
                0 => Ok(Some(DirEntry::dir("LOGS"))),
                1 => Ok(Some(DirEntry::dir("SYS"))),
                _ => Ok(None),
            },
            "/LOGS" | "LOGS" => match index {
                0 => Ok(Some(DirEntry::file("00000001.BIN", self.ram_len as u32))),
                _ => Ok(None),
            },
            "/SYS" | "SYS" => match index {
                0 => Ok(Some(DirEntry::file(
                    "BOARD.TXT",
                    self.board_info_bytes().len() as u32,
                ))),
                _ => Ok(None),
            },
            _ => Err(FtpError::FileNotFound),
        }
    }

    fn open_read(&self, path: &str) -> Result<(u16, u32), FtpError> {
        match normalize_virtual_path(path) {
            "/LOGS/00000001.BIN" | "LOGS/00000001.BIN" => {
                Ok((HANDLE_LOG_BIN, self.ram_len as u32))
            }
            "/SYS/BOARD.TXT" | "SYS/BOARD.TXT" => {
                Ok((HANDLE_BOARD_TXT, self.board_info_bytes().len() as u32))
            }
            _ => Err(FtpError::FileNotFound),
        }
    }

    fn read_file(&self, handle: u16, offset: u32, dst: &mut [u8]) -> Result<usize, FtpError> {
        let src: &[u8] = match handle {
            HANDLE_LOG_BIN => &self.ram_buf[..self.ram_len],
            HANDLE_BOARD_TXT => self.board_info_bytes(),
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
        match normalize_virtual_path(path) {
            "/LOGS/00000001.BIN" | "LOGS/00000001.BIN" => {
                Ok(crc32_ieee(&self.ram_buf[..self.ram_len]))
            }
            "/SYS/BOARD.TXT" | "SYS/BOARD.TXT" => Ok(crc32_ieee(self.board_info_bytes())),
            _ => Err(FtpError::FileNotFound),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rp_ap_compat::dataflash::{DF_HEAD1, DF_HEAD2, DF_MSG_FMT};
    use rp_ap_compat::mavftp::{
        FtpPacket, MavFtpServer, FTP_OP_ACK, FTP_OP_CALC_FILE_CRC32, FTP_OP_LIST_DIRECTORY,
        FTP_OP_NAK, FTP_OP_OPEN_FILE_RO, FTP_OP_READ_FILE, FTP_OP_TERMINATE_SESSION,
        MAV_FTP_MAX_DATA_LEN,
    };

    #[test]
    fn blackbox_logs_drains_512b_blocks_and_downloads_via_mavftp() {
        let mut bb: BlackboxStore<8192> = BlackboxStore::new();
        bb.set_board_info("CUAV-X7Plus | STM32H743 @ 480MHz | SD=RamOnly\n");
        bb.write_boot_header(&CoreParams::default(), "RustPilot: Boot Ready");

        // 写入多类传感器与控制记录（含新增 GPS/MODE/EV/VIBE/XKF1），并模拟异步任务按 512B 扇区边写边刷
        let mut drained = [0u8; 8192];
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

        let r = ftp.handle_packet(&bb, &FtpPacket::request(1, 0, FTP_OP_LIST_DIRECTORY, 0, b"/"));
        assert_eq!(r.opcode, FTP_OP_ACK);
        assert_eq!(r.data_slice(), b"DLOGS\0DSYS\0");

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

        let mut downloaded = [0u8; 8192];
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
        const CAP: usize = 4096;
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
}
