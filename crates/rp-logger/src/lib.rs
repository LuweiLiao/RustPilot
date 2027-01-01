#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 无锁高频黑匣子日志聚合器（纯 `no_std`，零堆分配）。
//!
//! 职责：
//! - 将硬实时域产出的 `ATT` / `IMU` / `BARO` / `MAG` / `RCOU` / `PARM` / `MSG` /
//!   `GPS` / `MODE` / `EV` / `VIBE` / `XKF1` 编码为标准 ArduPilot DataFlash `.bin` 字节流
//! - 缓存至固定大小环形块缓冲区，满块后由低优先级异步任务（或双核 M4）刷盘，绝不阻塞控制环
//! - 通过 [`BlackboxStore`] 提供 SDMMC 512B 扇区刷盘 + 片上 RAM 回退 MAVFTP 虚拟文件系统视图

pub mod blackbox;
pub mod fat32;

pub use blackbox::{
    BlackboxStore, ImuBatch, ImuBatchSampler, ISB_ACCEL_MUL, ISB_GYRO_MUL, SCRIPT_MAX_BYTES,
};
pub use fat32::{
    format_83_name, format_log_filename_83, format_minimal_fat32, format_minimal_fat32_at,
    parse_log_filename_83, AsyncBlockDevice512, BlockDevice512, Fat32Error, Fat32FileHandle,
    Fat32Volume, FatName83, LogFileEntry,
};
pub use rp_params::CoreParams;

use rp_ap_compat::{
    df_encode_att, df_encode_fmt, df_encode_parm, df_encode_rcou, DF_MSG_ATT, DF_MSG_FMT,
    DF_MSG_PARM, DF_MSG_RCOU,
};

/// 固定容量静态日志缓冲（`N` 通常为 64KB~256KB）
#[derive(Clone, Debug)]
pub struct DataFlashRing<const N: usize> {
    buf: [u8; N],
    write_pos: usize,
    read_pos: usize,
    used: usize,
    dropped_bytes: u64,
}

impl<const N: usize> DataFlashRing<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; N],
            write_pos: 0,
            read_pos: 0,
            used: 0,
            dropped_bytes: 0,
        }
    }

    pub const fn used_bytes(&self) -> usize {
        self.used
    }

    pub const fn dropped_bytes(&self) -> u64 {
        self.dropped_bytes
    }

    /// 原子级整帧写入（空间不足时丢弃整帧并计数，避免截断破坏 `.bin` 对齐）
    pub fn push_record(&mut self, record: &[u8]) -> bool {
        if record.len() > N - self.used {
            self.dropped_bytes = self.dropped_bytes.saturating_add(record.len() as u64);
            return false;
        }
        for &b in record {
            self.buf[self.write_pos] = b;
            self.write_pos = (self.write_pos + 1) % N;
        }
        self.used += record.len();
        true
    }

    /// 从环形缓冲中拉取至多 `dst.len()` 字节供 SD 卡/文件异步落盘
    pub fn drain_into(&mut self, dst: &mut [u8]) -> usize {
        let count = dst.len().min(self.used);
        for slot in dst.iter_mut().take(count) {
            *slot = self.buf[self.read_pos];
            self.read_pos = (self.read_pos + 1) % N;
        }
        self.used -= count;
        count
    }

    /// 写入标准 ArduPilot `.bin` 文件头（`FMT` 表 + 全量 `PARM` 参数快照）
    pub fn write_header(&mut self, time_us: u64, params: &CoreParams) {
        let mut fmt = [0u8; 89];
        df_encode_fmt(
            DF_MSG_FMT,
            89,
            "FMT",
            "BBnNZ",
            "Type,Length,Name,Format,Columns",
            &mut fmt,
        );
        self.push_record(&fmt);
        df_encode_fmt(
            DF_MSG_PARM,
            31,
            "PARM",
            "QNf",
            "TimeUS,Name,Value",
            &mut fmt,
        );
        self.push_record(&fmt);
        df_encode_fmt(
            DF_MSG_ATT,
            35,
            "ATT",
            "Qffffff",
            "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw",
            &mut fmt,
        );
        self.push_record(&fmt);
        df_encode_fmt(
            DF_MSG_RCOU,
            19,
            "RCOU",
            "QHHHH",
            "TimeUS,C1,C2,C3,C4",
            &mut fmt,
        );
        self.push_record(&fmt);

        let mut parm = [0u8; 31];
        for i in 0..CoreParams::param_count() {
            if let Some((meta, val)) = params.get_ap_by_index(i) {
                df_encode_parm(time_us, meta.ap_name, val, &mut parm);
                self.push_record(&parm);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn log_attitude(
        &mut self,
        time_us: u64,
        des_roll_deg: f32,
        roll_deg: f32,
        des_pitch_deg: f32,
        pitch_deg: f32,
        des_yaw_deg: f32,
        yaw_deg: f32,
    ) -> bool {
        let mut rec = [0u8; 35];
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

    pub fn log_rcou(&mut self, time_us: u64, pwm: &[u16; 16]) -> bool {
        let mut rec = [0u8; 19];
        df_encode_rcou(time_us, pwm[0], pwm[1], pwm[2], pwm[3], &mut rec);
        self.push_record(&rec)
    }
}

impl<const N: usize> Default for DataFlashRing<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn logger_writes_valid_header_and_drains_cleanly() {
        let mut ring: DataFlashRing<16384> = DataFlashRing::new();
        ring.write_header(0, &CoreParams::default());
        assert!(ring.log_attitude(1000, 0.0, 1.0, 0.0, -0.5, 0.0, 10.0));
        assert_eq!(ring.dropped_bytes(), 0);
        let mut out = [0u8; 16384];
        let n = ring.drain_into(&mut out);
        assert!(n > 400);
        assert_eq!(&out[0..3], &[0xA3, 0x95, 0x80]);
        assert_eq!(ring.used_bytes(), 0);
    }
}
