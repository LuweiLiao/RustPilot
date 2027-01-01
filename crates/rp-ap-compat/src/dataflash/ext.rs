//! 扩展记录：高速 IMU 批量采样 `ISBH`/`ISBD` 与确定性回放 `RPKI`/`RPKO`。
//!
//! `ISBH`/`ISBD` 的格式串与列名和 ArduPilot `log_ISBH`/`log_ISBD` 一致，
//! 单样本物理值 = `int16 / mul`。`RPKI`/`RPKO` 为 RustPilot 自有记录，
//! 浮点量按 `f32` 原始位写入（SI 单位、弧度），回放时可逐位比对。

use super::{DfFmtSpec, DF_HEAD1, DF_HEAD2};

pub const DF_MSG_ISBH: u8 = 190;
pub const DF_MSG_ISBD: u8 = 191;
pub const DF_MSG_RPKI: u8 = 192;
pub const DF_MSG_RPKO: u8 = 193;

pub const DF_LEN_ISBH: usize = 31;
pub const DF_LEN_ISBD: usize = 207;
pub const DF_LEN_RPKI: usize = 53;
pub const DF_LEN_RPKO: usize = 60;

/// 单条 `ISBD` 携带的每轴样本数（ArduPilot `a` 字段 = `int16[32]`）
pub const DF_ISBD_SAMPLES: usize = 32;

/// `ISBH.type`：加速度计
pub const DF_ISB_TYPE_ACCEL: u8 = 0;
/// `ISBH.type`：陀螺仪
pub const DF_ISB_TYPE_GYRO: u8 = 1;

/// `RPKI.Kind`：IMU 预测输入（`I` = 目标通道号，单通道内核恒为 0；`V0..V2` 角速度，`V3..V5` 比力，`R0` = dt 秒，`R1` = 健康标志 0/1）
pub const DF_RPKI_IMU: u8 = 0;
/// `RPKI.Kind`：气压高度（`V0` 高度 m，`R0` 方差）
pub const DF_RPKI_BARO: u8 = 1;
/// `RPKI.Kind`：GNSS（`V0..V2` NED 位置，`V3..V5` NED 速度，`R0` 位置方差，`R1` 速度方差）
pub const DF_RPKI_GNSS: u8 = 2;
/// `RPKI.Kind`：磁力计（`V0..V2` 机体磁场 uT，`V3` 磁偏角 rad，`R0` 方差）
pub const DF_RPKI_MAG: u8 = 3;
/// `RPKI.Kind`：初始姿态（`V0..V2` = roll/pitch/yaw rad）
pub const DF_RPKI_INIT_EULER: u8 = 4;

/// 扩展记录的 `FMT` 描述表（接在 `DF_STANDARD_FMTS` 之后写入开机头）
pub const DF_EXTENDED_FMTS: &[DfFmtSpec] = &[
    DfFmtSpec {
        msg_type: DF_MSG_ISBH,
        msg_len: DF_LEN_ISBH as u8,
        name: "ISBH",
        format: "QHBBHHQf",
        columns: "TimeUS,N,type,instance,mul,smp_cnt,SampleUS,smp_rate",
    },
    DfFmtSpec {
        msg_type: DF_MSG_ISBD,
        msg_len: DF_LEN_ISBD as u8,
        name: "ISBD",
        format: "QHHaaa",
        columns: "TimeUS,N,seqno,x,y,z",
    },
    DfFmtSpec {
        msg_type: DF_MSG_RPKI,
        msg_len: DF_LEN_RPKI as u8,
        name: "RPKI",
        format: "QBBQffffffff",
        columns: "TimeUS,Kind,I,ObsUS,V0,V1,V2,V3,V4,V5,R0,R1",
    },
    DfFmtSpec {
        msg_type: DF_MSG_RPKO,
        msg_len: DF_LEN_RPKO as u8,
        name: "RPKO",
        format: "QBffffffffffff",
        columns: "TimeUS,Lane,R,P,Y,VN,VE,VD,PN,PE,PD,WN,WE,TH",
    },
];

/// `ISBH` 批次头
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DfIsbh {
    pub time_us: u64,
    /// 批次序号，`ISBD.N` 与之对应
    pub batch_seq: u16,
    pub sensor_type: u8,
    pub instance: u8,
    pub mul: u16,
    pub sample_count: u16,
    /// 批内首个样本的硬件时间戳
    pub sample_us: u64,
    pub sample_rate_hz: f32,
}

/// `RPKI` 估计器内核的一次输入
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DfRpki {
    pub time_us: u64,
    /// `DF_RPKI_*`
    pub kind: u8,
    pub instance: u8,
    /// 观测时刻（延迟融合用；IMU 记录等于 `time_us`）。内核按当前时刻融合（不带 `_at`）时填 `u64::MAX`
    pub obs_us: u64,
    pub v: [f32; 6],
    pub r: [f32; 2],
}

/// `RPKO` 估计器内核输出
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DfRpko {
    pub time_us: u64,
    pub lane: u8,
    pub rpy_rad: [f32; 3],
    pub vel_ned: [f32; 3],
    pub pos_ned: [f32; 3],
    pub wind_ne: [f32; 2],
    pub terrain_m: f32,
}

fn put_header(out: &mut [u8], msg_type: u8, time_us: u64) {
    out[0] = DF_HEAD1;
    out[1] = DF_HEAD2;
    out[2] = msg_type;
    out[3..11].copy_from_slice(&time_us.to_le_bytes());
}

fn put_f32s(dst: &mut [u8], values: &[f32]) {
    for (chunk, v) in dst.chunks_exact_mut(4).zip(values) {
        chunk.copy_from_slice(&v.to_le_bytes());
    }
}

/// 编码一条 `ISBH`（`QHBBHHQf`，31 字节）
pub fn df_encode_isbh(h: &DfIsbh, out: &mut [u8; DF_LEN_ISBH]) {
    put_header(out, DF_MSG_ISBH, h.time_us);
    out[11..13].copy_from_slice(&h.batch_seq.to_le_bytes());
    out[13] = h.sensor_type;
    out[14] = h.instance;
    out[15..17].copy_from_slice(&h.mul.to_le_bytes());
    out[17..19].copy_from_slice(&h.sample_count.to_le_bytes());
    out[19..27].copy_from_slice(&h.sample_us.to_le_bytes());
    out[27..31].copy_from_slice(&h.sample_rate_hz.to_le_bytes());
}

/// 编码一条 `ISBD`（`QHHaaa`，207 字节）。各轴超过 32 个的样本被忽略，不足补零。
pub fn df_encode_isbd(
    time_us: u64,
    batch_seq: u16,
    block_seq: u16,
    xyz: [&[i16]; 3],
    out: &mut [u8; DF_LEN_ISBD],
) {
    out.fill(0);
    put_header(out, DF_MSG_ISBD, time_us);
    out[11..13].copy_from_slice(&batch_seq.to_le_bytes());
    out[13..15].copy_from_slice(&block_seq.to_le_bytes());
    for (dst, axis) in out[15..].chunks_exact_mut(DF_ISBD_SAMPLES * 2).zip(xyz) {
        for (chunk, v) in dst.chunks_exact_mut(2).zip(axis) {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
    }
}

/// 编码一条 `RPKI`（`QBBQffffffff`，53 字节）
pub fn df_encode_rpki(rec: &DfRpki, out: &mut [u8; DF_LEN_RPKI]) {
    put_header(out, DF_MSG_RPKI, rec.time_us);
    out[11] = rec.kind;
    out[12] = rec.instance;
    out[13..21].copy_from_slice(&rec.obs_us.to_le_bytes());
    put_f32s(&mut out[21..45], &rec.v);
    put_f32s(&mut out[45..53], &rec.r);
}

/// 编码一条 `RPKO`（`QBffffffffffff`，60 字节）
pub fn df_encode_rpko(rec: &DfRpko, out: &mut [u8; DF_LEN_RPKO]) {
    put_header(out, DF_MSG_RPKO, rec.time_us);
    out[11] = rec.lane;
    put_f32s(&mut out[12..24], &rec.rpy_rad);
    put_f32s(&mut out[24..36], &rec.vel_ned);
    put_f32s(&mut out[36..48], &rec.pos_ned);
    put_f32s(&mut out[48..56], &rec.wind_ne);
    put_f32s(&mut out[56..60], &[rec.terrain_m]);
}
