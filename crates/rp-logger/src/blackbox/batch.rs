//! 单一职责：高速 IMU 批量采样（量化为 `i16`）与 `ISBH`/`ISBD`、`RPKI`/`RPKO` 落盘。

use rp_ap_compat::dataflash::{
    df_encode_isbd, df_encode_isbh, df_encode_rpki, df_encode_rpko, DfIsbh, DfRpki, DfRpko,
    DF_ISBD_SAMPLES, DF_ISB_TYPE_ACCEL, DF_ISB_TYPE_GYRO, DF_LEN_ISBD, DF_LEN_ISBH, DF_LEN_RPKI,
    DF_LEN_RPKO,
};

use super::BlackboxStore;

/// 加速度默认量化系数：±16 g 满量程映射到 `i16`
pub const ISB_ACCEL_MUL: u16 = 208;
/// 陀螺默认量化系数：±2000 °/s 满量程映射到 `i16`
pub const ISB_GYRO_MUL: u16 = 938;

/// 一批已量化的三轴样本
#[derive(Copy, Clone, Debug)]
pub struct ImuBatch<'a> {
    /// `DF_ISB_TYPE_ACCEL` 或 `DF_ISB_TYPE_GYRO`
    pub sensor_type: u8,
    pub instance: u8,
    pub mul: u16,
    pub sample_us: u64,
    pub sample_rate_hz: f32,
    pub x: &'a [i16],
    pub y: &'a [i16],
    pub z: &'a [i16],
}

/// 四舍五入量化；超量程饱和，`NaN` 记 0
fn quantize(value: f32, mul: u16) -> i16 {
    let scaled = value * f32::from(mul);
    let half = if scaled >= 0.0 { 0.5 } else { -0.5 };
    (scaled + half) as i16
}

/// 零堆分配高速 IMU 批量采样器
#[derive(Clone, Debug)]
pub struct ImuBatchSampler<const SAMPLES: usize = 64> {
    sensor_type: u8,
    instance: u8,
    mul: u16,
    x: [i16; SAMPLES],
    y: [i16; SAMPLES],
    z: [i16; SAMPLES],
    count: usize,
    first_us: u64,
    last_us: u64,
}

impl<const SAMPLES: usize> ImuBatchSampler<SAMPLES> {
    pub const fn new(sensor_type: u8, instance: u8, mul: u16) -> Self {
        assert!(SAMPLES > 0 && SAMPLES <= u16::MAX as usize);
        Self {
            sensor_type,
            instance,
            mul,
            x: [0; SAMPLES],
            y: [0; SAMPLES],
            z: [0; SAMPLES],
            count: 0,
            first_us: 0,
            last_us: 0,
        }
    }

    pub const fn accel(instance: u8) -> Self {
        Self::new(DF_ISB_TYPE_ACCEL, instance, ISB_ACCEL_MUL)
    }

    pub const fn gyro(instance: u8) -> Self {
        Self::new(DF_ISB_TYPE_GYRO, instance, ISB_GYRO_MUL)
    }

    pub const fn len(&self) -> usize {
        self.count
    }

    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    pub const fn is_full(&self) -> bool {
        self.count == SAMPLES
    }

    /// 追加一个样本，返回批次是否已满。已满时新样本被丢弃，需先 [`Self::emit`]。
    pub fn push(&mut self, sample_us: u64, xyz: [f32; 3]) -> bool {
        if self.count < SAMPLES {
            if self.count == 0 {
                self.first_us = sample_us;
            }
            self.last_us = sample_us;
            self.x[self.count] = quantize(xyz[0], self.mul);
            self.y[self.count] = quantize(xyz[1], self.mul);
            self.z[self.count] = quantize(xyz[2], self.mul);
            self.count += 1;
        }
        self.is_full()
    }

    /// 由首末时间戳估计实测采样率；样本不足两个时为 0
    pub fn sample_rate_hz(&self) -> f32 {
        let span = self.last_us.saturating_sub(self.first_us);
        if self.count < 2 || span == 0 {
            return 0.0;
        }
        (self.count - 1) as f32 * 1e6 / span as f32
    }

    /// 将当前批次写为 `ISBH` + `ISBD` 帧并清空。空批次或任一帧被丢弃时返回 `false`。
    pub fn emit<const CAP: usize>(&mut self, store: &mut BlackboxStore<CAP>, time_us: u64) -> bool {
        if self.count == 0 {
            return false;
        }
        let ok = store.log_isbh_isbd(
            time_us,
            &ImuBatch {
                sensor_type: self.sensor_type,
                instance: self.instance,
                mul: self.mul,
                sample_us: self.first_us,
                sample_rate_hz: self.sample_rate_hz(),
                x: &self.x[..self.count],
                y: &self.y[..self.count],
                z: &self.z[..self.count],
            },
        );
        self.count = 0;
        ok
    }
}

impl<const RAM_CAP: usize> BlackboxStore<RAM_CAP> {
    /// 写一条 `ISBH` 与其后的若干 `ISBD`（每条 32 样本）。批次序号由 store 统一分配，
    /// 多个采样器之间不会重号。三轴长度取最短者；任一帧被丢弃时返回 `false`。
    pub fn log_isbh_isbd(&mut self, time_us: u64, batch: &ImuBatch<'_>) -> bool {
        let count = batch
            .x
            .len()
            .min(batch.y.len())
            .min(batch.z.len())
            .min(usize::from(u16::MAX));
        if count == 0 {
            return false;
        }
        let batch_seq = self.isb_seq;
        self.isb_seq = self.isb_seq.wrapping_add(1);

        let mut header = [0u8; DF_LEN_ISBH];
        df_encode_isbh(
            &DfIsbh {
                time_us,
                batch_seq,
                sensor_type: batch.sensor_type,
                instance: batch.instance,
                mul: batch.mul,
                sample_count: count as u16,
                sample_us: batch.sample_us,
                sample_rate_hz: batch.sample_rate_hz,
            },
            &mut header,
        );
        let mut ok = self.push_record(&header);

        let mut data = [0u8; DF_LEN_ISBD];
        let blocks = batch.x[..count]
            .chunks(DF_ISBD_SAMPLES)
            .zip(batch.y[..count].chunks(DF_ISBD_SAMPLES))
            .zip(batch.z[..count].chunks(DF_ISBD_SAMPLES));
        for (block, ((x, y), z)) in blocks.enumerate() {
            df_encode_isbd(time_us, batch_seq, block as u16, [x, y, z], &mut data);
            ok &= self.push_record(&data);
        }
        ok
    }

    /// 记录估计器内核的一次输入（`RPKI`）。必须按内核调用顺序写入才能逐位回放。
    pub fn log_rpki(&mut self, rec: &DfRpki) -> bool {
        let mut out = [0u8; DF_LEN_RPKI];
        df_encode_rpki(rec, &mut out);
        self.push_record(&out)
    }

    /// 记录估计器内核输出（`RPKO`）
    pub fn log_rpko(&mut self, rec: &DfRpko) -> bool {
        let mut out = [0u8; DF_LEN_RPKO];
        df_encode_rpko(rec, &mut out);
        self.push_record(&out)
    }
}
