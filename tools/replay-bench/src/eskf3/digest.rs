//! 轨迹摘要：对每一步量化后的状态做 SHA-256。

use rp_ap_compat::mavlink_signing::Sha256;
use rp_ap_compat::DfRpko;

/// 量化步长的倒数（1e-6 rad / m / m·s⁻¹）
const SCALE: f64 = 1e6;

fn quantize(v: f32) -> i64 {
    if v.is_finite() {
        (f64::from(v) * SCALE).round() as i64
    } else {
        // 发散必须在摘要里可见，不能与 0 混同
        i64::MIN
    }
}

#[derive(Default)]
pub(crate) struct TrajectoryDigest {
    sha: Sha256,
}

impl TrajectoryDigest {
    pub(crate) fn push(&mut self, s: &DfRpko) {
        self.sha.update(&s.time_us.to_le_bytes());
        let values = s
            .rpy_rad
            .iter()
            .chain(&s.pos_ned)
            .chain(&s.vel_ned)
            .chain(&s.wind_ne)
            .chain(core::iter::once(&s.terrain_m));
        for &v in values {
            self.sha.update(&quantize(v).to_le_bytes());
        }
    }

    pub(crate) fn finish_hex(self) -> String {
        self.sha
            .finalize()
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect()
    }
}

/// 逐位比较两份状态（不比较时间戳）
pub(crate) fn same_bits(a: &DfRpko, b: &DfRpko) -> bool {
    let bits = |s: &DfRpko| {
        let mut out = [0u32; 12];
        let values = s
            .rpy_rad
            .iter()
            .chain(&s.pos_ned)
            .chain(&s.vel_ned)
            .chain(&s.wind_ne)
            .chain(core::iter::once(&s.terrain_m));
        for (slot, v) in out.iter_mut().zip(values) {
            *slot = v.to_bits();
        }
        out
    };
    a.lane == b.lane && bits(a) == bits(b)
}
