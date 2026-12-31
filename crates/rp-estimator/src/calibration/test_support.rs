//! 标定单元测试共用的确定性伪随机数与三维旋转辅助。

/// 确定性 32-bit LCG 伪随机数发生器（零外部依赖）
pub(super) struct TestRng(u64);

impl TestRng {
    pub(super) fn new(seed: u64) -> Self {
        Self(seed)
    }

    pub(super) fn next_f32(&mut self) -> f32 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let bits = ((self.0 >> 40) as u32) as f32;
        (bits / 16_777_216.0) * 2.0 - 1.0
    }
}

pub(super) fn rotate_xyz(v: [f64; 3], rx_deg: f64, ry_deg: f64, rz_deg: f64) -> [f64; 3] {
    let deg2rad = core::f64::consts::PI / 180.0;
    let (sx, cx) = (libm::sin(rx_deg * deg2rad), libm::cos(rx_deg * deg2rad));
    let (sy, cy) = (libm::sin(ry_deg * deg2rad), libm::cos(ry_deg * deg2rad));
    let (sz, cz) = (libm::sin(rz_deg * deg2rad), libm::cos(rz_deg * deg2rad));

    // Rx
    let x1 = v[0];
    let y1 = cx * v[1] - sx * v[2];
    let z1 = sx * v[1] + cx * v[2];
    // Ry
    let x2 = cy * x1 + sy * z1;
    let y2 = y1;
    let z2 = -sy * x1 + cy * z1;
    // Rz
    [cz * x2 - sz * y2, sz * x2 + cz * y2, z2]
}
