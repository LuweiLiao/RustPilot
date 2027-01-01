//! ESKF 内部 3×3 矩阵与李群 SO(3) 数学辅助函数。

use rp_math::Quat;

#[inline]
pub(crate) fn quat_to_dcm<From, To>(q: &Quat<From, To>) -> [[f32; 3]; 3] {
    let [w, x, y, z] = q.wxyz;
    let xx = x * x;
    let yy = y * y;
    let zz = z * z;
    let xy = x * y;
    let xz = x * z;
    let yz = y * z;
    let wx = w * x;
    let wy = w * y;
    let wz = w * z;

    [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]
}

#[inline(always)]
pub(crate) fn skew3(v: [f32; 3]) -> [[f32; 3]; 3] {
    [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]
}

#[inline(always)]
pub(crate) fn mat3_mul_vec3(m: &[[f32; 3]; 3], v: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

#[inline]
pub(crate) fn mat3_mul(a: &[[f32; 3]; 3], b: &[[f32; 3]; 3]) -> [[f32; 3]; 3] {
    let mut c = [[0.0f32; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    c
}

/// 罗德里格斯公式：SO(3) 指数映射 $\exp([\boldsymbol{\phi}]_\times)$
#[inline]
pub(crate) fn exp_so3(phi: [f32; 3]) -> [[f32; 3]; 3] {
    let theta_sq = phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2];
    let k = skew3(phi);
    let k2 = mat3_mul(&k, &k);
    let (a, b) = if theta_sq > 1e-8 {
        let theta = libm::sqrtf(theta_sq);
        let (s, c) = libm::sincosf(theta);
        (s / theta, (1.0 - c) / theta_sq)
    } else {
        (1.0 - theta_sq / 6.0, 0.5 - theta_sq / 24.0)
    };
    let mut r = [[0.0f32; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let eye = if i == j { 1.0 } else { 0.0 };
            r[i][j] = eye + a * k[i][j] + b * k2[i][j];
        }
    }
    r
}
