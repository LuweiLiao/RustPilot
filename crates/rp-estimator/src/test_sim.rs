//! 单元测试共用的真值运动学仿真器（刚体姿态/速度/位置 + 理想 IMU 比力/角速率生成 + 确定性噪声）。

use rp_bus::{ImuFiltered, TimestampUs};
use rp_math::{BodyFrd, EulerRpy, Meters, Mps, Mps2, Quat, RadPerSec, Vec3, WorldNed};

use crate::eskf::GRAVITY_MSS;

pub const DEG2RAD: f32 = core::f32::consts::PI / 180.0;
pub const RAD2DEG: f32 = 180.0 / core::f32::consts::PI;

/// 确定性线性同余伪随机数（近似零均值高斯：12 个均匀数求和）
#[derive(Clone, Debug)]
pub struct Lcg(u64);

impl Lcg {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(6364136223846793005).wrapping_add(1))
    }

    fn uniform(&mut self) -> f32 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 40) as f32) / ((1u64 << 24) as f32)
    }

    pub fn gauss(&mut self, std: f32) -> f32 {
        let s: f32 = (0..12).map(|_| self.uniform()).sum();
        (s - 6.0) * std
    }

    pub fn vec3(&mut self, std: f32) -> [f32; 3] {
        [self.gauss(std), self.gauss(std), self.gauss(std)]
    }
}

/// 真值刚体状态
#[derive(Clone, Debug)]
pub struct Truth {
    pub t_us: u64,
    pub att: Quat<BodyFrd, WorldNed>,
    pub vel: [f32; 3],
    pub pos: [f32; 3],
    pub omega_body: [f32; 3],
    pub accel_ned: [f32; 3],
}

impl Truth {
    pub fn new(rpy: EulerRpy, pos: [f32; 3], vel: [f32; 3]) -> Self {
        Self {
            t_us: 0,
            att: Quat::from_euler(rpy),
            vel,
            pos,
            omega_body: [0.0; 3],
            accel_ned: [0.0; 3],
        }
    }

    /// 以给定机体角速率和 NED 运动加速度推进一步（梯形位置积分）
    pub fn step(&mut self, dt: f32, omega_body: [f32; 3], accel_ned: [f32; 3]) {
        self.omega_body = omega_body;
        self.accel_ned = accel_ned;
        for ((p, v), a) in self.pos.iter_mut().zip(self.vel.iter_mut()).zip(accel_ned) {
            *p += *v * dt + 0.5 * a * dt * dt;
            *v += a * dt;
        }
        let w = omega_body;
        self.att = self
            .att
            .integrate_body_rate(Vec3::new(w[0], w[1], w[2]), dt);
        self.t_us += (dt * 1e6) as u64;
    }

    pub fn timestamp(&self) -> TimestampUs {
        TimestampUs(self.t_us)
    }

    /// 机体系比力 $f_b = R^T(a - g)$
    pub fn specific_force(&self) -> [f32; 3] {
        let a = self.accel_ned;
        let f: Vec3<WorldNed, Mps2> = Vec3::new(a[0], a[1], a[2] - GRAVITY_MSS);
        self.att.inverse().transform(f).raw
    }

    pub fn pos_vec(&self) -> Vec3<WorldNed, Meters> {
        Vec3::new(self.pos[0], self.pos[1], self.pos[2])
    }

    pub fn vel_vec(&self) -> Vec3<WorldNed, Mps> {
        Vec3::new(self.vel[0], self.vel[1], self.vel[2])
    }

    /// 机体系下的地磁场测量（含机体硬铁 `mag_body`）
    pub fn mag_body(&self, earth_ned: [f32; 3], mag_body: [f32; 3]) -> [f32; 3] {
        let e: Vec3<WorldNed, Mps2> = Vec3::new(earth_ned[0], earth_ned[1], earth_ned[2]);
        let m = self.att.inverse().transform(e).raw;
        [m[0] + mag_body[0], m[1] + mag_body[1], m[2] + mag_body[2]]
    }

    /// 机体系速度 $R^T v$
    pub fn vel_body(&self) -> [f32; 3] {
        self.att.inverse().transform(self.vel_vec()).raw
    }

    /// 生成 IMU 样本（附加陀螺零偏、陀螺/加计白噪声）
    pub fn imu(
        &self,
        dt: f32,
        gyro_bias: [f32; 3],
        rng: &mut Lcg,
        noise: (f32, f32),
    ) -> ImuFiltered {
        let f = self.specific_force();
        let gn = rng.vec3(noise.0);
        let an = rng.vec3(noise.1);
        let g = [
            self.omega_body[0] + gyro_bias[0] + gn[0],
            self.omega_body[1] + gyro_bias[1] + gn[1],
            self.omega_body[2] + gyro_bias[2] + gn[2],
        ];
        let a = [f[0] + an[0], f[1] + an[1], f[2] + an[2]];
        ImuFiltered {
            sample_time: self.timestamp(),
            gyro: Vec3::<BodyFrd, RadPerSec>::new(g[0], g[1], g[2]),
            accel: Vec3::<BodyFrd, Mps2>::new(a[0], a[1], a[2]),
            delta_angle_rad: [g[0] * dt, g[1] * dt, g[2] * dt],
            delta_vel_mps: [a[0] * dt, a[1] * dt, a[2] * dt],
            delta_dt_s: dt,
            healthy: true,
        }
    }

    /// 估计姿态与真值姿态的测地夹角（度）
    pub fn att_err_deg(&self, est: Quat<BodyFrd, WorldNed>) -> f32 {
        self.att.angle_to(est) * RAD2DEG
    }
}

/// 三元组 RMS 累加器
#[derive(Default, Clone, Debug)]
pub struct Rms {
    sum_sq: f32,
    n: u32,
    pub max: f32,
}

impl Rms {
    pub fn push(&mut self, e: f32) {
        self.sum_sq += e * e;
        self.n += 1;
        self.max = self.max.max(libm::fabsf(e));
    }

    pub fn rms(&self) -> f32 {
        if self.n == 0 {
            0.0
        } else {
            libm::sqrtf(self.sum_sq / self.n as f32)
        }
    }
}

pub fn norm3(a: [f32; 3], b: [f32; 3]) -> f32 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    libm::sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
}
