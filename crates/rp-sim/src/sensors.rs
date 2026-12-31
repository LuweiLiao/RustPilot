//! 合成 IMU 传感器读数。

use rp_bus::{ImuSample, TimestampUs};
use rp_math::{BodyFrd, Mps2, Vec3, WorldNed};

use crate::RigidBodyPlant;

impl RigidBodyPlant {
    /// 由当前刚体状态生成合成 IMU 读数
    pub(crate) fn sense_imu(
        &self,
        total_thrust_n: f32,
        thrust_body: Vec3<BodyFrd, Mps2>,
        now: TimestampUs,
        temp_c: f32,
    ) -> ImuSample {
        // 加速度计测量机体比力（当平放地面支撑时比力为 -g）
        let on_ground = self.pos_ned.z() >= -1e-4 && total_thrust_n < self.mass_kg * 9.80665;
        let measured_specific_body = if on_ground {
            self.att_b2n
                .inverse()
                .transform(Vec3::<WorldNed, Mps2>::new(0.0, 0.0, -9.80665))
        } else {
            thrust_body
        };

        ImuSample {
            imu_id: 0,
            sample_time: now,
            gyro: self.omega_body,
            accel: measured_specific_body,
            temp_c,
            accel_clipped: false,
        }
    }
}
