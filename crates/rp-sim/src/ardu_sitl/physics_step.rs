//! 500 Hz 锁步主循环：物理后端推进与传感器融合。

use std::io;

use rp_bus::{ImuFiltered, ImuSample, TimestampUs};
use rp_flight_core::FailsafeAction;
use rp_math::{BodyFrd, EulerRpy, Meters, Mps, Quat, Vec3, WorldNed};

use crate::json_backend::{fdm_to_imu_sample, JsonFdmState};

use super::{ArduSitl, PhysicsBackend, SITL_DT_S, SITL_DT_US, SITL_STEP_HZ};

impl ArduSitl {
    /// 推进一拍 500 Hz（2 ms）完整飞控闭环（物理 -> ESKF -> 模式制导 -> PID -> 分配 -> 遥测 -> 黑匣子）
    pub fn step_once(&mut self) -> io::Result<()> {
        self.sim_time_us = self.sim_time_us.saturating_add(SITL_DT_US);
        self.step_count = self.step_count.saturating_add(1);
        let now = TimestampUs(self.sim_time_us);

        // 1. 推进物理后端（内置 6-DOF 或外部 ArduPilot JSON UDP 9002）
        let raw_imu = self.step_physics(now)?;
        self.bus.imu_raw = raw_imu;

        // 2. 前端低通滤波 + ESKF 预测与多传感器融合
        let filt = self.fuse_sensors(now, &raw_imu);

        self.bus.state = self.eskf.vehicle_state();
        self.bus.rc.timestamp = now;

        // 3. Failsafe 仲裁 + FlightModeManager 制导解算
        let fs_action = if self.is_armed() {
            self.failsafe.evaluate(
                &self.bus.state,
                &self.bus.battery,
                &self.bus.rc,
                &self.params,
                false,
            )
        } else {
            FailsafeAction::None
        };
        let target = self.mode_mgr.update(
            SITL_DT_S,
            self.vehicle,
            &self.bus.rc,
            &self.bus.state,
            &self.params,
            fs_action,
        );
        self.last_target = target;

        // 4. 内环级联 PID + 控制分配 + 安全执行器输出
        self.drive_actuators(now, target, filt);

        // 5. 50 Hz DataFlash `.bin` 黑匣子记录
        self.log_blackbox(target, filt);

        // 6. 20 Hz 基准调度全量 38 种 ArduPilot MAVLink v2 遥测与日志分块流
        if self.step_count.is_multiple_of(25) {
            self.emit_periodic_telemetry();
        }

        Ok(())
    }

    /// 前端低通滤波 + 500 Hz ESKF 预测 + 气压/磁罗盘/GNSS 融合
    fn fuse_sensors(&mut self, now: TimestampUs, raw_imu: &ImuSample) -> ImuFiltered {
        let filt = self.imu_front.process(raw_imu, SITL_DT_S);
        self.bus.imu_filtered = filt;
        self.eskf
            .predict_imu_at(now, SITL_DT_S, filt.gyro, filt.accel);

        // 50 Hz 合成气压计（MS5611 ISA）与三轴磁罗盘（机体 FRD 投影）融合
        if self.step_count.is_multiple_of(10) {
            let rel_alt_m = -self.truth_pos_ned[2];
            self.baro_press_pa = isa_pressure_pa(self.home.alt_m + rel_alt_m);
            let _ = self.eskf.fuse_baro(rel_alt_m, 0.25);

            let truth_q: Quat<BodyFrd, WorldNed> = Quat::from_euler(EulerRpy {
                roll: self.truth_att_rpy[0],
                pitch: self.truth_att_rpy[1],
                yaw: self.truth_att_rpy[2],
            });
            // 标准地磁参考场 [N=25 uT, E=0 uT, D=40 uT] 旋转至机体 FRD
            let mag_ned: Vec3<WorldNed, Meters> = Vec3::new(25.0, 0.0, 40.0);
            let mag_body = truth_q.inverse().transform(mag_ned).raw;
            self.mag_mgauss = [
                (mag_body[0] * 10.0) as i16,
                (mag_body[1] * 10.0) as i16,
                (mag_body[2] * 10.0) as i16,
            ];
            let _ = self
                .eskf
                .fuse_mag(mag_body, self.params.compass_dec_rad, 0.04);
        }

        // 10 Hz 合成 GNSS 3D 位置/速度融合
        if self.step_count.is_multiple_of(50) {
            let gnss_pos = Vec3::<WorldNed, Meters>::new(
                self.truth_pos_ned[0],
                self.truth_pos_ned[1],
                self.truth_pos_ned[2],
            );
            let gnss_vel = Vec3::<WorldNed, Mps>::new(
                self.truth_vel_ned[0],
                self.truth_vel_ned[1],
                self.truth_vel_ned[2],
            );
            let _ = self.eskf.fuse_gnss_pos_vel(gnss_pos, gnss_vel, 0.35, 0.15);
        }
        filt
    }

    fn step_physics(&mut self, now: TimestampUs) -> io::Result<ImuSample> {
        match &mut self.backend {
            PhysicsBackend::Internal(plant) => {
                let imu =
                    plant.step_quad_x_with_drag(&self.bus.actuators.normalized, SITL_DT_S, now);
                let e = plant.att_b2n.to_euler();
                self.truth_pos_ned = plant.pos_ned.raw;
                self.truth_vel_ned = plant.vel_ned.raw;
                self.truth_att_rpy = [e.roll, e.pitch, e.yaw];
                Ok(imu)
            }
            PhysicsBackend::ExternalJson(client) => {
                let st: JsonFdmState = client.step(SITL_STEP_HZ, &self.bus.actuators.pwm_us)?;
                self.truth_pos_ned = st.pos_ned_m;
                self.truth_vel_ned = st.vel_ned_mps;
                self.truth_att_rpy = st.att_rpy_rad;
                Ok(fdm_to_imu_sample(&st, now))
            }
        }
    }
}

/// 国际标准大气（ISA）高度（米）换算绝对气压（Pa）
pub(super) fn isa_pressure_pa(alt_m: f32) -> f32 {
    let clamped = alt_m.clamp(-500.0, 11_000.0);
    101_325.0 * (1.0 - 2.25577e-5 * clamped).powf(5.25588)
}
