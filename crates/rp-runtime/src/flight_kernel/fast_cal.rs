//! Fast loop sensor calibration: command handling and sample capture.

use super::{FastLoopKernel, FastLoopOutput};
use crate::state::{cal_data_from_params, CalCommand, CalEvent};
use rp_estimator::{GyroCalStatus, PerImuCalibration};

impl FastLoopKernel {
    pub fn handle_cal_command(&mut self, cmd: CalCommand) -> Option<CalEvent> {
        match cmd {
            CalCommand::Gyro => {
                self.gyro_cal.start(1024, 0.05);
                self.gyro_cal_active = true;
                Some(CalEvent::StatusMsg("Gyro calibration started"))
            }
            CalCommand::AccelStart => {
                self.accel_cal.start();
                self.accel_6pt_active = true;
                self.accel_simple_active = false;
                self.accel_face = rp_estimator::AccelFace::from_index(0);
                Some(CalEvent::AccelFacePrompt(self.accel_face.unwrap()))
            }
            CalCommand::AccelFace(face) => {
                self.accel_6pt_active = true;
                self.accel_face = Some(face);
                Some(CalEvent::AccelFacePrompt(face))
            }
            CalCommand::AccelSimple => {
                self.accel_simple_active = true;
                self.accel_6pt_active = false;
                self.accel_simple_sum = [0.0; 3];
                self.accel_simple_cnt = 0;
                Some(CalEvent::StatusMsg(
                    "Simple accelerometer calibration started",
                ))
            }
            CalCommand::BaroZero | CalCommand::Cancel => {
                self.gyro_cal.cancel();
                self.accel_cal.cancel();
                self.gyro_cal_active = false;
                self.accel_6pt_active = false;
                self.accel_simple_active = false;
                self.accel_face = None;
                Some(CalEvent::StatusMsg("Calibration cancelled"))
            }
        }
    }

    /// Advances whichever calibration is running with this tick's voted sample.
    #[allow(clippy::needless_range_loop)]
    pub(super) fn update_calibrations(
        &mut self,
        raw_g: [f32; 3],
        raw_a: [f32; 3],
        out: &mut FastLoopOutput,
    ) {
        if self.gyro_cal_active {
            if let GyroCalStatus::Done(b) = self.gyro_cal.push_sample(raw_g, raw_a) {
                self.gyro_cal_active = false;
                let mut d = cal_data_from_params(&self.params);
                d.gyro_offset_rad_s = b;
                self.per_imu_cal = PerImuCalibration::new(d);
                out.cal_event = Some(CalEvent::GyroDone(b));
            }
        }
        if self.accel_6pt_active {
            if let Some(face) = self.accel_face {
                if self.accel_cal.capture_face_sample(face, raw_a) {
                    if self.accel_cal.all_faces_captured() {
                        if let Ok(res) = self.accel_cal.solve() {
                            let mut d = cal_data_from_params(&self.params);
                            d.apply_accel_result(res);
                            self.per_imu_cal = PerImuCalibration::new(d);
                            out.cal_event =
                                Some(CalEvent::AccelSolveFaces(core::array::from_fn(|n| {
                                    self.accel_cal
                                        .face_average(
                                            rp_estimator::AccelFace::from_index(n as u8).unwrap(),
                                        )
                                        .unwrap_or([0.0; 3])
                                })));
                        } else {
                            out.cal_event = Some(CalEvent::Failed("Accelerometer solve failed"));
                        }
                        self.accel_6pt_active = false;
                        self.accel_cal.cancel();
                        self.accel_face = None;
                    } else if let Some(next) = (0u8..6)
                        .filter_map(rp_estimator::AccelFace::from_index)
                        .find(|f| !self.accel_cal.is_face_captured(*f))
                    {
                        self.accel_face = Some(next);
                        out.cal_event = Some(CalEvent::AccelFacePrompt(next));
                    }
                }
            }
        }
        if self.accel_simple_active {
            for n in 0..3 {
                self.accel_simple_sum[n] += raw_a[n] as f64;
            }
            self.accel_simple_cnt += 1;
            if self.accel_simple_cnt >= 512 {
                let inv = 1.0 / (self.accel_simple_cnt as f64);
                let res = rp_estimator::AccelCalResult {
                    offset_mps2: [
                        (self.accel_simple_sum[0] * inv) as f32,
                        (self.accel_simple_sum[1] * inv) as f32,
                        (self.accel_simple_sum[2] * inv) as f32 + 9.80665,
                    ],
                    scale: [1.0; 3],
                    rms_error_mps2: 0.0,
                };
                let mut d = cal_data_from_params(&self.params);
                d.apply_accel_result(res);
                self.per_imu_cal = PerImuCalibration::new(d);
                self.accel_simple_active = false;
                out.cal_event = Some(CalEvent::AccelSimpleDone(res));
            }
        }
    }
}
