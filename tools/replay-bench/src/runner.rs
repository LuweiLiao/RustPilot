//! 离线回放引擎：按时间轴把传感器事件灌入估计器。

use rp_bus::{ImuFiltered, ImuSample, TimestampUs};
use rp_estimator::{
    ComplementaryEstimator, EskfConfig, EskfCore, MultiImuVoter, StateEstimator, VoterConfig,
};
use rp_math::{BodyFrd, EulerRpy, Mps2, RadPerSec, Vec3};

use crate::log::{LogEvent, ParsedLog};
use crate::metrics::ErrorAccumulator;
use crate::report::ReplayReport;
use crate::DEG2RAD;

/// 回放引擎参数配置
#[derive(Clone, Debug)]
pub struct ReplayConfig {
    pub imu_instance: u8,
    pub baro_instance: u8,
    pub mag_instance: u8,
    /// 若日志包含多路 IMU，是否启用 `MultiImuVoter` 三冗余投票
    pub use_multi_imu_voter: bool,
    /// 手动覆盖磁偏角（弧度）；为 `None` 时自动从 `PARM[COMPASS_DEC]` 读取
    pub declination_override_rad: Option<f32>,
    /// 跳过起始预热收敛时间（秒）再统计 RMSE
    pub warmup_s: f32,
    pub baro_r_var: f32,
    pub mag_r_var: f32,
}

impl Default for ReplayConfig {
    fn default() -> Self {
        Self {
            imu_instance: 0,
            baro_instance: 0,
            mag_instance: 0,
            use_multi_imu_voter: false,
            declination_override_rad: None,
            warmup_s: 0.5,
            baro_r_var: 0.25,
            mag_r_var: 0.04,
        }
    }
}

/// 将解析出的 DataFlash 日志流灌入 `EskfCore` 与 `ComplementaryEstimator` 并输出精度报告
pub fn run_replay(log: &ParsedLog, cfg: &ReplayConfig) -> ReplayReport {
    let decl_rad = cfg
        .declination_override_rad
        .or_else(|| log.params.get("COMPASS_DEC").copied())
        .unwrap_or(0.0);

    let mut eskf = EskfCore::new(EskfConfig::default());
    let mut comp = ComplementaryEstimator::new();
    let mut voter = MultiImuVoter::new(VoterConfig::default());

    let mut first_time_us: Option<u64> = None;
    let mut last_time_us: u64 = 0;
    let mut last_imu_us: Option<u64> = None;
    let mut comp_last_euler = EulerRpy::default();

    // 若日志存在参考真值，且无磁罗盘记录，在首帧参考出现时对齐不可观的初始航向基准
    let has_mag = log.counts.mag > 0;
    let mut aligned_yaw_once = false;
    let mut eskf_acc = ErrorAccumulator::default();
    let mut comp_acc = ErrorAccumulator::default();

    let warmup_us = (cfg.warmup_s.max(0.0) * 1e6) as u64;

    for ev in &log.events {
        let ev_time = match ev {
            LogEvent::Imu { time_us, .. }
            | LogEvent::Baro { time_us, .. }
            | LogEvent::Mag { time_us, .. }
            | LogEvent::Att { time_us, .. }
            | LogEvent::Xkf1 { time_us, .. }
            | LogEvent::Parm { time_us, .. } => *time_us,
            // 互补/15 态基准不使用这些记录
            LogEvent::Gps(_) | LogEvent::Rpki(_) | LogEvent::Rpko(_) => continue,
        };
        if ev_time > 0 {
            if first_time_us.is_none() {
                first_time_us = Some(ev_time);
            }
            if ev_time > last_time_us {
                last_time_us = ev_time;
            }
        }

        match *ev {
            LogEvent::Imu {
                time_us,
                instance,
                gyro_rad_s,
                accel_mps2,
            } => {
                let sample = ImuSample {
                    imu_id: instance,
                    sample_time: TimestampUs(time_us),
                    gyro: Vec3::<BodyFrd, RadPerSec>::new(
                        gyro_rad_s[0],
                        gyro_rad_s[1],
                        gyro_rad_s[2],
                    ),
                    accel: Vec3::<BodyFrd, Mps2>::new(accel_mps2[0], accel_mps2[1], accel_mps2[2]),
                    temp_c: 35.0,
                    accel_clipped: false,
                };

                let selected = if cfg.use_multi_imu_voter {
                    voter.push_sample(sample);
                    if instance != cfg.imu_instance {
                        continue;
                    }
                    voter.vote(TimestampUs(time_us)).sample
                } else {
                    if instance != cfg.imu_instance {
                        continue;
                    }
                    sample
                };

                let dt_s = match last_imu_us {
                    Some(prev) if time_us > prev => ((time_us - prev) as f32) * 1e-6,
                    _ => 0.005,
                };
                last_imu_us = Some(time_us);

                if (0.0002..=0.1).contains(&dt_s) {
                    eskf.predict_imu_at(TimestampUs(time_us), dt_s, selected.gyro, selected.accel);
                    let filt = ImuFiltered {
                        sample_time: TimestampUs(time_us),
                        gyro: selected.gyro,
                        accel: selected.accel,
                        delta_angle_rad: [
                            selected.gyro.x() * dt_s,
                            selected.gyro.y() * dt_s,
                            selected.gyro.z() * dt_s,
                        ],
                        delta_vel_mps: [
                            selected.accel.x() * dt_s,
                            selected.accel.y() * dt_s,
                            selected.accel.z() * dt_s,
                        ],
                        delta_dt_s: dt_s,
                        healthy: true,
                    };
                    comp_last_euler = comp.update_imu(&filt, dt_s).att_b2n.to_euler();
                }
            }
            LogEvent::Baro {
                instance, alt_m, ..
            } => {
                if instance == cfg.baro_instance {
                    let _ = eskf.fuse_baro(alt_m, cfg.baro_r_var);
                }
            }
            LogEvent::Mag {
                instance, mag_ut, ..
            } => {
                if instance == cfg.mag_instance {
                    let _ = eskf.fuse_mag(mag_ut, decl_rad, cfg.mag_r_var);
                }
            }
            LogEvent::Att {
                time_us,
                roll_deg,
                pitch_deg,
                yaw_deg,
                ..
            } => {
                if !aligned_yaw_once {
                    aligned_yaw_once = true;
                    let init_rpy = EulerRpy {
                        roll: roll_deg * DEG2RAD,
                        pitch: pitch_deg * DEG2RAD,
                        yaw: yaw_deg * DEG2RAD,
                    };
                    comp.set_initial_euler(init_rpy);
                    if !has_mag {
                        eskf.set_initial_euler(init_rpy);
                    }
                }
                let start = first_time_us.unwrap_or(0);
                if time_us.saturating_sub(start) >= warmup_us && last_imu_us.is_some() {
                    eskf_acc.push_att(eskf.euler(), roll_deg, pitch_deg, yaw_deg);
                    comp_acc.push_att(comp_last_euler, roll_deg, pitch_deg, yaw_deg);
                }
            }
            LogEvent::Xkf1 {
                time_us,
                core,
                roll_deg,
                pitch_deg,
                yaw_deg,
                pd,
                ..
            } => {
                if core != 0 {
                    continue;
                }
                if !aligned_yaw_once {
                    aligned_yaw_once = true;
                    let init_rpy = EulerRpy {
                        roll: roll_deg * DEG2RAD,
                        pitch: pitch_deg * DEG2RAD,
                        yaw: yaw_deg * DEG2RAD,
                    };
                    comp.set_initial_euler(init_rpy);
                    if !has_mag {
                        eskf.set_initial_euler(init_rpy);
                    }
                }
                let start = first_time_us.unwrap_or(0);
                if time_us.saturating_sub(start) >= warmup_us && last_imu_us.is_some() {
                    // 若日志无 ATT 则用 XKF1 评估姿态；始终用 XKF1 (-PD) 评估高度精度
                    if log.counts.att == 0 {
                        eskf_acc.push_att(eskf.euler(), roll_deg, pitch_deg, yaw_deg);
                        comp_acc.push_att(comp_last_euler, roll_deg, pitch_deg, yaw_deg);
                    }
                    eskf_acc.push_alt(eskf.altitude_m(), -pd);
                }
            }
            LogEvent::Parm { .. } | LogEvent::Gps(_) | LogEvent::Rpki(_) | LogEvent::Rpko(_) => {}
        }
    }

    let duration_s = match first_time_us {
        Some(t0) if last_time_us >= t0 => ((last_time_us - t0) as f32) * 1e-6,
        _ => 0.0,
    };

    ReplayReport {
        duration_s,
        declination_rad: decl_rad,
        eskf_metrics: eskf_acc.finalize(),
        comp_metrics: comp_acc.finalize(),
        eskf_stats: eskf.stats(),
        voter_switch_count: voter.switch_count(),
    }
}
