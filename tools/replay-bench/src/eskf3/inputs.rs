//! 把日志事件转换为 EKF3 内核输入序列（`DfRpki`）。
//!
//! 日志含 `RPKI` 时原样使用（逐位回放）；否则由 `IMU`/`BARO`/`MAG`/`GPS` 记录合成，
//! 延迟观测的 `obs_us` 取记录时间戳。

use rp_ap_compat::{
    DfRpki, DfRpko, DF_RPKI_BARO, DF_RPKI_GNSS, DF_RPKI_IMU, DF_RPKI_INIT_EULER, DF_RPKI_MAG,
};

use crate::log::{GpsFix, LogEvent, ParsedLog};
use crate::runner::ReplayConfig;
use crate::DEG2RAD;

const EARTH_RADIUS_M: f64 = 6_378_137.0;
/// 无航向时，低于该地速的首个定位可按静止融合
const STATIONARY_SPEED_MPS: f32 = 0.3;
const GNSS_POS_VAR: f32 = 1.0;
const GNSS_VEL_VAR: f32 = 0.25;

/// 回放序列中的一项：内核输入，或日志里记录的内核输出（用于逐位比对）
#[derive(Copy, Clone, Debug)]
pub(crate) enum Step {
    Input(DfRpki),
    Expect(DfRpko),
}

/// GNSS 局部原点与上一点，用于 NED 换算和推算水平速度方向
#[derive(Default)]
struct GnssTrack {
    origin: Option<(f64, f64, f64)>,
    last_ne: [f32; 2],
}

impl GnssTrack {
    fn convert(&mut self, fix: &GpsFix) -> Option<DfRpki> {
        if fix.status < 3 {
            return None;
        }
        let first = self.origin.is_none();
        let (lat0, lng0, alt0) = *self
            .origin
            .get_or_insert((fix.lat_deg, fix.lng_deg, fix.alt_m));
        let scale = EARTH_RADIUS_M * core::f64::consts::PI / 180.0;
        let north = ((fix.lat_deg - lat0) * scale) as f32;
        let east = ((fix.lng_deg - lng0) * scale * lat0.to_radians().cos()) as f32;
        let down = (alt0 - fix.alt_m) as f32;

        let (dn, de) = (north - self.last_ne[0], east - self.last_ne[1]);
        self.last_ne = [north, east];
        // `sqrt` 由 IEEE 754 规定舍入，跨平台结果一致（`hypot` 不保证）
        let dist = (dn * dn + de * de).sqrt();
        let (vn, ve) = if let Some(course) = fix.course_deg {
            let c = course * DEG2RAD;
            (fix.speed_mps * c.cos(), fix.speed_mps * c.sin())
        } else if fix.speed_mps < STATIONARY_SPEED_MPS {
            (0.0, 0.0)
        } else if !first && dist > 0.0 {
            (fix.speed_mps * dn / dist, fix.speed_mps * de / dist)
        } else {
            // 速度方向未知，不融合这一帧
            return None;
        };
        Some(DfRpki {
            time_us: fix.time_us,
            kind: DF_RPKI_GNSS,
            instance: 0,
            obs_us: fix.time_us,
            v: [north, east, down, vn, ve, fix.vz_mps],
            r: [GNSS_POS_VAR, GNSS_VEL_VAR],
        })
    }
}

fn input(time_us: u64, kind: u8, instance: u8, v: &[f32], r: [f32; 2]) -> Step {
    let mut values = [0.0; 6];
    values[..v.len()].copy_from_slice(v);
    Step::Input(DfRpki {
        time_us,
        kind,
        instance,
        obs_us: time_us,
        v: values,
        r,
    })
}

/// 生成回放序列；第二个返回值表示是否直接来自 `RPKI`
pub(crate) fn build_steps(log: &ParsedLog, cfg: &ReplayConfig) -> (Vec<Step>, bool) {
    if log.counts.rpki > 0 {
        let steps = log
            .events
            .iter()
            .filter_map(|e| match *e {
                LogEvent::Rpki(rec) => Some(Step::Input(rec)),
                LogEvent::Rpko(rec) => Some(Step::Expect(rec)),
                _ => None,
            })
            .collect();
        return (steps, true);
    }

    let decl = cfg
        .declination_override_rad
        .or_else(|| log.params.get("COMPASS_DEC").copied())
        .unwrap_or(0.0);
    let mut steps = Vec::new();
    let mut last_imu_us = [None::<u64>; 256];
    let mut gnss = GnssTrack::default();
    let mut aligned = log.counts.mag > 0;
    for ev in &log.events {
        match *ev {
            LogEvent::Imu {
                time_us,
                instance,
                gyro_rad_s: g,
                accel_mps2: a,
            } => {
                let slot = &mut last_imu_us[usize::from(instance)];
                let dt = match *slot {
                    Some(prev) if time_us > prev => (time_us - prev) as f32 * 1e-6,
                    _ => 0.005,
                };
                *slot = Some(time_us);
                if (0.0002..=0.1).contains(&dt) {
                    let v = [g[0], g[1], g[2], a[0], a[1], a[2]];
                    steps.push(input(time_us, DF_RPKI_IMU, instance, &v, [dt, 1.0]));
                }
            }
            LogEvent::Baro {
                time_us,
                instance,
                alt_m,
                ..
            } if instance == cfg.baro_instance => {
                let r = [cfg.baro_r_var, 0.0];
                steps.push(input(time_us, DF_RPKI_BARO, instance, &[alt_m], r));
            }
            LogEvent::Mag {
                time_us,
                instance,
                mag_ut: m,
            } if instance == cfg.mag_instance => {
                let r = [cfg.mag_r_var, 0.0];
                let v = [m[0], m[1], m[2], decl];
                steps.push(input(time_us, DF_RPKI_MAG, instance, &v, r));
            }
            LogEvent::Gps(ref fix) => {
                steps.extend(gnss.convert(fix).map(Step::Input));
            }
            // 无磁罗盘时航向不可观，用首条 ATT 对齐
            LogEvent::Att {
                time_us,
                roll_deg,
                pitch_deg,
                yaw_deg,
                ..
            } if !aligned => {
                aligned = true;
                let v = [roll_deg * DEG2RAD, pitch_deg * DEG2RAD, yaw_deg * DEG2RAD];
                steps.push(input(time_us, DF_RPKI_INIT_EULER, 0, &v, [0.0; 2]));
            }
            _ => {}
        }
    }
    (steps, false)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gps_without_course_takes_velocity_direction_from_position_delta() {
        let mut track = GnssTrack::default();
        let mut fix = GpsFix {
            time_us: 1,
            status: 3,
            lat_deg: 31.0,
            lng_deg: 121.0,
            alt_m: 10.0,
            speed_mps: 5.0,
            course_deg: None,
            vz_mps: 0.0,
        };
        // 首帧在运动中且方向未知，只建立原点
        assert!(track.convert(&fix).is_none());
        fix.lat_deg += 1e-5;
        fix.alt_m = 12.0;
        let rec = track.convert(&fix).expect("second fix");
        assert!((rec.v[0] - 1.113).abs() < 0.01, "north {}", rec.v[0]);
        assert_eq!((rec.v[1], rec.v[2]), (0.0, -2.0));
        assert_eq!((rec.v[3], rec.v[4]), (5.0, 0.0));
        fix.course_deg = Some(90.0);
        let rec = track.convert(&fix).expect("course fix");
        assert!(rec.v[3].abs() < 1e-5 && (rec.v[4] - 5.0).abs() < 1e-5);
        fix.status = 2;
        assert!(track.convert(&fix).is_none());
    }
}
