//! 时间对齐延迟融合与输出预测器的定量验证。

use super::*;
use crate::test_sim::{norm3, Lcg, Rms, Truth};
use crate::StateEstimator;

const DT: f32 = 0.005;
const GNSS_DELAY_US: u64 = 150_000;

/// 机动轨迹：北向 ±4 m/s² 正弦加速 + 东向 2.5 m/s² 方波加速，机体保持水平
fn maneuver_accel(t: f32) -> [f32; 3] {
    let east = if libm::sinf(0.6 * t) >= 0.0 {
        2.5
    } else {
        -2.5
    };
    [4.0 * libm::sinf(0.9 * t), east, 0.0]
}

struct RunResult {
    pos: Rms,
    vel: Rms,
    out_pos: Rms,
    out_vel: Rms,
    max_out_vel_jump: f32,
    accepted: u32,
}

/// 运行 30 s 机动飞行，GNSS 10 Hz、滞后 150 ms；`aligned` 选择时间对齐融合或朴素融合
fn run(aligned: bool) -> RunResult {
    let mut eskf = EskfCore::new(EskfConfig::default());
    let mut truth = Truth::new(EulerRpy::default(), [0.0; 3], [0.0; 3]);
    let mut rng = Lcg::new(7);
    let mut gnss_hist: [(u64, [f32; 3], [f32; 3]); 64] = [(0, [0.0; 3], [0.0; 3]); 64];
    let mut res = RunResult {
        pos: Rms::default(),
        vel: Rms::default(),
        out_pos: Rms::default(),
        out_vel: Rms::default(),
        max_out_vel_jump: 0.0,
        accepted: 0,
    };
    let mut prev_out_vel = [0.0f32; 3];
    let mut prev_true_vel = [0.0f32; 3];
    for step in 0..6000u32 {
        let t = step as f32 * DT;
        truth.step(DT, [0.0; 3], maneuver_accel(t));
        let imu = truth.imu(DT, [0.0; 3], &mut rng, (0.002, 0.03));
        let _ = eskf.update_imu(&imu, DT);
        // GNSS 在 truth 时刻采样，150 ms 后才到达
        if step % 20 == 0 {
            gnss_hist[(step / 20) as usize % 64] = (truth.t_us, truth.pos, truth.vel);
        }
        if step % 20 == 0 && truth.t_us >= GNSS_DELAY_US {
            let lag_steps = (GNSS_DELAY_US / 5_000) as u32;
            let (t_obs, p, v) = gnss_hist[((step - lag_steps) / 20) as usize % 64];
            let p_meas = Vec3::new(p[0], p[1], p[2]);
            let v_meas = Vec3::new(v[0], v[1], v[2]);
            let st = if aligned {
                eskf.fuse_gnss_pos_vel_at(TimestampUs(t_obs), p_meas, v_meas, 0.25, 0.04)
            } else {
                eskf.fuse_gnss_pos_vel(p_meas, v_meas, 0.25, 0.04)
            };
            if st.is_accepted() {
                res.accepted += 1;
            }
        }
        if t > 5.0 {
            res.pos.push(norm3(eskf.position_ned().raw, truth.pos));
            res.vel.push(norm3(eskf.velocity_ned().raw, truth.vel));
            let out = eskf.output_vehicle_state();
            res.out_pos.push(norm3(out.pos_ned.raw, truth.pos));
            res.out_vel.push(norm3(out.vel_ned.raw, truth.vel));
            // 输出速度相邻两拍的跳变（扣除真值运动）
            let jump = norm3(
                [
                    out.vel_ned.raw[0] - prev_out_vel[0],
                    out.vel_ned.raw[1] - prev_out_vel[1],
                    out.vel_ned.raw[2] - prev_out_vel[2],
                ],
                [
                    truth.vel[0] - prev_true_vel[0],
                    truth.vel[1] - prev_true_vel[1],
                    truth.vel[2] - prev_true_vel[2],
                ],
            );
            res.max_out_vel_jump = res.max_out_vel_jump.max(jump);
        }
        prev_out_vel = eskf.output_vehicle_state().vel_ned.raw;
        prev_true_vel = truth.vel;
    }
    res
}

#[test]
fn delayed_gnss_fusion_eliminates_lag_error_during_accelerating_flight() {
    let naive = run(false);
    let aligned = run(true);
    std::println!(
        "[delayed-gnss] naive: pos_rms={:.3} m (max {:.3}), vel_rms={:.3} m/s (max {:.3}), accepted={}",
        naive.pos.rms(),
        naive.pos.max,
        naive.vel.rms(),
        naive.vel.max,
        naive.accepted
    );
    std::println!(
        "[delayed-gnss] aligned: pos_rms={:.3} m (max {:.3}), vel_rms={:.3} m/s (max {:.3}), accepted={}",
        aligned.pos.rms(),
        aligned.pos.max,
        aligned.vel.rms(),
        aligned.vel.max,
        aligned.accepted
    );
    std::println!(
        "[delayed-gnss] output predictor: pos_rms={:.3} m, vel_rms={:.3} m/s, max_vel_step={:.4} m/s",
        aligned.out_pos.rms(),
        aligned.out_vel.rms(),
        aligned.max_out_vel_jump
    );
    assert!(aligned.accepted > 250, "aligned fusion rejected too often");
    assert!(
        aligned.pos.rms() < 0.35 * naive.pos.rms(),
        "aligned pos rms {} not << naive {}",
        aligned.pos.rms(),
        naive.pos.rms()
    );
    assert!(
        aligned.vel.rms() < 0.35 * naive.vel.rms(),
        "aligned vel rms {} not << naive {}",
        aligned.vel.rms(),
        naive.vel.rms()
    );
    assert!(aligned.pos.max < 0.5 * naive.pos.max);
    assert!(
        aligned.pos.rms() < 0.25,
        "aligned pos rms {}",
        aligned.pos.rms()
    );
    assert!(
        aligned.vel.rms() < 0.15,
        "aligned vel rms {}",
        aligned.vel.rms()
    );
    // 输出预测器：精度与滤波器相当，且无 10 Hz 融合阶跃
    assert!(aligned.out_pos.rms() < 0.3);
    assert!(aligned.out_vel.rms() < 0.2);
    assert!(
        aligned.max_out_vel_jump < 0.05,
        "output jump {}",
        aligned.max_out_vel_jump
    );
}

#[test]
fn delay_buffer_interpolates_and_falls_back_safely() {
    let mut buf: DelayBuffer<8> = DelayBuffer::new();
    let head = DelayedStateSnapshot {
        timestamp: TimestampUs(200_000),
        pos_ned: Vec3::new(10.0, 0.0, 0.0),
        ..Default::default()
    };
    // 空环：回退到当前状态
    assert_eq!(
        buf.interpolate_to(TimestampUs(50_000), head).timestamp,
        head.timestamp
    );
    for i in 0..5u64 {
        buf.push(DelayedStateSnapshot {
            timestamp: TimestampUs(100_000 + i * 20_000),
            pos_ned: Vec3::new(i as f32, 0.0, 0.0),
            ..Default::default()
        });
    }
    // 相邻快照线性插值：110 ms 位于 100 ms(0) 与 120 ms(1) 正中
    let mid = buf.interpolate_to(TimestampUs(110_000), head);
    assert!((mid.pos_ned.x() - 0.5).abs() < 1e-5);
    // 最新快照(180 ms, 4) 与 head(200 ms, 10) 之间插值
    let tail = buf.interpolate_to(TimestampUs(190_000), head);
    assert!((tail.pos_ned.x() - 7.0).abs() < 1e-4);
    // 早于最旧快照：返回最旧快照；晚于当前：返回 head
    assert_eq!(
        buf.interpolate_to(TimestampUs(1_000), head).timestamp,
        TimestampUs(100_000)
    );
    assert_eq!(
        buf.interpolate_to(TimestampUs(900_000), head).timestamp,
        head.timestamp
    );
    // 修正量同步叠加到全部历史
    buf.apply_correction(&StateCorrection {
        dpos_ned: [1.0, 0.0, 0.0],
        ..Default::default()
    });
    assert!((buf.oldest().unwrap().pos_ned.x() - 1.0).abs() < 1e-5);
    assert!((buf.latest().unwrap().pos_ned.x() - 5.0).abs() < 1e-5);
}

#[test]
fn delayed_fusion_with_young_buffer_matches_instant_fusion() {
    let mut a = EskfCore::new(EskfConfig::default());
    let mut b = EskfCore::new(EskfConfig::default());
    let pos = Vec3::new(3.0, -2.0, -1.0);
    let vel = Vec3::new(0.5, 0.0, 0.0);
    let sa = a.fuse_gnss_pos_vel(pos, vel, 0.5, 0.1);
    // 环为空：观测时刻早于一切历史，必须安全回退到当前状态
    let sb = b.fuse_gnss_pos_vel_at(TimestampUs(0), pos, vel, 0.5, 0.1);
    assert_eq!(sa, sb);
    assert!((a.position_ned() - b.position_ned()).norm() < 1e-6);
    assert!(a.fuse_baro(1.0, 0.25).is_accepted());
    assert!(b.fuse_baro_at(TimestampUs(0), 1.0, 0.25).is_accepted());
    assert!((a.altitude_m() - b.altitude_m()).abs() < 1e-6);
}
