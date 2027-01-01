//! 基准报告结构与终端输出。

use rp_estimator::EskfFusionStats;

use crate::eskf3::Eskf3Report;
use crate::log::ParsedLog;
use crate::metrics::AccuracyMetrics;
use crate::RAD2DEG;

/// 完整离线回放基准报告
#[derive(Clone, Debug)]
pub struct ReplayReport {
    pub duration_s: f32,
    pub declination_rad: f32,
    pub eskf_metrics: AccuracyMetrics,
    pub comp_metrics: AccuracyMetrics,
    pub eskf_stats: EskfFusionStats,
    pub voter_switch_count: u32,
}

pub(crate) fn print_report(path: &str, log: &ParsedLog, rep: &ReplayReport) {
    println!("================================================================");
    println!("RustPilot DataFlash .bin Replay & ESKF Benchmark Report");
    println!("================================================================");
    println!("File        : {path}");
    println!(
        "Log summary : {} bytes | {} pkts | duration {:.2} s | skipped {} B",
        log.counts.total_bytes, log.counts.total_packets, rep.duration_s, log.counts.skipped_bytes
    );
    println!(
        "Records     : FMT={} PARM={} IMU={} BARO={} MAG={} ATT={} XKF1={}",
        log.counts.fmt,
        log.counts.parm,
        log.counts.imu,
        log.counts.baro,
        log.counts.mag,
        log.counts.att,
        log.counts.xkf1
    );
    println!(
        "ESKF fusion : predict={} baro={}/{} mag={}/{} gnss={}/{} (decl={:.2} deg)",
        rep.eskf_stats.imu_predict_count,
        rep.eskf_stats.baro_accepted,
        rep.eskf_stats.baro_rejected,
        rep.eskf_stats.mag_accepted,
        rep.eskf_stats.mag_rejected,
        rep.eskf_stats.gnss_accepted,
        rep.eskf_stats.gnss_rejected,
        rep.declination_rad * RAD2DEG
    );
    println!("----------------------------------------------------------------");
    println!(
        "{:<16} | {:>10} | {:>10} | {:>10} | {:>10}",
        "Estimator", "Roll(deg)", "Pitch(deg)", "Yaw(deg)", "Alt(m)"
    );
    println!("----------------------------------------------------------------");
    if rep.eskf_metrics.att_samples > 0 {
        println!(
            "{:<16} | {:>4.2}/{:<5.2} | {:>4.2}/{:<5.2} | {:>4.2}/{:<5.2} | {:>4.2}/{:<5.2}",
            "EskfCore R/Max",
            rep.eskf_metrics.rmse_roll_deg,
            rep.eskf_metrics.max_roll_deg,
            rep.eskf_metrics.rmse_pitch_deg,
            rep.eskf_metrics.max_pitch_deg,
            rep.eskf_metrics.rmse_yaw_deg,
            rep.eskf_metrics.max_yaw_deg,
            rep.eskf_metrics.rmse_alt_m,
            rep.eskf_metrics.max_alt_m
        );
        println!(
            "{:<16} | {:>4.2}/{:<5.2} | {:>4.2}/{:<5.2} | {:>4.2}/{:<5.2} | {:>10}",
            "CompEst  R/Max",
            rep.comp_metrics.rmse_roll_deg,
            rep.comp_metrics.max_roll_deg,
            rep.comp_metrics.rmse_pitch_deg,
            rep.comp_metrics.max_pitch_deg,
            rep.comp_metrics.rmse_yaw_deg,
            rep.comp_metrics.max_yaw_deg,
            "N/A"
        );
        println!(
            "(evaluated on {} ATT/XKF1 attitude samples, {} altitude samples)",
            rep.eskf_metrics.att_samples, rep.eskf_metrics.alt_samples
        );
    } else {
        println!("No ATT or XKF1 reference records found in log; replay completed without RMSE.");
    }
    println!("================================================================");
}

pub(crate) fn print_eskf3_report(path: &str, log: &ParsedLog, rep: &Eskf3Report) {
    let c = &log.counts;
    println!("File        : {path}");
    println!(
        "Records     : IMU={} BARO={} MAG={} GPS={} ATT={} ISBH={} ISBD={} RPKI={} RPKO={}",
        c.imu, c.baro, c.mag, c.gps, c.att, c.isbh, c.isbd, c.rpki, c.rpko
    );
    println!(
        "Decode      : errors={} skipped={} B unknown_inputs={}",
        c.decode_errors, c.skipped_bytes, rep.unknown_inputs
    );
    let source = if rep.from_rpki {
        "RPKI"
    } else {
        "sensor records"
    };
    println!("Replay      : {} steps from {source}", rep.steps);
    println!(
        "RPKO check  : {} compared, {} mismatched",
        rep.outputs_checked, rep.outputs_mismatched
    );
    println!("SHA-256     : {}", rep.digest);
}
