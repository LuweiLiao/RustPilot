//! 确定性 EKF3 + 延迟融合回放与轨迹 SHA-256 摘要。

mod digest;
mod engine;
mod inputs;

use rp_ap_compat::{DfRpki, DF_RPKI_IMU};
use rp_bus::ImuFiltered;

use crate::log::ParsedLog;
use crate::runner::ReplayConfig;
use digest::{same_bits, TrajectoryDigest};
#[cfg(not(test))]
use engine::imu_from;
#[cfg(test)]
pub(crate) use engine::{imu_from, snapshot};
use engine::{Engine, LANES};
use inputs::{build_steps, Step};

/// EKF3 回放命令行选项
#[derive(Clone, Debug, Default)]
pub struct Eskf3Options {
    pub multi_lane: bool,
    /// 回放两次并要求摘要一致、`RPKO` 逐位匹配
    pub verify_determinism: bool,
    /// 期望的 64 位十六进制摘要
    pub expect_hash: Option<String>,
}

/// 一次回放的结果
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Eskf3Report {
    pub digest: String,
    /// 计入摘要的步数
    pub steps: usize,
    pub from_rpki: bool,
    pub unknown_inputs: usize,
    /// 与日志 `RPKO` 比对过的条数及其中不一致的条数
    pub outputs_checked: usize,
    pub outputs_mismatched: usize,
}

/// 多通道模式下攒齐同一时刻的各路 IMU
#[derive(Default)]
struct ImuGroup {
    imus: [Option<ImuFiltered>; LANES],
    time_us: u64,
    dt_s: f32,
}

impl ImuGroup {
    fn is_empty(&self) -> bool {
        self.imus.iter().all(Option::is_none)
    }
}

struct Replayer {
    engine: Engine,
    digest: TrajectoryDigest,
    group: ImuGroup,
    /// 日志只有一路 IMU 时广播给全部通道
    broadcast: bool,
    imu_instance: u8,
    report: Eskf3Report,
}

impl Replayer {
    fn record(&mut self, time_us: u64) {
        self.digest.push(&self.engine.output(time_us));
        self.report.steps += 1;
    }

    fn flush(&mut self) {
        if self.group.is_empty() {
            return;
        }
        let group = core::mem::take(&mut self.group);
        if let Engine::Multi(multi) = &mut self.engine {
            match group.imus.iter().flatten().next() {
                Some(imu) if self.broadcast => {
                    multi.update_imu(imu, group.dt_s);
                }
                _ => {
                    multi.update_imu_lanes(&group.imus, group.dt_s);
                }
            }
        }
        self.record(group.time_us);
    }

    fn apply_imu(&mut self, rec: &DfRpki) {
        let slot = usize::from(rec.instance);
        match &mut self.engine {
            Engine::Single(core) => {
                if rec.instance == self.imu_instance {
                    core.predict_imu(&imu_from(rec), rec.r[0]);
                    self.record(rec.time_us);
                }
            }
            Engine::Multi(_) if slot < LANES => {
                if self.group.time_us != rec.time_us || self.group.imus[slot].is_some() {
                    self.flush();
                }
                self.group.imus[slot] = Some(imu_from(rec));
                self.group.time_us = rec.time_us;
                self.group.dt_s = rec.r[0];
            }
            Engine::Multi(_) => self.report.unknown_inputs += 1,
        }
    }

    fn apply(&mut self, rec: &DfRpki) {
        if rec.kind == DF_RPKI_IMU {
            self.apply_imu(rec);
            return;
        }
        self.flush();
        if self.engine.apply_observation(rec) {
            self.record(rec.time_us);
        } else {
            self.report.unknown_inputs += 1;
        }
    }
}

/// 回放一遍并返回摘要
pub fn run_eskf3(log: &ParsedLog, cfg: &ReplayConfig, multi_lane: bool) -> Eskf3Report {
    let (steps, from_rpki) = build_steps(log, cfg);
    let mut instances = steps.iter().filter_map(|s| match s {
        Step::Input(r) if r.kind == DF_RPKI_IMU => Some(r.instance),
        _ => None,
    });
    let first = instances.next();
    let mut replay = Replayer {
        engine: Engine::new(multi_lane),
        digest: TrajectoryDigest::default(),
        group: ImuGroup::default(),
        broadcast: instances.all(|i| Some(i) == first),
        imu_instance: cfg.imu_instance,
        report: Eskf3Report {
            digest: String::new(),
            steps: 0,
            from_rpki,
            unknown_inputs: 0,
            outputs_checked: 0,
            outputs_mismatched: 0,
        },
    };
    for step in &steps {
        match step {
            Step::Input(rec) => replay.apply(rec),
            Step::Expect(want) => {
                replay.flush();
                replay.report.outputs_checked += 1;
                if !same_bits(&replay.engine.output(want.time_us), want) {
                    replay.report.outputs_mismatched += 1;
                }
            }
        }
    }
    replay.flush();
    let mut report = replay.report;
    report.digest = replay.digest.finish_hex();
    report
}

/// 按选项回放并做回归检查；`Err` 为失败原因
pub fn check(
    log: &ParsedLog,
    cfg: &ReplayConfig,
    opts: &Eskf3Options,
) -> Result<Eskf3Report, String> {
    let report = run_eskf3(log, cfg, opts.multi_lane);
    if report.steps == 0 {
        return Err("log contains no EKF3 inputs".to_string());
    }
    if opts.verify_determinism {
        let second = run_eskf3(log, cfg, opts.multi_lane);
        if second != report {
            return Err(format!(
                "non-deterministic replay: {} != {}",
                report.digest, second.digest
            ));
        }
        if report.outputs_mismatched > 0 {
            return Err(format!(
                "{} of {} logged RPKO outputs differ from replay (digest {})",
                report.outputs_mismatched, report.outputs_checked, report.digest
            ));
        }
    }
    if let Some(want) = &opts.expect_hash {
        if !want.eq_ignore_ascii_case(&report.digest) {
            return Err(format!(
                "digest mismatch: expected {want}, got {}",
                report.digest
            ));
        }
    }
    Ok(report)
}
