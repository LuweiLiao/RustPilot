#![forbid(unsafe_code)]

//! RustPilot 离线 ArduPilot DataFlash `.bin` 解析与 ESKF 精度基准回放工具。
//!
//! 特性：
//! - 零第三方外部解析库依赖，原生解析 `0xA3 0x95` 帧头与 `FMT (0x80)` 动态格式定义表；
//! - 兼容 ArduPilot 原厂及 `rp-ap-compat` 产出的 `IMU`/`BARO`/`MAG`/`ATT`/`XKF1`/`PARM` 记录；
//! - 将真实传感器流按时间轴回放至 `rp-estimator` 的 `EskfCore` 与 `ComplementaryEstimator`；
//! - 自动对照 `ATT` / `XKF1` 参考真值，计算 Roll/Pitch/Yaw/Alt 的 RMSE 与最大绝对误差报告；
//! - `--eskf3`：确定性回放 24 态 EKF3（延迟融合），输出轨迹 SHA-256 摘要供 CI 回归。

mod cli;
mod decode;
pub mod eskf3;
pub mod log;
pub mod metrics;
pub mod reader;
mod reader_ext;
pub mod report;
pub mod runner;
#[cfg(test)]
mod test_support;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_eskf3;

use std::fs;
use std::process;

const DEG2RAD: f32 = core::f32::consts::PI / 180.0;
const RAD2DEG: f32 = 180.0 / core::f32::consts::PI;

fn main() {
    let args = cli::parse_args();
    let path = args.path.as_str();

    let bytes = match fs::read(path) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("Failed to read {path}: {e}");
            process::exit(1);
        }
    };

    let parsed = reader::parse_dataflash_bin(&bytes);
    if let Some(opts) = &args.eskf3 {
        match eskf3::check(&parsed, &args.cfg, opts) {
            Ok(rep) => report::print_eskf3_report(path, &parsed, &rep),
            Err(e) => {
                eprintln!("EKF3 replay FAILED: {e}");
                process::exit(1);
            }
        }
        return;
    }
    let report = runner::run_replay(&parsed, &args.cfg);
    report::print_report(path, &parsed, &report);
}
