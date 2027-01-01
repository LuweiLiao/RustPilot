//! 命令行参数解析；用法错误在此直接退出进程。

use std::env;
use std::process;

use crate::eskf3::Eskf3Options;
use crate::runner::ReplayConfig;
use crate::DEG2RAD;

/// 解析后的命令行
pub(crate) struct Args {
    pub(crate) path: String,
    pub(crate) cfg: ReplayConfig,
    /// 给出任一 EKF3 选项时为 `Some`
    pub(crate) eskf3: Option<Eskf3Options>,
}

/// 解析进程参数
pub(crate) fn parse_args() -> Args {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 || args[1] == "--help" || args[1] == "-h" {
        eprintln!(
            "Usage: replay-bench <flight.bin> [--imu <id>] [--decl-deg <deg>] [--warmup-s <sec>] [--voter]\n       [--eskf3] [--multi-lane] [--verify-determinism] [--expect-hash <sha256>]"
        );
        process::exit(if args.len() < 2 { 1 } else { 0 });
    }

    let path = args[1].clone();
    let mut cfg = ReplayConfig::default();
    let mut eskf3: Option<Eskf3Options> = None;
    let mut i = 2usize;
    while i < args.len() {
        match args[i].as_str() {
            "--imu" if i + 1 < args.len() => {
                cfg.imu_instance = args[i + 1].parse().unwrap_or(0);
                i += 2;
            }
            "--decl-deg" if i + 1 < args.len() => {
                if let Ok(deg) = args[i + 1].parse::<f32>() {
                    cfg.declination_override_rad = Some(deg * DEG2RAD);
                }
                i += 2;
            }
            "--warmup-s" if i + 1 < args.len() => {
                if let Ok(w) = args[i + 1].parse::<f32>() {
                    cfg.warmup_s = w;
                }
                i += 2;
            }
            "--voter" => {
                cfg.use_multi_imu_voter = true;
                i += 1;
            }
            "--eskf3" => {
                eskf3.get_or_insert_with(Eskf3Options::default);
                i += 1;
            }
            "--multi-lane" => {
                eskf3.get_or_insert_with(Eskf3Options::default).multi_lane = true;
                i += 1;
            }
            "--verify-determinism" => {
                eskf3
                    .get_or_insert_with(Eskf3Options::default)
                    .verify_determinism = true;
                i += 1;
            }
            "--expect-hash" => {
                // CI 门禁：缺值或格式错误必须失败，不能静默跳过比对
                let hex = args
                    .get(i + 1)
                    .filter(|h| h.len() == 64 && h.bytes().all(|b| b.is_ascii_hexdigit()));
                let Some(hex) = hex else {
                    eprintln!("--expect-hash needs 64 hex characters");
                    process::exit(2);
                };
                eskf3.get_or_insert_with(Eskf3Options::default).expect_hash = Some(hex.clone());
                i += 2;
            }
            other => {
                eprintln!("Unknown option: {other}");
                process::exit(2);
            }
        }
    }

    Args { path, cfg, eskf3 }
}
