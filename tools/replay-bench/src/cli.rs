//! 命令行参数解析；用法错误在此直接退出进程。

use std::env;
use std::process;

use crate::runner::ReplayConfig;
use crate::DEG2RAD;

/// 解析进程参数，返回日志路径与回放配置
pub(crate) fn parse_args() -> (String, ReplayConfig) {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 || args[1] == "--help" || args[1] == "-h" {
        eprintln!(
            "Usage: replay-bench <flight.bin> [--imu <id>] [--decl-deg <deg>] [--warmup-s <sec>] [--voter]"
        );
        process::exit(if args.len() < 2 { 1 } else { 0 });
    }

    let path = args[1].clone();
    let mut cfg = ReplayConfig::default();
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
            other => {
                eprintln!("Unknown option: {other}");
                process::exit(2);
            }
        }
    }

    (path, cfg)
}
