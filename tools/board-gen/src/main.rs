#![forbid(unsafe_code)]

//! `board-gen` 命令行：
//! - `board-gen [path]`：校验一个 `board.toml` 或目录下全部板卡（默认 `boards`）。
//! - `board-gen --emit <out_dir> <board.toml>`：校验并生成 `board_gen.rs` 与 `memory.x`。

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use board_gen::{generate_from_file_to_out_dir, parse_board_toml, validate_board, BoardSpec};

const USAGE: &str = "usage: board-gen [path] | board-gen --emit <out_dir> <board.toml>";

fn collect_board_tomls(root: &Path) -> Vec<PathBuf> {
    if root.is_file() {
        return vec![root.to_path_buf()];
    }
    let mut found: Vec<PathBuf> = fs::read_dir(root)
        .into_iter()
        .flatten()
        .flatten()
        .map(|entry| entry.path().join("board.toml"))
        .filter(|path| path.is_file())
        .collect();
    found.sort();
    found
}

fn check_file(path: &Path) -> Result<BoardSpec, String> {
    let text = fs::read_to_string(path).map_err(|e| e.to_string())?;
    let spec = parse_board_toml(&text).map_err(|e| e.to_string())?;
    validate_board(&spec).map_err(|errors| errors.join("\n  - "))?;
    Ok(spec)
}

fn check_all(root: &Path) -> ExitCode {
    let files = collect_board_tomls(root);
    if files.is_empty() {
        eprintln!("[board-gen] No board.toml found under `{}`", root.display());
        return ExitCode::FAILURE;
    }
    let mut passed = 0;
    for path in &files {
        match check_file(path) {
            Ok(spec) => {
                passed += 1;
                println!(
                    "[board-gen] OK  {:20} arch={:12} topology={:11} imus={} uarts={} cans={} pwm_groups={}",
                    spec.board.name,
                    spec.board.arch,
                    spec.board.topology,
                    spec.imu.len(),
                    spec.uart.len(),
                    spec.can.len(),
                    spec.pwm_group.len()
                );
            }
            Err(e) => eprintln!("[board-gen] ERR {}:\n  - {e}", path.display()),
        }
    }
    println!("[board-gen] {passed}/{} OK", files.len());
    if passed == files.len() {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn emit(out_dir: &Path, board_toml: &Path) -> ExitCode {
    if let Err(e) = fs::create_dir_all(out_dir) {
        eprintln!("[board-gen] Cannot create {}: {e}", out_dir.display());
        return ExitCode::FAILURE;
    }
    match generate_from_file_to_out_dir(board_toml, out_dir) {
        Ok(spec) => {
            let memory_x = if spec.flash.is_some() {
                " + memory.x"
            } else {
                ""
            };
            println!(
                "[board-gen] wrote board_gen.rs{memory_x} to {}",
                out_dir.display()
            );
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("[board-gen] {e}");
            ExitCode::FAILURE
        }
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    match args.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        [] => check_all(Path::new("boards")),
        ["--emit", out_dir, board_toml] => emit(Path::new(out_dir), Path::new(board_toml)),
        [path] if !path.starts_with('-') => check_all(Path::new(path)),
        _ => {
            eprintln!("{USAGE}");
            ExitCode::FAILURE
        }
    }
}
