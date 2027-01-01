#![forbid(unsafe_code)]

mod apj;
mod budget;
mod commands;
mod elf32;
#[cfg(test)]
mod tests;

use std::{env, path::Path, process::ExitCode};

const HELP: &str = "cargo xtask check
cargo xtask sitl [--nocapture]
cargo xtask replay [ARGS...]
cargo xtask fw --board <cuav-x7plus|stm32-pixhawk6x|all> [--renode] [--no-clippy]
cargo xtask release-apj --board <cuav-x7plus|stm32-pixhawk6x> --out PATH [--renode] [--skip-build]

Renode is available only for cuav-x7plus. all checks both X7+ variants and Pixhawk 6X.
--skip-build reuses the matching ELF from xtask fw.";

fn firmware(release: bool, args: &[String]) -> Result<(), String> {
    let (mut board, mut out) = (None, None);
    let (mut renode, mut skip, mut clippy) = (false, false, true);
    let mut args = args.iter().map(String::as_str);
    while let Some(arg) = args.next() {
        match arg {
            "--board" if board.is_none() => board = Some(args.next().ok_or("missing board")?),
            "--out" if release && out.is_none() => {
                out = Some(
                    args.next()
                        .filter(|p| !p.is_empty() && !p.starts_with("--"))
                        .ok_or("missing output path")?,
                )
            }
            "--renode" => renode = true,
            "--no-clippy" if !release => clippy = false,
            "--skip-build" if release => skip = true,
            _ => return Err(format!("unexpected argument {arg}\n{HELP}")),
        }
    }
    let name = board.ok_or("--board is required")?;
    if release {
        commands::release(
            name,
            renode,
            skip,
            Path::new(out.ok_or("--out is required")?),
        )
    } else {
        commands::fw(name, renode, clippy)
    }
}

fn run(args: &[String]) -> Result<(), String> {
    let Some((cmd, rest)) = args.split_first() else {
        println!("{HELP}");
        return Ok(());
    };
    match cmd.as_str() {
        "--help" | "-h" => {
            println!("{HELP}");
            Ok(())
        }
        "check" if rest.is_empty() => commands::check(),
        "sitl" if rest.is_empty() || rest == ["--nocapture"] || rest == ["--", "--nocapture"] => {
            commands::sitl(!rest.is_empty())
        }
        "replay" => commands::replay(rest),
        "fw" | "release-apj" => firmware(cmd == "release-apj", rest),
        _ => Err(format!("invalid command or arguments\n{HELP}")),
    }
}

fn main() -> ExitCode {
    match run(&env::args().skip(1).collect::<Vec<_>>()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("xtask: {e}");
            ExitCode::FAILURE
        }
    }
}
