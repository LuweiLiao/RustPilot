use crate::{apj, budget, elf32::Elf};
use std::{
    fs,
    path::{Path, PathBuf},
    process::Command,
    time::UNIX_EPOCH,
};

const X7: &str = "cuav-x7plus";
const PIX: &str = "stm32-pixhawk6x";
const ARM: &str = "thumbv7em-none-eabihf";

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn cargo(dir: &Path, args: &[&str]) -> Result<(), String> {
    println!("> cargo {}", args.join(" "));
    let status = Command::new(env!("CARGO"))
        .current_dir(dir)
        .args(args)
        .status()
        .map_err(|e| e.to_string())?;
    if status.success() {
        Ok(())
    } else {
        Err(format!("cargo {}: {status}", args.join(" ")))
    }
}

pub fn check() -> Result<(), String> {
    cargo(&root(), &["run", "--bin", "arch-guard"])?;
    cargo(&root(), &["run", "--bin", "board-gen", "--", "boards"])?;
    cargo(
        &root(),
        &[
            "clippy",
            "--workspace",
            "--all-targets",
            "--",
            "-D",
            "warnings",
        ],
    )?;
    cargo(&root(), &["test", "--workspace"])
}

pub fn sitl(nocapture: bool) -> Result<(), String> {
    let mut args = vec!["test", "-p", "rp-sim", "--lib", "scenarios"];
    if nocapture {
        args.extend(["--", "--nocapture"]);
    }
    cargo(&root(), &args)
}

pub fn replay(rest: &[String]) -> Result<(), String> {
    if rest.is_empty() {
        return cargo(&root(), &["test", "-p", "replay-bench"]);
    }
    let mut args = vec!["run", "--bin", "replay-bench", "--"];
    args.extend(rest.iter().map(String::as_str));
    cargo(&root(), &args)
}

pub fn fw(name: &str, renode: bool, clippy: bool) -> Result<(), String> {
    if name == "all" {
        for (board, sim) in [(X7, false), (X7, true), (PIX, false)] {
            firmware(board, sim, clippy, false)?;
        }
    } else {
        firmware(name, renode, clippy, false)?;
    }
    Ok(())
}

struct Firmware {
    id: u16,
    image: Vec<u8>,
    path: PathBuf,
}

fn firmware(name: &str, renode: bool, clippy: bool, skip: bool) -> Result<Firmware, String> {
    let binary = match name {
        X7 => "rustpilot-cuav-x7plus",
        PIX if renode => return Err("--renode is unsupported for stm32-pixhawk6x".into()),
        PIX => "rustpilot-pixhawk6x",
        _ => return Err(format!("expected {X7} or {PIX}, got {name}")),
    };
    let dir = root().join("boards").join(name);
    let spec = budget::read_board(&dir)?;
    // Feature variants have identical Cargo binary names. Keep both for --skip-build.
    let target = if renode {
        "../../target/xtask-renode"
    } else {
        "../../target/xtask"
    };
    println!(
        "\n{name} ({})",
        if renode { "renode-sim" } else { "default" }
    );
    if !skip {
        let mut flags = vec!["--locked", "--target-dir", target, "--target", ARM];
        if renode {
            flags.extend(["--features", "renode-sim"]);
        }
        if clippy {
            let mut args = vec!["clippy"];
            args.extend_from_slice(&flags);
            args.extend(["--", "-D", "warnings"]);
            cargo(&dir, &args)?;
        }
        let mut args = vec!["build", "--release"];
        args.extend(flags);
        cargo(&dir, &args)?;
    }
    let path = dir.join(target).join(ARM).join("release").join(binary);
    let file = fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let image = budget::check(&spec, &Elf::parse(&file)?)?;
    if !skip {
        record_build(&dir, &path)?;
    }
    Ok(Firmware {
        id: spec.board.board_id,
        image,
        path,
    })
}

// Preserve the build's identity even if HEAD changes before --skip-build.
fn record_build(dir: &Path, path: &Path) -> Result<(), String> {
    let pkg = Command::new(env!("CARGO"))
        .args(["pkgid", "--locked", "--offline"])
        .current_dir(dir)
        .output()
        .map_err(|e| e.to_string())?;
    if !pkg.status.success() {
        return Err(String::from_utf8_lossy(&pkg.stderr).into_owned());
    }
    let pkg = String::from_utf8_lossy(&pkg.stdout);
    let (_, version) = pkg
        .trim()
        .rsplit_once(['@', '#'])
        .ok_or("invalid Cargo package ID")?;
    let sha = Command::new("git")
        .args(["rev-parse", "HEAD"])
        .current_dir(root())
        .output()
        .ok()
        .filter(|r| r.status.success())
        .and_then(|r| String::from_utf8(r.stdout).ok())
        .unwrap_or_else(|| "unknown".into());
    fs::write(
        path.with_extension("build-info"),
        format!("{version}\n{}", sha.trim()),
    )
    .map_err(|e| e.to_string())
}

pub fn release(name: &str, renode: bool, skip: bool, out: &Path) -> Result<(), String> {
    let Firmware { id, image, path } = firmware(name, renode, false, skip)?;
    let info = fs::read_to_string(path.with_extension("build-info"))
        .map_err(|e| format!("missing build metadata, rebuild with xtask fw: {e}"))?;
    let (version, sha) = info.split_once('\n').ok_or("invalid build metadata")?;
    let build_time = fs::metadata(path)
        .and_then(|m| m.modified())
        .map_err(|e| e.to_string())?
        .duration_since(UNIX_EPOCH)
        .map_err(|e| e.to_string())?
        .as_secs();
    let summary = format!(
        "RustPilot {name}{}",
        if renode { " renode-sim" } else { "" }
    );
    let json = apj::package(id, &summary, version, sha, build_time, &image);
    if let Some(dir) = out.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    fs::write(out, &json).map_err(|e| format!("{}: {e}", out.display()))?;
    println!(
        "{summary} board_id={id} image_size={} APJ={} bytes git={} {}",
        image.len(),
        json.len(),
        sha.trim(),
        out.display()
    );
    Ok(())
}
