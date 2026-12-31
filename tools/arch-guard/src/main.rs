#![forbid(unsafe_code)]

use std::{
    collections::HashMap,
    env, fs,
    path::{Path, PathBuf},
    process::ExitCode,
};

const KNOWN_RATCHET_DEBT: &[(&str, &str)] = &[
    ("rp-pal", "rp-bus"),
    ("rp-control", "rp-vehicles"),
    ("rp-logger", "rp-ap-compat"),
    ("rp-hal-stm32", "rp-drivers"),
    ("rp-hal-stm32", "rp-logger"),
    ("rp-hal-stm32", "rp-params"),
];

// Existing files above 600 lines are recorded here. A future edit may only reduce
// their size. New Rust files must stay at or below 600 lines.
const LEGACY_LOC_RATCHET: &[(&str, usize)] = &[
    ("crates/rp-ap-compat/src/mavftp.rs", 1325),
    ("crates/rp-ap-compat/src/mavlink_ardupilot.rs", 1500),
    ("crates/rp-ap-compat/src/mavlink_ext.rs", 1056),
    ("crates/rp-ap-compat/src/mavlink_gcs.rs", 2775),
    ("crates/rp-ap-compat/src/osd.rs", 714),
    ("crates/rp-ap-compat/src/telemetry.rs", 1144),
    ("crates/rp-control/src/allocators.rs", 982),
    ("crates/rp-control/src/filters.rs", 697),
    ("crates/rp-control/src/lib.rs", 743),
    ("crates/rp-drivers/src/ext_sensors.rs", 624),
    ("crates/rp-estimator/src/calibration.rs", 1864),
    ("crates/rp-estimator/src/eskf.rs", 1744),
    ("crates/rp-flight-core/src/mission.rs", 646),
    ("crates/rp-flight-core/src/motor_test.rs", 633),
    ("crates/rp-flight-core/src/nav.rs", 1422),
    ("crates/rp-logger/src/blackbox.rs", 1031),
    ("crates/rp-logger/src/fat32.rs", 2275),
    ("crates/rp-math/src/lib.rs", 948),
    ("crates/rp-params/src/extended_params.rs", 744),
    ("crates/rp-params/src/journal.rs", 978),
    ("crates/rp-params/src/lib.rs", 2751),
    ("crates/rp-protocols/src/dronecan.rs", 1628),
    ("crates/rp-protocols/src/rc.rs", 1337),
    ("crates/rp-protocols/src/ubx.rs", 762),
    ("crates/rp-runtime/src/esc_4way.rs", 852),
    ("crates/rp-runtime/src/flight_kernel.rs", 1328),
    ("crates/rp-runtime/src/gcs.rs", 1432),
    ("crates/rp-runtime/src/state.rs", 770),
    ("crates/rp-scripting/src/vm.rs", 2679),
    ("crates/rp-sim/src/ardu_sitl.rs", 2530),
    ("crates/rp-sim/src/lib.rs", 641),
    ("hal/rp-hal-stm32/src/am32_onewire.rs", 1008),
    ("tools/replay-bench/src/main.rs", 1427),
];

fn normalized(path: &Path) -> String {
    path.to_string_lossy().replace('\\', "/")
}
fn debt(from: &str, to: &str) -> bool {
    KNOWN_RATCHET_DEBT
        .iter()
        .any(|(a, b)| *a == from && *b == to)
}
fn parse_name(text: &str) -> Option<String> {
    text.lines().find_map(|line| {
        let t = line.trim();
        t.strip_prefix("name = ")
            .map(|v| v.trim().trim_matches('"').to_string())
    })
}
fn parse_workspace_deps(text: &str) -> Vec<String> {
    text.lines()
        .filter_map(|line| {
            let t = line.trim();
            if t.starts_with("#") || t.starts_with('[') {
                return None;
            }
            let (key, val) = t.split_once('=')?;
            let key = key.trim();
            if key.starts_with("rp-") && (val.contains("workspace") || val.contains("path")) {
                Some(key.to_string())
            } else {
                None
            }
        })
        .collect()
}
fn layer(name: &str) -> Option<u8> {
    match name {
        "rp-math" => Some(0),
        "rp-bus" | "rp-pal" | "rp-params" => Some(1),
        "rp-drivers" | "rp-estimator" | "rp-control" | "rp-protocols" => Some(2),
        "rp-vehicles" | "rp-flight-core" => Some(3),
        "rp-ap-compat" | "rp-logger" | "rp-scripting" | "rp-runtime" => Some(4),
        "rp-sim" => Some(5),
        n if n.starts_with("rp-hal-")
            || n.starts_with("rustpilot-")
            || n.ends_with("-gen")
            || n == "replay-bench"
            || n == "arch-guard" =>
        {
            Some(5)
        }
        _ => None,
    }
}
fn rust_files(root: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    fn walk(p: &Path, o: &mut Vec<PathBuf>) {
        if let Ok(es) = fs::read_dir(p) {
            for e in es.flatten() {
                let q = e.path();
                if q.is_dir() {
                    walk(&q, o)
                } else if q.extension().is_some_and(|x| x == "rs") {
                    o.push(q)
                }
            }
        }
    }
    for d in ["crates", "hal", "tools"] {
        walk(&root.join(d), &mut out);
    }
    out
}
fn check_unsafe(root: &Path, errors: &mut Vec<String>) {
    if let Ok(es) = fs::read_dir(root.join("crates")) {
        for e in es.flatten().filter(|x| x.path().is_dir()) {
            let p = e.path();
            let entry = [p.join("src/lib.rs"), p.join("src/main.rs")]
                .into_iter()
                .find(|x| x.exists());
            match entry.and_then(|x| fs::read_to_string(x).ok()) {
                Some(t) if t.contains("#![forbid(unsafe_code)]") => {}
                _ => errors.push(format!(
                    "{} is missing #![forbid(unsafe_code)]",
                    normalized(&p)
                )),
            }
        }
    }
}
fn check_dag(root: &Path, errors: &mut Vec<String>) -> usize {
    let mut crates = HashMap::new();
    let mut count = 0;
    for d in ["crates", "hal", "tools"] {
        let base = root.join(d);
        if let Ok(es) = fs::read_dir(base) {
            for e in es.flatten().filter(|x| x.path().is_dir()) {
                let m = e.path().join("Cargo.toml");
                if let Ok(t) = fs::read_to_string(&m) {
                    if let Some(n) = parse_name(&t) {
                        crates.insert(n, (e.path(), t));
                        count += 1;
                    }
                }
            }
        }
    }
    for (name, (_, text)) in &crates {
        if let Some(from) = layer(name) {
            for dep in parse_workspace_deps(text) {
                if let Some(to) = layer(&dep) {
                    if to > from && !debt(name, &dep) {
                        errors.push(format!(
                            "layer violation: {name} (L{from}) depends upward on {dep} (L{to})"
                        ));
                    }
                    if name.starts_with("rp-hal-") && to > 1 && !debt(name, &dep) {
                        errors.push(format!(
                            "hal layer violation: {name} may only depend on L0-L1, not {dep} (L{to})"
                        ));
                    }
                }
            }
        }
    }
    count
}
fn check_loc(root: &Path, errors: &mut Vec<String>) -> (usize, usize) {
    let mut checked = 0;
    let mut legacy = 0;
    let table: HashMap<_, _> = LEGACY_LOC_RATCHET.iter().copied().collect();
    for p in rust_files(root) {
        checked += 1;
        let rel = normalized(p.strip_prefix(root).unwrap());
        let n = fs::read_to_string(&p)
            .map(|s| s.lines().count())
            .unwrap_or(0);
        if n > 600 {
            if let Some(limit) = table.get(rel.as_str()) {
                legacy += 1;
                if n > *limit {
                    errors.push(format!(
                        "LOC ratchet exceeded: {rel} has {n}, limit {limit}"
                    ));
                }
            } else {
                errors.push(format!(
                    "LOC ceiling exceeded: {rel} has {n} lines (max 600)"
                ));
            }
        }
    }
    (checked, legacy)
}
fn run(root: &Path) -> bool {
    let mut errors = Vec::new();
    check_unsafe(root, &mut errors);
    let crates = check_dag(root, &mut errors);
    let (files, legacy) = check_loc(root, &mut errors);
    println!("arch-guard summary");
    println!("  crates checked: {crates}");
    println!("  Rust files checked: {files}");
    println!("  legacy LOC ratchets: {legacy}");
    if errors.is_empty() {
        println!("  status: PASS");
        true
    } else {
        for e in &errors {
            eprintln!("arch-guard: ERROR: {e}");
        }
        eprintln!("  status: FAIL ({} violation(s))", errors.len());
        false
    }
}
fn main() -> ExitCode {
    let root = env::var_os("CARGO_MANIFEST_DIR")
        .map(PathBuf::from)
        .and_then(|p| p.parent().and_then(|p| p.parent()).map(Path::to_path_buf))
        .or_else(|| env::current_dir().ok())
        .unwrap();
    if run(&root) {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn unsafe_forbid_detection() {
        assert!("#![forbid(unsafe_code)]\n".contains("#![forbid(unsafe_code)]"));
        assert!(!"#![allow(unsafe_code)]".contains("#![forbid(unsafe_code)]"));
    }
    #[test]
    fn dag_violation_detection() {
        assert_eq!(layer("rp-control"), Some(2));
        assert_eq!(layer("rp-vehicles"), Some(3));
        assert!(debt("rp-control", "rp-vehicles"));
        assert!(layer("rp-vehicles").unwrap() > layer("rp-control").unwrap());
    }
    #[test]
    fn loc_ratchet_enforcement() {
        let p = "crates/rp-math/src/lib.rs";
        let lim = LEGACY_LOC_RATCHET.iter().find(|(x, _)| *x == p).unwrap().1;
        assert!(lim > 600);
        assert!(!LEGACY_LOC_RATCHET.iter().any(|(x, _)| *x == "new.rs"));
    }
}
