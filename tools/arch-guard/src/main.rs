#![forbid(unsafe_code)]

use std::{
    collections::HashMap,
    env, fs,
    path::{Path, PathBuf},
    process::ExitCode,
};

// Upward edges that are tolerated for now. An entry that no longer matches a real
// violation is itself an error, so this list can only shrink.
const KNOWN_RATCHET_DEBT: &[(&str, &str)] = &[("rp-hal-stm32", "rp-logger")];

// Files allowed above `MAX_LOC`, with their current ceiling. Empty: every Rust file
// is held to `MAX_LOC`. An entry for a missing or compliant file is an error.
const LEGACY_LOC_RATCHET: &[(&str, usize)] = &[];

const MAX_LOC: usize = 600;

fn normalized(path: &Path) -> String {
    path.to_string_lossy().replace('\\', "/")
}
fn parse_name(text: &str) -> Option<String> {
    text.lines().find_map(|line| {
        let t = line.trim();
        t.strip_prefix("name = ")
            .map(|v| v.trim().trim_matches('"').to_string())
    })
}
/// Internal dependencies named by a manifest, in any of the TOML forms Cargo
/// accepts: `rp-x.workspace = true`, `rp-x = { path = ".." }`, `[dependencies.rp-x]`.
fn parse_workspace_deps(text: &str) -> Vec<String> {
    text.lines()
        .filter_map(|line| {
            let t = line.trim();
            if let Some(table) = t.strip_prefix('[') {
                let (section, name) = table.strip_suffix(']')?.rsplit_once('.')?;
                let dependency = section.ends_with("dependencies") && name.starts_with("rp-");
                return dependency.then(|| name.to_string());
            }
            let (key, _) = t.split_once('=')?;
            let name = key.split('.').next()?.trim();
            let local = t.contains("workspace") || t.contains("path");
            (name.starts_with("rp-") && local).then(|| name.to_string())
        })
        .collect()
}
fn layer(name: &str) -> Option<u8> {
    match name {
        "rp-math" => Some(0),
        // rp-vehicles has no workspace dependencies and defines only pure domain
        // value enums, so it sits with the other leaf contracts.
        "rp-bus" | "rp-pal" | "rp-params" | "rp-vehicles" => Some(1),
        "rp-drivers" | "rp-estimator" | "rp-control" | "rp-protocols" => Some(2),
        "rp-flight-core" => Some(3),
        "rp-ap-compat" | "rp-logger" | "rp-scripting" | "rp-runtime" => Some(4),
        "rp-sim" => Some(5),
        n if n.starts_with("rp-hal-")
            || n.starts_with("rustpilot-")
            || n.ends_with("-gen")
            || n == "replay-bench"
            || n == "xtask"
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
                    if q.file_name().is_some_and(|n| n == "target") {
                        continue;
                    }
                    walk(&q, o)
                } else if q.extension().is_some_and(|x| x == "rs") {
                    o.push(q)
                }
            }
        }
    }
    for d in ["crates", "hal", "tools", "boards"] {
        walk(&root.join(d), &mut out);
    }
    out
}
fn forbids_unsafe(source: &str) -> bool {
    source.contains("#![forbid(unsafe_code)]")
}
fn check_unsafe(root: &Path, errors: &mut Vec<String>) {
    if let Ok(es) = fs::read_dir(root.join("crates")) {
        for e in es.flatten().filter(|x| x.path().is_dir()) {
            let p = e.path();
            let entry = [p.join("src/lib.rs"), p.join("src/main.rs")]
                .into_iter()
                .find(|x| x.exists());
            match entry.and_then(|x| fs::read_to_string(x).ok()) {
                Some(t) if forbids_unsafe(&t) => {}
                _ => errors.push(format!(
                    "{} is missing #![forbid(unsafe_code)]",
                    normalized(&p)
                )),
            }
        }
    }
}
/// Check dependency edges against the layer rules and the tolerated debt list.
fn check_edges(edges: &[(String, String)], debts: &[(&str, &str)], errors: &mut Vec<String>) {
    let mut used = vec![false; debts.len()];
    for (name, dep) in edges {
        let (Some(from), Some(to)) = (layer(name), layer(dep)) else {
            continue;
        };
        let upward = to > from;
        let hal = name.starts_with("rp-hal-") && to > 1;
        if !upward && !hal {
            continue;
        }
        if let Some(i) = debts.iter().position(|(a, b)| a == name && b == dep) {
            used[i] = true;
            continue;
        }
        if upward {
            errors.push(format!(
                "layer violation: {name} (L{from}) depends upward on {dep} (L{to})"
            ));
        }
        if hal {
            errors.push(format!(
                "hal layer violation: {name} may only depend on L0-L1, not {dep} (L{to})"
            ));
        }
    }
    for ((from, to), _) in debts.iter().zip(used).filter(|(_, used)| !used) {
        errors.push(format!(
            "stale debt: KNOWN_RATCHET_DEBT lists {from} -> {to}, which is not a violation; remove it"
        ));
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
                        crates.insert(n, t);
                        count += 1;
                    }
                }
            }
        }
    }
    let mut edges: Vec<(String, String)> = crates
        .iter()
        .flat_map(|(name, text)| {
            parse_workspace_deps(text)
                .into_iter()
                .map(move |dep| (name.clone(), dep))
        })
        .collect();
    edges.sort();
    edges.dedup();
    check_edges(&edges, KNOWN_RATCHET_DEBT, errors);
    count
}
/// Check `(relative path, line count)` pairs against the ceiling and the ratchet
/// table. Returns how many files are currently covered by a ratchet entry.
fn check_sizes(
    files: &[(String, usize)],
    ratchet: &[(&str, usize)],
    errors: &mut Vec<String>,
) -> usize {
    let mut legacy = 0;
    for (rel, n) in files.iter().filter(|(_, n)| *n > MAX_LOC) {
        match ratchet.iter().find(|(p, _)| p == rel) {
            Some((_, limit)) => {
                legacy += 1;
                if n > limit {
                    errors.push(format!(
                        "LOC ratchet exceeded: {rel} has {n}, limit {limit}"
                    ));
                }
            }
            None => errors.push(format!(
                "LOC ceiling exceeded: {rel} has {n} lines (max {MAX_LOC})"
            )),
        }
    }
    for (path, _) in ratchet {
        match files.iter().find(|(rel, _)| rel == path) {
            None => errors.push(format!(
                "stale ratchet: LEGACY_LOC_RATCHET lists {path}, which does not exist; remove it"
            )),
            Some((_, n)) if *n <= MAX_LOC => errors.push(format!(
                "stale ratchet: {path} has {n} lines (max {MAX_LOC}); remove it from LEGACY_LOC_RATCHET"
            )),
            Some(_) => {}
        }
    }
    legacy
}
fn check_loc(root: &Path, errors: &mut Vec<String>) -> (usize, usize) {
    let files: Vec<(String, usize)> = rust_files(root)
        .iter()
        .map(|p| {
            let rel = normalized(p.strip_prefix(root).unwrap());
            let n = fs::read_to_string(p)
                .map(|s| s.lines().count())
                .unwrap_or(0);
            (rel, n)
        })
        .collect();
    let legacy = check_sizes(&files, LEGACY_LOC_RATCHET, errors);
    (files.len(), legacy)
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
    println!("  layer debt entries: {}", KNOWN_RATCHET_DEBT.len());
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

    fn edge(from: &str, to: &str) -> (String, String) {
        (from.to_string(), to.to_string())
    }
    fn edge_errors(from: &str, to: &str) -> Vec<String> {
        let mut errors = Vec::new();
        check_edges(&[edge(from, to)], &[], &mut errors);
        errors
    }

    #[test]
    fn unsafe_forbid_detection() {
        assert!(forbids_unsafe("#![no_std]\n#![forbid(unsafe_code)]\n"));
        assert!(!forbids_unsafe("#![allow(unsafe_code)]"));
    }

    #[test]
    fn dependency_forms_are_parsed() {
        let manifest = r#"
[dependencies]
rp-a.workspace = true
rp-b = { workspace = true }
rp-c = { path = "../c" }
# rp-comment.workspace = true
serde.workspace = true
[dev-dependencies.rp-d]
workspace = true
"#;
        assert_eq!(
            parse_workspace_deps(manifest),
            ["rp-a", "rp-b", "rp-c", "rp-d"]
        );
    }

    #[test]
    fn dag_violation_detection() {
        assert_eq!(layer("rp-vehicles"), Some(1));
        assert!(edge_errors("rp-control", "rp-vehicles").is_empty());
        assert!(edge_errors("rp-hal-stm32", "rp-pal").is_empty());
        // L2 -> L3 is upward.
        let upward = edge_errors("rp-control", "rp-flight-core");
        assert_eq!(upward.len(), 1);
        assert!(upward[0].starts_with("layer violation"));
        // HAL -> L2 points downward but is still outside the HAL contract.
        let hal = edge_errors("rp-hal-stm32", "rp-drivers");
        assert_eq!(hal.len(), 1);
        assert!(hal[0].starts_with("hal layer violation"));
    }

    #[test]
    fn stale_ratchet_detection() {
        let debts = [("rp-hal-stm32", "rp-logger")];
        let mut errors = Vec::new();
        check_edges(&[edge("rp-hal-stm32", "rp-logger")], &debts, &mut errors);
        assert!(errors.is_empty(), "{errors:?}");
        // The edge is gone, or it is no longer a violation.
        check_edges(&[], &debts, &mut errors);
        check_edges(
            &[edge("rp-pal", "rp-bus")],
            &[("rp-pal", "rp-bus")],
            &mut errors,
        );
        assert_eq!(errors.len(), 2);
        assert!(errors.iter().all(|e| e.starts_with("stale debt")));

        let files = [("big.rs".to_string(), 700), ("small.rs".to_string(), 600)];
        let mut errors = Vec::new();
        assert_eq!(check_sizes(&files, &[("big.rs", 700)], &mut errors), 1);
        assert!(errors.is_empty(), "{errors:?}");
        check_sizes(
            &files,
            &[("big.rs", 700), ("small.rs", 700), ("gone.rs", 700)],
            &mut errors,
        );
        assert_eq!(errors.len(), 2);
        assert!(errors.iter().all(|e| e.starts_with("stale ratchet")));
    }
}
