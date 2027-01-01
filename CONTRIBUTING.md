# Contributing to RustPilot

## Layering

RustPilot follows a six-layer dependency DAG, enforced by `tools/arch-guard`.

| Layer | Crates |
| :-: | :--- |
| L0 | `rp-math` |
| L1 | `rp-bus`, `rp-pal`, `rp-params`, `rp-vehicles` (leaf domain enums) |
| L2 | `rp-drivers`, `rp-estimator`, `rp-control`, `rp-protocols` |
| L3 | `rp-flight-core` |
| L4 | `rp-ap-compat`, `rp-logger`, `rp-scripting`, `rp-runtime` |
| L5 | `rp-sim`, `hal/rp-hal-*`, `boards/*`, `tools/*` (`board-gen`, `param-meta-gen`, `replay-bench`, `arch-guard`, `xtask`) |

A crate may depend only on its own layer or a lower one. HAL crates may depend only on L0–L1. `arch-guard` reads the manifests under `crates/`, `hal/` and `tools/`; it does not check the dependencies of `boards/*`, so reviewers check those by hand.

## Enforced rules

- Every `.rs` file in `crates/`, `hal/`, `tools/` and `boards/` is at most 600 lines. The legacy ratchet table is empty (`legacy LOC ratchets: 0`) and stays empty.
- Every crate under `crates/` carries `#![forbid(unsafe_code)]`.
- `KNOWN_RATCHET_DEBT` holds one upward edge, `rp-hal-stm32 -> rp-logger`. The list only shrinks: do not add entries, and remove an entry once the edge is gone (`arch-guard` fails on stale entries).

## Conventions

Review checks these; tooling does not.

- Give each file one responsibility, and aim for 300 lines or fewer.
- Keep `lib.rs` and `mod.rs` focused on module declarations and re-exports.
- Put board facts (pins, memory map, clocks) in `board.toml`. Do not hand-write `memory.x`. See [the board porting guide](docs/board-porting-guide.md).

## Pull requests

- Sign every commit with the Developer Certificate of Origin using `git commit -s`.
- Keep changes focused and include tests for new behavior.
- Explain the safety impact in the PR description.
- Run these before opening a PR, with Rust 1.95 (the CI toolchain):

```bash
cargo fmt --all -- --check
cargo xtask check          # arch-guard, board-gen, clippy -D warnings, workspace tests
cargo xtask sitl           # fault-injection scenarios
cargo xtask replay         # replay-bench tests
cargo xtask fw --board all # X7+ (default and renode-sim) and Pixhawk 6X, with size budgets
```

`cargo fmt --check` currently reports one pre-existing difference in `crates/rp-flight-core/src/advanced_modes.rs`. CI tolerates exactly that one. Do not add others.

## Evidence declaration

State the highest level each change reached, and what it was run on. The levels match the matrix in [README.md](README.md).

| Level | Meaning | What to attach |
| :-: | :--- | :--- |
| L1 | Compiled | target and command |
| L2 | Unit / integration tested | test names |
| L3 | Fault-injected closed-loop SITL | scenario, injected fault, asserted limits |
| L4 | Bench or Renode co-simulation | board or model, firmware commit, parameters, logs |
| L5 | Flight-proven | airframe, firmware commit, parameters, `.bin` log, flight duration |

A lower level never implies a higher one. Code that no firmware calls stays at L2 even when its tests pass; say so in the PR. Evidence expires when the code under it changes.

Reviewers verify the dependency direction, the unsafe-code policy, deterministic behavior, and that the declared level matches the attached evidence. Security and flight-safety reporting is covered in [SECURITY.md](SECURITY.md).
