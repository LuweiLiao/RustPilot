# Contributing to RustPilot

RustPilot follows a six-layer dependency DAG. L0 is math, L1 is bus, PAL and parameters, L2 is drivers, estimation, control and protocols, L3 is vehicles and flight core, L4 is compatibility, logging, scripting and runtime, and L5 contains simulation, HALs, boards and tools. A crate may depend only on lower layers. Existing ratchet debt is recorded by `tools/arch-guard` and new upward dependencies are rejected.

Each Rust file has one clear responsibility. New files in `crates/`, `hal/` and `tools/` must stay at or below 600 lines. Legacy exceptions are recorded in the LOC table and may only shrink.

## Pull requests

- Sign every commit with the Developer Certificate of Origin using `git commit -s`.
- Explain the safety impact and test evidence in the PR description.
- Keep changes focused and include tests for new behavior.
- Run `cargo fmt --all -- --check`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace`, and `cargo run --bin arch-guard` before opening a PR.
- For board changes, also run `cargo run --bin board-gen -- boards` and the board-specific checks in CI.

Reviewers should verify the dependency direction, unsafe-code policy, deterministic behavior, and whether evidence is bench-verified or flight-tested.
