//! `build.rs` 根据 `board.toml` 生成的板级常量。

include!(concat!(env!("OUT_DIR"), "/board_gen.rs"));
