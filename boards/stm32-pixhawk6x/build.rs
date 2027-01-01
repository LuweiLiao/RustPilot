use std::env;
use std::path::PathBuf;

/// `board.toml` 生成 `board_gen.rs` 与 `memory.x`，链接器只从 `OUT_DIR` 取脚本。
fn main() {
    println!("cargo:rerun-if-changed=board.toml");
    println!("cargo:rerun-if-changed=build.rs");

    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let spec = board_gen::generate_from_file_to_out_dir("board.toml", &out)
        .unwrap_or_else(|e| panic!("{e}"));
    assert!(spec.flash.is_some(), "board.toml must declare [flash]");
    println!("cargo:rustc-link-search={}", out.display());
}
