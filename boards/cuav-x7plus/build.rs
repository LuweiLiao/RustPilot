use std::env;
use std::path::PathBuf;

/// `board.toml` 是链接脚本的唯一来源：`memory.x` 只生成到 `OUT_DIR`。
/// 链接器会先查包根目录，所以这里不能再放手写的 `memory.x`。
fn main() {
    println!("cargo:rerun-if-changed=board.toml");
    println!("cargo:rerun-if-changed=build.rs");

    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let spec = board_gen::generate_from_file_to_out_dir("board.toml", &out)
        .unwrap_or_else(|e| panic!("{e}"));
    assert!(
        spec.flash.is_some(),
        "board.toml must declare [flash] to generate memory.x"
    );
    println!("cargo:rustc-link-search={}", out.display());
}
