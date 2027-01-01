use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=board.toml");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=memory.x");

    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let spec = board_gen::generate_from_file_to_out_dir("board.toml", &out)
        .unwrap_or_else(|e| panic!("{e}"));
    // 链接脚本只从 OUT_DIR 取；缺少 [flash] 时不能退回到仓库里的旧 memory.x。
    assert!(
        spec.flash.is_some(),
        "board.toml must declare [flash] to generate memory.x"
    );
    // 链接器解析 `INCLUDE memory.x` 时先查包根目录，再查 -L 路径，
    // 所以包根的手写 memory.x 会盖过生成版本，两者必须一致。
    if let Ok(checked_in) = fs::read_to_string("memory.x") {
        let generated = fs::read_to_string(out.join("memory.x")).unwrap();
        assert!(
            board_gen::linker_directives(&checked_in) == board_gen::linker_directives(&generated),
            "memory.x disagrees with board.toml; the linker would use memory.x. \
             Compare it with {}",
            out.join("memory.x").display()
        );
    }
    println!("cargo:rustc-link-search={}", out.display());
}
