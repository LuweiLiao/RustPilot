#![forbid(unsafe_code)]

//! `board-gen`：以 `board.toml` 为唯一事实来源，校验硬件资源并生成 Rust 常量与 `memory.x`。

use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

mod codegen;
mod memory_x;
pub mod schema;
mod validate;

#[cfg(test)]
mod tests;

pub use codegen::generate_board_rs;
pub use memory_x::{generate_memory_x, linker_directives};
pub use schema::BoardSpec;
pub use validate::validate_board;

#[derive(Debug)]
pub enum BoardGenError {
    Io(PathBuf, std::io::Error),
    Parse(toml::de::Error),
    Invalid(Vec<String>),
}

impl fmt::Display for BoardGenError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(path, e) => write!(f, "I/O error on {}: {e}", path.display()),
            Self::Parse(e) => write!(f, "invalid board.toml: {e}"),
            Self::Invalid(errors) => {
                write!(f, "board.toml failed {} hardware check(s):", errors.len())?;
                errors.iter().try_for_each(|e| write!(f, "\n  - {e}"))
            }
        }
    }
}

impl std::error::Error for BoardGenError {}

/// 解析 `board.toml` 文本，不做硬件规则校验。
pub fn parse_board_toml(text: &str) -> Result<BoardSpec, BoardGenError> {
    toml::from_str(text).map_err(BoardGenError::Parse)
}

/// 读取、解析并校验 `board.toml`，把 `board_gen.rs`（以及可用时的 `memory.x`）写入 `out_dir`。
pub fn generate_from_file_to_out_dir(
    board_toml: impl AsRef<Path>,
    out_dir: impl AsRef<Path>,
) -> Result<BoardSpec, BoardGenError> {
    let path = board_toml.as_ref();
    let text = fs::read_to_string(path).map_err(|e| BoardGenError::Io(path.into(), e))?;
    let spec = parse_board_toml(&text)?;
    validate_board(&spec).map_err(BoardGenError::Invalid)?;

    let write = |name: &str, body: String| {
        let target = out_dir.as_ref().join(name);
        fs::write(&target, body).map_err(|e| BoardGenError::Io(target, e))
    };
    write("board_gen.rs", generate_board_rs(&spec))?;
    if let Some(script) = generate_memory_x(&spec) {
        write("memory.x", script)?;
    }
    Ok(spec)
}
