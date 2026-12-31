//! 磁力计驱动编解码的聚合门面（每颗芯片一个文件）。

pub mod ist8310;
pub mod qmc5883l;

pub use crate::rm3100;
