//! `CoreParams` 的参数目录查询（条数、按名查索引）；按索引读取与按名写入见子模块。

mod get;
mod set;

use crate::{CoreParams, PARAM_TABLE};

impl CoreParams {
    pub const fn param_count() -> usize {
        PARAM_TABLE.len()
    }

    pub fn find_index(ap_name: &str) -> Option<usize> {
        PARAM_TABLE.iter().position(|p| p.ap_name == ap_name)
    }
}
