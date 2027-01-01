//! Generated ArduPilot-compatible parameter catalog.
use crate::ParamMeta;
mod table_part1;
mod table_part2;
mod table_part3;

const fn combine() -> [ParamMeta; 735] {
    let mut out = [table_part1::PART1[0]; 735];
    let mut i = 0;
    while i < 245 {
        out[i] = table_part1::PART1[i];
        i += 1;
    }
    i = 0;
    while i < 245 {
        out[245 + i] = table_part2::PART2[i];
        i += 1;
    }
    i = 0;
    while i < 245 {
        out[490 + i] = table_part3::PART3[i];
        i += 1;
    }
    out
}
#[allow(clippy::large_const_arrays)]
pub const EXTENDED_PARAM_TABLE_ARRAY: [ParamMeta; 735] = combine();
pub const EXTENDED_PARAM_TABLE: &[ParamMeta] = &EXTENDED_PARAM_TABLE_ARRAY;
pub const EXTENDED_PARAM_COUNT: usize = EXTENDED_PARAM_TABLE.len();
