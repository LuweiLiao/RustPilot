use super::fnv1a_32;
use crate::{EXTENDED_PARAM_TABLE, PARAM_TABLE};

#[test]
fn all_parameter_name_hashes_are_collision_free() {
    let total = PARAM_TABLE.len() + EXTENDED_PARAM_TABLE.len();
    let mut i = 0;
    while i < total {
        let a = if i < PARAM_TABLE.len() {
            PARAM_TABLE[i].ap_name
        } else {
            EXTENDED_PARAM_TABLE[i - PARAM_TABLE.len()].ap_name
        };
        let mut j = i + 1;
        while j < total {
            let b = if j < PARAM_TABLE.len() {
                PARAM_TABLE[j].ap_name
            } else {
                EXTENDED_PARAM_TABLE[j - PARAM_TABLE.len()].ap_name
            };
            assert!(fnv1a_32(a) != fnv1a_32(b), "FNV collision: {a} and {b}");
            j += 1;
        }
        i += 1;
    }
}
