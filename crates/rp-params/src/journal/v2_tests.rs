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

#[cfg(test)]
mod load_tests {
    use super::*;
    use crate::journal::{ByteStorage, V2Journal, V2_VALID};
    struct Mem([u8; 128]);
    impl ByteStorage for Mem {
        type Error = ();
        fn read(&mut self, o: usize, b: &mut [u8]) -> Result<(), ()> {
            b.copy_from_slice(&self.0[o..o + b.len()]);
            Ok(())
        }
        fn write(&mut self, o: usize, d: &[u8]) -> Result<(), ()> {
            self.0[o..o + d.len()].copy_from_slice(d);
            Ok(())
        }
    }
    #[test]
    fn load_core_params_roundtrip_ignores_unknown_keys() {
        let mut store = Mem([0xff; 128]);
        let journal = V2Journal::new(0, 64, 64);
        journal
            .append(
                &mut store,
                fnv1a_32("ATC_RAT_RLL_P"),
                0.42f32.to_bits(),
                V2_VALID,
                0,
            )
            .unwrap();
        journal
            .append(&mut store, 0xfeed_beef, 99.0f32.to_bits(), V2_VALID, 0)
            .unwrap();
        let mut params = crate::CoreParams::default();
        assert_eq!(
            journal.load_core_params(&mut store, &mut params).unwrap(),
            1
        );
        assert!((params.get_ap_by_index(0).unwrap().1 - 0.42).abs() < 1e-6);
    }
}
