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
    use crate::journal::v2_log::{V2_HEADER_LEN, V2_RECORD_LEN};
    use crate::journal::{
        detect_foreign_nv_layout, ByteStorage, ForeignNvKind, JournalError, ParamStorage,
        V2Journal, V2_VALID,
    };

    struct Mem<const N: usize>([u8; N]);
    impl<const N: usize> ByteStorage for Mem<N> {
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

    #[test]
    fn torn_write_crc_stops_scan_without_losing_prior_records() {
        let mut store = Mem([0xff; 128]);
        let journal = V2Journal::new(0, 64, 64);
        journal
            .append(
                &mut store,
                fnv1a_32("ATC_RAT_RLL_P"),
                0.25f32.to_bits(),
                V2_VALID,
                0,
            )
            .unwrap();
        journal
            .append(
                &mut store,
                fnv1a_32("ATC_RAT_PIT_P"),
                0.30f32.to_bits(),
                V2_VALID,
                0,
            )
            .unwrap();
        // Corrupt the second record's payload (simulating a mid-write brownout).
        store.0[V2_HEADER_LEN + V2_RECORD_LEN + 5] ^= 0x55;
        let mut params = crate::CoreParams::default();
        assert_eq!(
            journal.load_core_params(&mut store, &mut params).unwrap(),
            1
        );
        assert!((params.roll_rate_kp - 0.25).abs() < 1e-6);
    }

    #[test]
    fn full_unique_bank_returns_slot_too_small_and_power_loss_rolls_back() {
        let mut store = Mem([0xff; 128]);
        let journal = V2Journal::new(0, 64, 64); // capacity = 3 records per bank
        journal.append(&mut store, 1, 10, V2_VALID, 0).unwrap();
        journal.append(&mut store, 2, 20, V2_VALID, 0).unwrap();
        journal.append(&mut store, 3, 30, V2_VALID, 0).unwrap();
        let err = journal.append(&mut store, 4, 40, V2_VALID, 0).unwrap_err();
        assert_eq!(err, JournalError::SlotTooSmall);

        // Simulate power loss after corrupting newer bank B header: active bank falls back to A.
        store.0[64] ^= 0xff;
        let mut count = 0usize;
        journal.for_each(&mut store, |_| count += 1).unwrap();
        assert_eq!(count, 3);
    }

    #[test]
    fn foreign_ardupilot_fram_is_detected_and_refused() {
        let mut store = Mem([0x00; 128]);
        store.0[0] = 0x50;
        store.0[1] = 0x41;
        assert_eq!(
            detect_foreign_nv_layout(&store.0[..16]),
            ForeignNvKind::ArduPilotFram
        );
        let journal = V2Journal::new(0, 64, 64);
        assert_eq!(
            journal.append(&mut store, 1, 2, V2_VALID, 0).unwrap_err(),
            JournalError::ForeignNvLayout
        );
    }

    #[test]
    fn migrate_rpp1_writes_to_opposite_bank_and_roundtrips() {
        let mut store = Mem([0xff; 32 * 1024]);
        let legacy = ParamStorage::new(0, 16 * 1024, 16 * 1024);
        let mut original = crate::CoreParams::default();
        original.set_ap_by_name("ATC_RAT_RLL_P", 0.215).unwrap();
        original.set_ap_by_name("WPNAV_SPEED", 750.0).unwrap();
        legacy.save(&mut store, &original).unwrap();

        let journal = V2Journal::for_fram_32k();
        let mut migrated = crate::CoreParams::default();
        assert!(journal.migrate_rpp1(&mut store, &mut migrated).unwrap());
        // Source bank A still holds RPP1 magic intact; RPP2 lives in bank B.
        assert_eq!(&store.0[0..4], b"RPP1");
        assert_eq!(&store.0[16 * 1024..16 * 1024 + 4], b"RPP2");

        let mut loaded = crate::CoreParams::default();
        let applied = journal.load_core_params(&mut store, &mut loaded).unwrap();
        assert_eq!(applied, crate::CoreParams::param_count());
        assert!((loaded.roll_rate_kp - 0.215).abs() < 1e-6);
        assert!((loaded.wpnav_speed_mps - 7.5).abs() < 1e-5);
    }
}
