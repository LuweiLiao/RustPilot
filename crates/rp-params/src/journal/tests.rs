//! 日志测试：往返、A/B 交替、损坏回退、掉电截断与扩展参数日志。

use super::storage::{MemError, MemStorage};
use super::*;
use crate::{crc32_ieee, CoreParams, ExtendedParams, EXTENDED_PARAM_COUNT};

#[test]
fn save_and_load_roundtrip_preserves_all_params() {
    let mut mem = MemStorage::<16384>::new(0xFF);
    let storage = ParamStorage::default();

    let mut saved = CoreParams::default();
    saved.set_ap_by_name("ATC_RAT_RLL_P", 0.245).unwrap();
    saved.set_ap_by_name("WPNAV_SPEED", 950.0).unwrap(); // 9.5 m/s
    saved.set_ap_by_name("INS_HNTCH_ENABLE", 0.0).unwrap();
    saved.set_ap_by_name("FRAME_CLASS", 7.0).unwrap();
    saved.set_ap_by_name("BATT_LOW_VOLT", 22.2).unwrap();

    let save_rep = storage.save(&mut mem, &saved).unwrap();
    assert_eq!(save_rep.slot, SlotId::A);
    assert_eq!(save_rep.seq, 1);
    assert_eq!(
        save_rep.bytes_written,
        ParamStorage::frame_len(CoreParams::param_count())
    );

    // 交叉核验整帧单次 crc32_ieee 与流式计算结果严格一致
    let stored_crc = u32::from_le_bytes(
        mem.data[save_rep.bytes_written - CRC_LEN..save_rep.bytes_written]
            .try_into()
            .unwrap(),
    );
    assert_eq!(
        stored_crc,
        crc32_ieee(&mem.data[..save_rep.bytes_written - CRC_LEN])
    );

    let mut reloaded = CoreParams::default();
    let load_rep = storage.load(&mut mem, &mut reloaded).unwrap();
    assert_eq!(load_rep.slot, SlotId::A);
    assert_eq!(load_rep.seq, 1);
    assert_eq!(load_rep.applied, CoreParams::param_count() as u16);
    assert_eq!(load_rep.ignored, 0);

    assert!((reloaded.roll_rate_kp - 0.245).abs() < 1e-6);
    assert!((reloaded.wpnav_speed_mps - 9.5).abs() < 1e-5);
    assert!(!reloaded.harmonic_notch_enable);
    assert_eq!(reloaded.frame_class, 7);
    assert!((reloaded.batt_low_volt - 22.2).abs() < 1e-5);
}

#[test]
fn alternating_saves_select_highest_seq() {
    let mut mem = MemStorage::<16384>::new(0x00);
    let storage = ParamStorage::default();

    let expected_slots = [SlotId::A, SlotId::B, SlotId::A, SlotId::B, SlotId::A];
    for (idx, &expected_slot) in expected_slots.iter().enumerate() {
        let seq_expected = (idx as u32) + 1;
        let mut p = CoreParams::default();
        let speed_cm_s = 300.0 + (seq_expected as f32) * 100.0;
        p.set_ap_by_name("WPNAV_SPEED", speed_cm_s).unwrap();

        let rep = storage.save(&mut mem, &p).unwrap();
        assert_eq!(rep.slot, expected_slot);
        assert_eq!(rep.seq, seq_expected);

        let mut out = CoreParams::default();
        let lrep = storage.load(&mut mem, &mut out).unwrap();
        assert_eq!(lrep.slot, expected_slot);
        assert_eq!(lrep.seq, seq_expected);
        assert!((out.wpnav_speed_mps - speed_cm_s * 0.01).abs() < 1e-4);
    }
}

#[test]
fn corrupted_newer_slot_falls_back_to_intact_other_slot() {
    let mut mem = MemStorage::<16384>::new(0xFF);
    let storage = ParamStorage::default();

    let mut v1 = CoreParams::default();
    v1.set_ap_by_name("ATC_RAT_YAW_P", 0.31).unwrap();
    let r1 = storage.save(&mut mem, &v1).unwrap();
    assert_eq!(r1.slot, SlotId::A);

    let mut v2 = CoreParams::default();
    v2.set_ap_by_name("ATC_RAT_YAW_P", 0.62).unwrap();
    let r2 = storage.save(&mut mem, &v2).unwrap();
    assert_eq!(r2.slot, SlotId::B);
    assert_eq!(r2.seq, 2);

    // 破坏 Slot B 中间一个字节（模拟位翻转/写入损坏）
    mem.data[DEFAULT_SLOT_B_OFFSET + HEADER_LEN + 17] ^= 0x40;

    let mut recovered = CoreParams::default();
    let lrep = storage.load(&mut mem, &mut recovered).unwrap();
    assert_eq!(lrep.slot, SlotId::A);
    assert_eq!(lrep.seq, 1);
    assert!((recovered.yaw_rate_kp - 0.31).abs() < 1e-6);

    // 下一次保存必须优先覆盖已损坏的 Slot B，而不覆盖唯一完好的 Slot A
    let mut v3 = CoreParams::default();
    v3.set_ap_by_name("ATC_RAT_YAW_P", 0.44).unwrap();
    let r3 = storage.save(&mut mem, &v3).unwrap();
    assert_eq!(r3.slot, SlotId::B);
    assert_eq!(r3.seq, 2);

    let mut after_heal = CoreParams::default();
    let lrep2 = storage.load(&mut mem, &mut after_heal).unwrap();
    assert_eq!(lrep2.slot, SlotId::B);
    assert_eq!(lrep2.seq, 2);
    assert!((after_heal.yaw_rate_kp - 0.44).abs() < 1e-6);
}

#[test]
fn power_loss_truncation_mid_write_falls_back_to_previous_slot() {
    let frame_len = ParamStorage::frame_len(CoreParams::param_count());
    // 在帧头中途、记录中途、CRC 中途多个断电点逐一验证
    for cut_at in [2usize, 8, HEADER_LEN + 5, HEADER_LEN + 123, frame_len - 2] {
        let mut mem = MemStorage::<16384>::new(0xFF);
        let storage = ParamStorage::default();

        // 先正常写 Slot A (seq=1) 和 Slot B (seq=2)
        let mut p1 = CoreParams::default();
        p1.set_ap_by_name("WPNAV_RADIUS", 350.0).unwrap();
        storage.save(&mut mem, &p1).unwrap();

        let mut p2 = CoreParams::default();
        p2.set_ap_by_name("WPNAV_RADIUS", 650.0).unwrap();
        storage.save(&mut mem, &p2).unwrap();

        // 第 3 次写入目标为 Slot A (seq=3)，但在写入 `cut_at` 字节后突然掉电
        let mut p3 = CoreParams::default();
        p3.set_ap_by_name("WPNAV_RADIUS", 900.0).unwrap();
        mem.arm_power_cut(cut_at);
        let err = storage.save(&mut mem, &p3).unwrap_err();
        assert_eq!(err, JournalError::Storage(MemError::PowerLost));
        mem.disarm_power_cut();

        // 重启后必须无损回退到 Slot B (seq=2)
        let mut restored = CoreParams::default();
        let lrep = storage.load(&mut mem, &mut restored).unwrap();
        assert_eq!(lrep.slot, SlotId::B, "cut_at={cut_at}");
        assert_eq!(lrep.seq, 2, "cut_at={cut_at}");
        assert!(
            (restored.wpnav_radius_m - 6.5).abs() < 1e-5,
            "cut_at={cut_at}"
        );
    }
}

#[test]
fn load_ignores_unknown_legacy_params_and_keeps_defaults_for_missing_params() {
    let mut mem = MemStorage::<16384>::new(0xFF);
    let storage = ParamStorage::default();

    // 手工构造一帧仅含 2 条记录的有效帧：1 条旧版废弃参数 + 1 条现存参数
    let mut frame = [0u8; HEADER_LEN + 2 * RECORD_LEN + CRC_LEN];
    frame[0..4].copy_from_slice(&SLOT_MAGIC);
    frame[4..6].copy_from_slice(&SCHEMA_VERSION.to_le_bytes());
    frame[6..10].copy_from_slice(&42u32.to_le_bytes());
    frame[10..12].copy_from_slice(&2u16.to_le_bytes());

    // Record 0: 未知旧参数 "LEGACY_PARAM_X"
    let r0 = HEADER_LEN;
    frame[r0..r0 + 14].copy_from_slice(b"LEGACY_PARAM_X");
    frame[r0 + 16..r0 + 20].copy_from_slice(&123.45f32.to_le_bytes());

    // Record 1: 已知参数 "WPNAV_SPEED" = 1100.0 cm/s (11.0 m/s)
    let r1 = HEADER_LEN + RECORD_LEN;
    frame[r1..r1 + 11].copy_from_slice(b"WPNAV_SPEED");
    frame[r1 + 16..r1 + 20].copy_from_slice(&1100.0f32.to_le_bytes());

    let crc = crc32_ieee(&frame[..HEADER_LEN + 2 * RECORD_LEN]);
    frame[HEADER_LEN + 2 * RECORD_LEN..].copy_from_slice(&crc.to_le_bytes());

    mem.write(DEFAULT_SLOT_B_OFFSET, &frame).unwrap();

    // 传入一个被改脏的 CoreParams，确认缺失参数会被恢复为默认值而非保留脏值
    let mut params = CoreParams {
        roll_rate_kp: 0.999,
        ..Default::default()
    };

    let rep = storage.load(&mut mem, &mut params).unwrap();
    assert_eq!(rep.slot, SlotId::B);
    assert_eq!(rep.seq, 42);
    assert_eq!(rep.record_count, 2);
    assert_eq!(rep.applied, 1);
    assert_eq!(rep.ignored, 1);
    assert!((params.wpnav_speed_mps - 11.0).abs() < 1e-5);
    assert!((params.roll_rate_kp - CoreParams::default().roll_rate_kp).abs() < 1e-6);
}

#[test]
fn blank_storage_and_undersized_slot_return_expected_errors() {
    let mut mem = MemStorage::<16384>::new(0xFF);
    let storage = ParamStorage::default();
    let mut params = CoreParams {
        roll_rate_kp: 0.222,
        ..Default::default()
    };

    assert_eq!(
        storage.load(&mut mem, &mut params),
        Err(JournalError::NoValidSlot)
    );
    // 失败时不得篡改原参数
    assert!((params.roll_rate_kp - 0.222).abs() < 1e-6);

    let tiny = ParamStorage::new(0, 64, 64);
    assert_eq!(
        tiny.save(&mut mem, &params),
        Err(JournalError::SlotTooSmall)
    );
}

#[test]
fn fram_32k_full_86_param_roundtrip_and_power_loss_recovery() {
    let mut fram = MemStorage::<32_768>::new(0xFF);
    let storage = ParamStorage::for_fram_32k();

    assert_eq!(CoreParams::param_count(), 252);
    assert_eq!(CURRENT_FRAME_LEN, 5056);
    assert_eq!(
        ParamStorage::frame_len(CoreParams::param_count()),
        CURRENT_FRAME_LEN
    );
    const { assert!(CURRENT_FRAME_LEN < DEFAULT_SLOT_SIZE) };
    const { assert!(CURRENT_FRAME_LEN < FRAM_32K_SLOT_SIZE) };

    // 将全部 252 项参数改写为与默认值不同的合法值
    let mut customized = CoreParams::const_default();
    let mut expected_ap = [0.0f32; 252];
    for (idx, meta) in crate::PARAM_TABLE.iter().enumerate() {
        let candidate = if (meta.max - meta.default_ap).abs() > 1e-4 {
            meta.max
        } else {
            meta.min
        };
        customized.set_ap_by_name(meta.ap_name, candidate).unwrap();
        expected_ap[idx] = candidate;
    }

    // 第 1 次写入 Slot A (seq=1)
    let r1 = storage.save(&mut fram, &customized).unwrap();
    assert_eq!(r1.slot, SlotId::A);
    assert_eq!(r1.seq, 1);
    assert_eq!(r1.bytes_written, CURRENT_FRAME_LEN);

    // 全量加载并逐一核验全部 86 项参数（含 v0.4 传感器校准/电池/安全开关/DShot）
    let mut reloaded = CoreParams::const_default();
    let l1 = storage.load(&mut fram, &mut reloaded).unwrap();
    assert_eq!(l1.slot, SlotId::A);
    assert_eq!(l1.seq, 1);
    assert_eq!(l1.record_count, 252);
    assert_eq!(l1.applied, 252);
    assert_eq!(l1.ignored, 0);

    for (idx, &want) in expected_ap.iter().enumerate() {
        let (meta, got) = reloaded.get_ap_by_index(idx).unwrap();
        let tol = 1e-3 * want.abs().max(1.0);
        assert!(
            (got - want).abs() <= tol,
            "FRAM 86-param roundtrip mismatch for {}: got {}, expected {}",
            meta.ap_name,
            got,
            want
        );
    }

    // 模拟向 Slot B (seq=2) 写入到第 70 项参数（传感器校准区）中途突发断电
    let mut updated = customized;
    updated.set_ap_by_name("FENCE_RADIUS", 555.0).unwrap();
    updated.set_ap_by_name("Q_TRANSITION_MS", 9000.0).unwrap();
    updated.set_ap_by_name("INS_ACCOFFS_X", -0.42).unwrap();
    updated.set_ap_by_name("COMPASS_OFS_Z", 215.5).unwrap();
    updated.set_ap_by_name("BATT_VOLT_MULT", 18.25).unwrap();
    updated.set_ap_by_name("BRD_SAFETY_DEFLT", 1.0).unwrap();
    updated.set_ap_by_name("MOT_PWM_TYPE", 6.0).unwrap();
    fram.arm_power_cut(HEADER_LEN + 70 * RECORD_LEN + 7);
    assert_eq!(
        storage.save(&mut fram, &updated),
        Err(JournalError::Storage(MemError::PowerLost))
    );
    fram.disarm_power_cut();

    // 重启恢复必须回退至完好的 Slot A (seq=1)，全部 86 项参数零损
    let mut after_cut = CoreParams::const_default();
    let l2 = storage.load(&mut fram, &mut after_cut).unwrap();
    assert_eq!(l2.slot, SlotId::A);
    assert_eq!(l2.seq, 1);
    assert_eq!(l2.applied, 252);
    assert!((after_cut.fence_radius_m - expected_ap[49]).abs() < 1e-3);
    assert!((after_cut.ins_accoffs_x - expected_ap[64]).abs() < 1e-3);

    // 再次完整保存将覆盖损坏的 Slot B 并推进至 seq=2
    let r2 = storage.save(&mut fram, &updated).unwrap();
    assert_eq!(r2.slot, SlotId::B);
    assert_eq!(r2.seq, 2);

    let mut final_params = CoreParams::const_default();
    let l3 = storage.load(&mut fram, &mut final_params).unwrap();
    assert_eq!(l3.slot, SlotId::B);
    assert_eq!(l3.seq, 2);
    assert_eq!(l3.applied, 252);
    assert!((final_params.fence_radius_m - 555.0).abs() < 1e-3);
    assert!((final_params.q_transition_s - 9.0).abs() < 1e-4);
    assert!((final_params.ins_accoffs_x - (-0.42)).abs() < 1e-4);
    assert!((final_params.compass_ofs_z - 215.5).abs() < 1e-3);
    assert!((final_params.batt_volt_mult - 18.25).abs() < 1e-4);
    assert!(final_params.brd_safety_deflt);
    assert_eq!(final_params.mot_pwm_type, 6);
}

#[test]
fn extended_fram_log_roundtrip_uses_compact_index_records() {
    let storage = ExtendedParamStorage::for_fram_32k();
    let mut fram = MemStorage::<32_768>::new(0xFF);
    let mut params = ExtendedParams::default();
    params.set_ap_by_name("ctl_bw", 100.0).unwrap();
    let save = storage.save(&mut fram, &params).unwrap();
    assert_eq!(save.slot, SlotId::A);
    assert_eq!(save.seq, 1);
    assert_eq!(save.bytes_written, EXTENDED_FRAME_LEN);

    let mut loaded = ExtendedParams::default();
    let report = storage.load(&mut fram, &mut loaded).unwrap();
    assert_eq!(report.applied, EXTENDED_PARAM_COUNT as u16);
    let index = ExtendedParams::<768>::find_index("ctl_bw").unwrap();
    assert!((loaded.get_ap_by_index(index).unwrap().1 - 100.0).abs() < 1e-6);
}
