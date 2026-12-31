//! crate 级单元测试：参数表、默认值、读写往返、单位换算、CRC32 与 DEVID。

use super::*;

#[test]
fn extended_catalog_matches_mission_planner_metadata_and_roundtrips() {
    assert_eq!(EXTENDED_PARAM_COUNT, 735);
    assert_eq!(EXTENDED_PARAM_TABLE.len(), 735);
    let mut ext = ExtendedParams::<768>::default();
    let idx = ExtendedParams::<768>::find_index("ctl_bw").unwrap();
    let (meta, default_value) = ext.get_ap_by_index(idx).unwrap();
    assert_eq!(meta.ap_name, "ctl_bw");
    assert!(default_value.is_finite());
    let value = if meta.min <= 1.0 && 1.0 <= meta.max {
        1.0
    } else {
        meta.default_ap
    };
    ext.set_ap_by_name(meta.ap_name, value).unwrap();
    assert_eq!(ext.get_ap_by_index(idx).unwrap().1, value);
}

#[test]
fn param_table_has_exact_252_unique_entries_and_preserves_first_86() {
    assert_eq!(CoreParams::param_count(), 252);
    assert_eq!(PARAM_TABLE.len(), 252);

    let expected_first_64 = [
        "ATC_RAT_RLL_P",
        "ATC_RAT_RLL_I",
        "ATC_RAT_RLL_D",
        "ATC_RAT_PIT_P",
        "ATC_RAT_PIT_I",
        "ATC_RAT_PIT_D",
        "ATC_RAT_YAW_P",
        "ATC_ANG_RLL_P",
        "ATC_ANG_PIT_P",
        "WPNAV_SPEED",
        "WPNAV_RADIUS",
        "INS_GYRO_FILTER",
        "INS_HNTCH_ENABLE",
        "FRAME_CLASS",
        "ALLOC_MODE",
        "SCR_ENABLE",
        "SCR_HEAP_SIZE",
        "SCR_VM_I_COUNT",
        "BATT_LOW_VOLT",
        "BATT_CRT_VOLT",
        "ATC_RAT_YAW_I",
        "ATC_RAT_YAW_D",
        "ATC_ANG_YAW_P",
        "ATC_THR_MIX_MAN",
        "MOT_THST_HOVER",
        "WPNAV_SPEED_UP",
        "WPNAV_SPEED_DN",
        "WPNAV_ACCEL",
        "PSC_POSZ_P",
        "PSC_VELZ_P",
        "PSC_POSXY_P",
        "PSC_VELXY_P",
        "RTL_ALT",
        "LAND_SPEED",
        "LOIT_SPEED",
        "NAVL1_PERIOD",
        "NAVL1_DAMPING",
        "TECS_CRUISE_THR",
        "TECS_CLMB_MAX",
        "TECS_SINK_MAX",
        "ARSPD_FBW_MIN",
        "ARSPD_FBW_MAX",
        "Q_ENABLE",
        "Q_TRANSITION_MS",
        "Q_ASSIST_SPEED",
        "FENCE_ENABLE",
        "FENCE_TYPE",
        "FENCE_ACTION",
        "FENCE_ALT_MAX",
        "FENCE_RADIUS",
        "RALLY_LIMIT_KM",
        "INS_HNTCH_FREQ",
        "INS_HNTCH_BW",
        "INS_HNTCH_HMNCS",
        "INS_HNTCH_ATT",
        "AHRS_TRIM_X",
        "AHRS_TRIM_Y",
        "EK3_ENABLE",
        "FRAME_TYPE",
        "RC_PROTOCOLS",
        "GPS_TYPE",
        "CAN_P1_DRIVER",
        "FS_THR_ENABLE",
        "ARMING_CHECK",
    ];
    for (i, &name) in expected_first_64.iter().enumerate() {
        assert_eq!(PARAM_TABLE[i].ap_name, name, "index {i} changed");
    }

    let expected_v04_22 = [
        "INS_ACCOFFS_X",
        "INS_ACCOFFS_Y",
        "INS_ACCOFFS_Z",
        "INS_ACCSCAL_X",
        "INS_ACCSCAL_Y",
        "INS_ACCSCAL_Z",
        "INS_GYROFFS_X",
        "INS_GYROFFS_Y",
        "INS_GYROFFS_Z",
        "COMPASS_OFS_X",
        "COMPASS_OFS_Y",
        "COMPASS_OFS_Z",
        "COMPASS_DIA_X",
        "COMPASS_DIA_Y",
        "COMPASS_DIA_Z",
        "BATT_MONITOR",
        "BATT_VOLT_MULT",
        "BATT_AMP_PERVLT",
        "BATT_AMP_OFFSET",
        "BRD_SAFETY_DEFLT",
        "NTF_BUZZ_TYPES",
        "MOT_PWM_TYPE",
    ];
    for (offset, &name) in expected_v04_22.iter().enumerate() {
        assert_eq!(
            PARAM_TABLE[64 + offset].ap_name,
            name,
            "v0.4 param index {} mismatch",
            64 + offset
        );
    }

    // 无重名检查
    for (i, a) in PARAM_TABLE.iter().enumerate() {
        for (j, b) in PARAM_TABLE.iter().enumerate().skip(i + 1) {
            assert_ne!(a.ap_name, b.ap_name, "duplicate param at {i} and {j}");
        }
    }
}

#[test]
fn rc_auxiliary_options_roundtrip() {
    let mut p = CoreParams::const_default();
    for (name, value) in [
        ("RC5_OPTION", 31.0),
        ("RC6_OPTION", 32.0),
        ("RC7_OPTION", 41.0),
        ("RC8_OPTION", 153.0),
    ] {
        let idx = p.set_ap_by_name(name, value).unwrap();
        assert_eq!(p.get_ap_by_index(idx).unwrap().1, value);
    }
    assert_eq!(p.rc5_option, RC_OPTION_MOTOR_ESTOP);
    assert_eq!(p.rc6_option, RC_OPTION_MOTOR_INTERLOCK);
    assert_eq!(p.rc7_option, RC_OPTION_ARM_DISARM);
    assert_eq!(p.rc8_option, RC_OPTION_ARM_DISARM_AIRMODE);
}

#[test]
fn const_default_matches_all_86_table_defaults() {
    const STATIC_DEFAULTS: CoreParams = CoreParams::const_default();
    let dyn_defaults = CoreParams::default();

    for idx in 0..CoreParams::param_count() {
        let (meta_c, val_c) = STATIC_DEFAULTS.get_ap_by_index(idx).unwrap();
        let (_, val_d) = dyn_defaults.get_ap_by_index(idx).unwrap();
        assert!(
            (val_c - val_d).abs() < 1e-6,
            "const vs default mismatch at {idx}"
        );
        assert!(
            (val_c - meta_c.default_ap).abs() <= 1e-3 * meta_c.default_ap.abs().max(1.0),
            "param {} default mismatch: got {}, expected {}",
            meta_c.ap_name,
            val_c,
            meta_c.default_ap
        );
        assert!(
            meta_c.default_ap >= meta_c.min && meta_c.default_ap <= meta_c.max,
            "param {} default {} outside [{}, {}]",
            meta_c.ap_name,
            meta_c.default_ap,
            meta_c.min,
            meta_c.max
        );
    }
}

#[test]
fn ap_unit_conversion_keeps_kernel_pure_si() {
    let mut p = CoreParams::default();
    assert!((p.wpnav_speed_mps - 5.0).abs() < 1e-6);
    let idx = p.set_ap_by_name("WPNAV_SPEED", 850.0).unwrap();
    assert!((p.wpnav_speed_mps - 8.5).abs() < 1e-6);
    let (_, ap_val) = p.get_ap_by_index(idx).unwrap();
    assert!((ap_val - 850.0).abs() < 1e-4);

    // 验证新增参数的 cm/s, cm/s^2, cm, %, ms, km -> SI 换算
    p.set_ap_by_name("WPNAV_SPEED_UP", 350.0).unwrap();
    assert!((p.wpnav_speed_up_mps - 3.5).abs() < 1e-6);

    p.set_ap_by_name("WPNAV_SPEED_DN", 220.0).unwrap();
    assert!((p.wpnav_speed_dn_mps - 2.2).abs() < 1e-6);

    p.set_ap_by_name("WPNAV_ACCEL", 400.0).unwrap();
    assert!((p.wpnav_accel_mps2 - 4.0).abs() < 1e-6);

    p.set_ap_by_name("RTL_ALT", 3500.0).unwrap();
    assert!((p.rtl_alt_m - 35.0).abs() < 1e-5);

    p.set_ap_by_name("LAND_SPEED", 75.0).unwrap();
    assert!((p.land_speed_mps - 0.75).abs() < 1e-6);

    p.set_ap_by_name("LOIT_SPEED", 1800.0).unwrap();
    assert!((p.loit_speed_mps - 18.0).abs() < 1e-5);

    p.set_ap_by_name("TECS_CRUISE_THR", 60.0).unwrap();
    assert!((p.tecs_cruise_thr - 0.60).abs() < 1e-6);

    p.set_ap_by_name("Q_TRANSITION_MS", 7500.0).unwrap();
    assert!((p.q_transition_s - 7.5).abs() < 1e-5);

    p.set_ap_by_name("RALLY_LIMIT_KM", 12.5).unwrap();
    assert!((p.rally_limit_m - 12500.0).abs() < 1e-3);
}

#[test]
fn all_86_params_roundtrip_and_range_checks() {
    let mut p = CoreParams::default();
    for (idx, meta) in PARAM_TABLE.iter().enumerate() {
        // 越界拒绝
        let below = meta.min - 1.0;
        assert_eq!(
            p.set_ap_by_name(meta.ap_name, below),
            Err(ParamError::OutOfRange),
            "param {} should reject below min {}",
            meta.ap_name,
            below
        );
        let above = meta.max + 1.0;
        assert_eq!(
            p.set_ap_by_name(meta.ap_name, above),
            Err(ParamError::OutOfRange),
            "param {} should reject above max {}",
            meta.ap_name,
            above
        );
        // 写入边界 min 与 max 均应成功回读
        for &target in &[meta.min, meta.max] {
            let written_idx = p.set_ap_by_name(meta.ap_name, target).unwrap();
            assert_eq!(written_idx, idx);
            let (_, got) = p.get_ap_by_index(idx).unwrap();
            let tol = 1e-3 * target.abs().max(1.0);
            assert!(
                (got - target).abs() <= tol,
                "param {} roundtrip failed: wrote {}, got {}",
                meta.ap_name,
                target,
                got
            );
        }
    }
}

#[test]
fn ap_names_respect_mavlink_16_byte_limit() {
    for meta in PARAM_TABLE {
        assert!(
            !meta.ap_name.is_empty() && meta.ap_name.len() <= 16,
            "param {} violates 1..=16 byte limit",
            meta.ap_name
        );
        assert!(
            meta.ap_name.is_ascii(),
            "param {} must be ASCII",
            meta.ap_name
        );
    }
}

#[test]
fn rejects_nan_and_out_of_range() {
    let mut p = CoreParams::default();
    assert_eq!(
        p.set_ap_by_name("ATC_RAT_RLL_P", f32::NAN),
        Err(ParamError::NonFinite)
    );
    assert_eq!(
        p.set_ap_by_name("FENCE_ALT_MAX", f32::INFINITY),
        Err(ParamError::NonFinite)
    );
    assert_eq!(
        p.set_ap_by_name("ATC_RAT_RLL_P", 5.0),
        Err(ParamError::OutOfRange)
    );
    assert_eq!(
        p.set_ap_by_name("NO_SUCH_PARAM", 1.0),
        Err(ParamError::NotFound)
    );
}

#[test]
fn v04_calibration_power_safety_and_dshot_params_work() {
    let mut p = CoreParams::const_default();
    assert_eq!(p.accel_offsets(), [0.0, 0.0, 0.0]);
    assert_eq!(p.accel_scales(), [1.0, 1.0, 1.0]);
    assert_eq!(p.gyro_offsets(), [0.0, 0.0, 0.0]);
    assert_eq!(p.compass_offsets(), [0.0, 0.0, 0.0]);
    assert_eq!(p.compass_diagonals(), [1.0, 1.0, 1.0]);
    assert_eq!(p.batt_monitor, 4);
    assert!((p.batt_volt_mult - 18.0).abs() < 1e-6);
    assert!((p.batt_amp_pervlt - 24.0).abs() < 1e-6);
    assert!((p.batt_amp_offset - 0.0).abs() < 1e-6);
    assert!(p.brd_safety_deflt);
    assert_eq!(p.ntf_buzz_types, 1);
    assert_eq!(p.mot_pwm_type, 6);

    // 写入传感器校准参数
    assert_eq!(p.set_ap_by_name("INS_ACCOFFS_X", -0.15).unwrap(), 64);
    assert_eq!(p.set_ap_by_name("INS_ACCOFFS_Y", 0.22).unwrap(), 65);
    assert_eq!(p.set_ap_by_name("INS_ACCOFFS_Z", -0.08).unwrap(), 66);
    assert_eq!(p.set_ap_by_name("INS_ACCSCAL_X", 1.012).unwrap(), 67);
    assert_eq!(p.set_ap_by_name("INS_ACCSCAL_Y", 0.991).unwrap(), 68);
    assert_eq!(p.set_ap_by_name("INS_ACCSCAL_Z", 1.005).unwrap(), 69);
    assert_eq!(p.set_ap_by_name("INS_GYROFFS_X", 0.004).unwrap(), 70);
    assert_eq!(p.set_ap_by_name("INS_GYROFFS_Y", -0.003).unwrap(), 71);
    assert_eq!(p.set_ap_by_name("INS_GYROFFS_Z", 0.002).unwrap(), 72);
    assert_eq!(p.set_ap_by_name("COMPASS_OFS_X", 145.5).unwrap(), 73);
    assert_eq!(p.set_ap_by_name("COMPASS_OFS_Y", -82.0).unwrap(), 74);
    assert_eq!(p.set_ap_by_name("COMPASS_OFS_Z", 310.25).unwrap(), 75);
    assert_eq!(p.set_ap_by_name("COMPASS_DIA_X", 1.04).unwrap(), 76);
    assert_eq!(p.set_ap_by_name("COMPASS_DIA_Y", 0.96).unwrap(), 77);
    assert_eq!(p.set_ap_by_name("COMPASS_DIA_Z", 1.02).unwrap(), 78);

    assert!((p.accel_offsets()[0] - (-0.15)).abs() < 1e-6);
    assert!((p.accel_scales()[2] - 1.005).abs() < 1e-6);
    assert!((p.gyro_offsets()[1] - (-0.003)).abs() < 1e-6);
    assert!((p.compass_offsets()[2] - 310.25).abs() < 1e-4);
    assert!((p.compass_diagonals()[0] - 1.04).abs() < 1e-6);

    // 电源监测 / 安全开关 / 蜂鸣器 / DShot
    assert_eq!(p.set_ap_by_name("BATT_MONITOR", 4.0).unwrap(), 79);
    assert_eq!(p.set_ap_by_name("BATT_VOLT_MULT", 18.18).unwrap(), 80);
    assert_eq!(p.set_ap_by_name("BATT_AMP_PERVLT", 36.36).unwrap(), 81);
    assert_eq!(p.set_ap_by_name("BATT_AMP_OFFSET", -0.05).unwrap(), 82);
    assert_eq!(p.set_ap_by_name("BRD_SAFETY_DEFLT", 1.0).unwrap(), 83);
    assert_eq!(p.set_ap_by_name("NTF_BUZZ_TYPES", 3.0).unwrap(), 84);
    assert_eq!(p.set_ap_by_name("MOT_PWM_TYPE", 6.0).unwrap(), 85);

    assert_eq!(p.batt_monitor, 4);
    assert!((p.batt_volt_mult - 18.18).abs() < 1e-5);
    assert!((p.batt_amp_pervlt - 36.36).abs() < 1e-5);
    assert!((p.batt_amp_offset - (-0.05)).abs() < 1e-6);
    assert!(p.brd_safety_deflt);
    assert_eq!(p.ntf_buzz_types, 3);
    assert_eq!(p.mot_pwm_type, 6);
}

#[test]
fn crc32_matches_standard_test_vector() {
    assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
}

#[test]
fn ardupilot_devid_encoding_matches_official_decode_devid_vectors() {
    // 官方 decode_devid.py 实测样例：
    // INS_ACC_ID:     SPI(2), bus=1, addr=1, devtype=0x34(ICM42688) => 3408138
    let icm = devid::make_devid(devid::BUS_TYPE_SPI, 1, 1, devid::DEVTYPE_INS_ICM42688);
    assert_eq!(icm, 3_408_138);
    assert_eq!(devid::decode_devid(icm), (2, 1, 1, 0x34));

    // COMPASS_DEV_ID: I2C(1), bus=0, addr=0x0D, devtype=0x0D(QMC5883L) => 855297
    let qmc = devid::make_devid(devid::BUS_TYPE_I2C, 0, 0x0D, devid::DEVTYPE_QMC5883L);
    assert_eq!(qmc, 855_297);
    assert_eq!(devid::decode_devid(qmc), (1, 0, 0x0D, 0x0D));

    // 所有 24-bit DEVID 经 CoreParams f32 参数往返后必须零精度损失
    let mut p = CoreParams::const_default();
    let rm = devid::make_devid(devid::BUS_TYPE_SPI, 2, 1, devid::DEVTYPE_RM3100);
    let idx = p.set_ap_by_name("COMPASS_DEV_ID", rm as f32).unwrap();
    let (_, back) = p.get_ap_by_index(idx).unwrap();
    assert_eq!(back as u32, rm);
}
