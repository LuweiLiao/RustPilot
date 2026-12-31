//! `DroneCanNode` 多流接收解码单元测试。

use super::super::*;

#[test]
fn dronecan_node_decodes_fix2_mag_baro_battery_and_allocation() {
    let mut node = DroneCanNode::new(10);
    let mut enc = TransferEncoder::new();
    let mut frames = [CanFrame::default(); 16];

    // 1) Fix2 (multi-frame 50 bytes)
    let fix_tx = DroneCanGnssFix2 {
        rx_timestamp: TimestampUs(1_000_000),
        source_node_id: 50,
        gnss_timestamp_us: 1_700_000_000_000_000,
        gnss_time_standard: 2,
        num_leap_seconds: 18,
        longitude_deg_1e8: 11_640_740_000,
        latitude_deg_1e8: 3_990_420_000,
        height_ellipsoid_mm: 68_000,
        height_msl_mm: 50_000,
        ned_velocity_mps: [10.5, -2.25, 0.5],
        sats_used: 18,
        status: 3,
        mode: 1,
        sub_mode: 0,
        pdop: 1.25,
    };
    let mut fix_buf = [0u8; 50];
    let fix_len = fix_tx.encode(&mut fix_buf);
    let n_fix = enc
        .encode(
            CanId::message(10, DTID_GNSS_FIX2, 50),
            SIG_GNSS_FIX2,
            &fix_buf[..fix_len],
            TimestampUs(1_000_000),
            &mut frames,
        )
        .unwrap();
    assert!(n_fix >= 8);
    for f in &frames[..n_fix] {
        node.on_rx_frame(f);
    }
    let fix_rx = node.last_fix2().expect("fix2 decoded");
    assert_eq!(fix_rx.source_node_id, 50);
    assert_eq!(fix_rx.latitude_deg_1e8, 3_990_420_000);
    assert_eq!(fix_rx.longitude_deg_1e8, 11_640_740_000);
    assert_eq!(fix_rx.height_msl_mm, 50_000);
    assert_eq!(fix_rx.sats_used, 18);
    assert_eq!(fix_rx.status, 3);
    assert!((fix_rx.ned_velocity_mps[0] - 10.5).abs() < 1e-4);
    assert!((fix_rx.pdop - 1.25).abs() < 1e-2);

    // 2) MagneticFieldStrength (6 bytes single frame)
    let mag_buf = DroneCanMag::encode_ga([0.25, -0.10, 0.45]);
    let n_mag = enc
        .encode(
            CanId::message(10, DTID_MAGNETIC_FIELD_STRENGTH, 51),
            SIG_MAGNETIC_FIELD_STRENGTH,
            &mag_buf,
            TimestampUs(1_010_000),
            &mut frames,
        )
        .unwrap();
    assert_eq!(n_mag, 1);
    node.on_rx_frame(&frames[0]);
    let mag = node.last_mag().expect("mag decoded");
    assert!((mag.magnetic_field_ga[0] - 0.25).abs() < 1e-3);
    assert!((mag.magnetic_field_ga[1] - (-0.10)).abs() < 1e-3);
    assert!((mag.magnetic_field_ga[2] - 0.45).abs() < 1e-3);
    let ut = mag.magnetic_field_ut();
    assert!((ut[2] - 45.0).abs() < 0.1);

    // 3) StaticPressure (6 bytes single frame)
    let baro_buf = DroneCanStaticPressure::encode(101_325.0, 2.5);
    let n_baro = enc
        .encode(
            CanId::message(10, DTID_STATIC_PRESSURE, 52),
            SIG_STATIC_PRESSURE,
            &baro_buf,
            TimestampUs(1_020_000),
            &mut frames,
        )
        .unwrap();
    assert_eq!(n_baro, 1);
    node.on_rx_frame(&frames[0]);
    let baro = node.last_static_pressure().expect("baro decoded");
    assert!((baro.static_pressure_pa - 101_325.0).abs() < 1e-2);
    assert!((baro.static_pressure_variance - 2.5).abs() < 1e-2);

    // 4) BatteryInfo (23 bytes multi-frame)
    let batt_tx = DroneCanBatteryInfo {
        rx_timestamp: TimestampUs(1_030_000),
        source_node_id: 53,
        temperature_k: 300.0,
        voltage_v: 24.5,
        current_a: 18.25,
        average_power_10sec_w: 447.0,
        remaining_capacity_wh: 120.0,
        full_charge_capacity_wh: 150.0,
        hours_to_full_charge: 0.0,
        status_flags: 1,
        state_of_health_pct: 98,
        remaining_pct: 80,
        state_of_charge_pct_stdev: 2,
        battery_id: 0,
        model_instance_id: 0xAABB_CCDD,
    };
    let mut batt_buf = [0u8; 23];
    batt_tx.encode(&mut batt_buf);
    let n_batt = enc
        .encode(
            CanId::message(15, DTID_BATTERY_INFO, 53),
            SIG_BATTERY_INFO,
            &batt_buf,
            TimestampUs(1_030_000),
            &mut frames,
        )
        .unwrap();
    assert_eq!(n_batt, 4);
    for f in &frames[..n_batt] {
        node.on_rx_frame(f);
    }
    let batt = node.last_battery().expect("battery decoded");
    assert!((batt.voltage_v - 24.5).abs() < 0.05);
    assert!((batt.current_a - 18.25).abs() < 0.05);
    assert_eq!(batt.remaining_pct, 80);
    assert_eq!(batt.state_of_health_pct, 98);
    assert_eq!(batt.model_instance_id, 0xAABB_CCDD);

    // 5) Dynamic Node ID Allocation (匿名单帧 DTID=1)
    let alloc_tx = DroneCanAllocation {
        rx_timestamp: TimestampUs(1_040_000),
        source_node_id: 0,
        allocated_node_id: 42,
        first_part_of_unique_id: true,
        unique_id: [1, 2, 3, 4, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        unique_id_len: 6,
    };
    let mut alloc_buf = [0u8; 17];
    let alloc_len = alloc_tx.encode(&mut alloc_buf);
    // 匿名消息包含 14-bit discriminator + 2-bit DTID (1)
    let anon_dtid = (0x1234 << 2) | DTID_DYNAMIC_NODE_ID_ALLOCATION;
    let n_alloc = enc
        .encode(
            CanId::message(30, anon_dtid, 0),
            SIG_DYNAMIC_NODE_ID_ALLOCATION,
            &alloc_buf[..alloc_len],
            TimestampUs(1_040_000),
            &mut frames,
        )
        .unwrap();
    assert_eq!(n_alloc, 1);
    node.on_rx_frame(&frames[0]);
    let alloc = node.last_allocation().expect("allocation decoded");
    assert_eq!(alloc.allocated_node_id, 42);
    assert!(alloc.first_part_of_unique_id);
    assert_eq!(alloc.unique_id_len, 6);
    assert_eq!(&alloc.unique_id[..6], &[1, 2, 3, 4, 5, 6]);

    // 6) 南半球/西半球负经纬高（int37/int27 符号扩展）+ 多流交织接收测试（Fix2 与 BatteryInfo 帧交替到达）
    let fix_sw = DroneCanGnssFix2 {
        rx_timestamp: TimestampUs(2_000_000),
        source_node_id: 50,
        longitude_deg_1e8: -12_241_940_000, // -122.4194 deg
        latitude_deg_1e8: -3_386_880_000,   // -33.8688 deg
        height_ellipsoid_mm: -380_000,
        height_msl_mm: -400_000,
        ned_velocity_mps: [-1.5, 2.5, -0.25],
        sats_used: 12,
        status: 3,
        pdop: 1.5,
        ..DroneCanGnssFix2::default()
    };
    let mut fix_sw_buf = [0u8; 50];
    let sw_len = fix_sw.encode(&mut fix_sw_buf);
    let mut f_fix = [CanFrame::default(); 16];
    let nf = enc
        .encode(
            CanId::message(10, DTID_GNSS_FIX2, 50),
            SIG_GNSS_FIX2,
            &fix_sw_buf[..sw_len],
            TimestampUs(2_000_000),
            &mut f_fix,
        )
        .unwrap();
    let mut f_bat = [CanFrame::default(); 8];
    let nb = enc
        .encode(
            CanId::message(15, DTID_BATTERY_INFO, 53),
            SIG_BATTERY_INFO,
            &batt_buf,
            TimestampUs(2_000_000),
            &mut f_bat,
        )
        .unwrap();
    let max_n = nf.max(nb);
    for i in 0..max_n {
        if i < nf {
            node.on_rx_frame(&f_fix[i]);
        }
        if i < nb {
            node.on_rx_frame(&f_bat[i]);
        }
    }
    let got_sw = node.last_fix2().unwrap();
    assert_eq!(got_sw.longitude_deg_1e8, -12_241_940_000);
    assert_eq!(got_sw.latitude_deg_1e8, -3_386_880_000);
    assert_eq!(got_sw.height_ellipsoid_mm, -380_000);
    assert_eq!(got_sw.height_msl_mm, -400_000);
}
