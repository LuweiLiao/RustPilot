use super::*;
use crate::FailsafeAction;

#[test]
fn mission_store_crud_advance_and_do_jump() {
    let mut store: MissionStore<64> = MissionStore::new();
    assert!(store.set_expected_count(4));
    assert!(!store.is_complete());

    assert!(store.set_item(MissionItem::local_ned_waypoint(0, 10.0, 0.0, 15.0)));
    assert!(store.set_item(MissionItem::local_ned_waypoint(1, 30.0, 20.0, 20.0)));
    assert!(store.set_item(MissionItem {
        seq: 2,
        command: MAV_CMD_DO_JUMP,
        params: [1.0, 1.0, 0.0, 0.0], // 跳回 WP1 重复 1 次
        ..Default::default()
    }));
    assert!(store.set_item(MissionItem {
        seq: 3,
        command: MAV_CMD_NAV_RETURN_TO_LAUNCH,
        ..Default::default()
    }));

    assert!(store.is_complete());
    assert_eq!(store.len(), 4);
    assert_eq!(store.current_index(), 0);
    assert_eq!(store.get_item(1).unwrap().command, MAV_CMD_NAV_WAYPOINT);

    // 0 -> 1
    assert_eq!(store.advance().unwrap().seq, 1);
    // 1 -> 遇 DO_JUMP(seq=2, repeat=1) 跳回 1
    assert_eq!(store.advance().unwrap().seq, 1);
    // 再次推进：DO_JUMP 次数耗尽 -> 进入 RTL (seq=3)
    assert_eq!(store.advance().unwrap().seq, 3);
    // 结束
    assert!(store.advance().is_none());

    store.reset_to_start();
    assert_eq!(store.current_index(), 0);
}

#[test]
fn geofence_checks_cylinder_altitude_and_polygon() {
    let mut checker = GeoFenceChecker::new(GeoFenceConfig {
        enabled: true,
        max_radius_m: 100.0,
        max_alt_m: 50.0,
        min_alt_enabled: true,
        min_alt_m: 2.0,
        breach_action: FailsafeAction::ReturnToLaunch,
        ..Default::default()
    });
    // 设置 100m x 100m 正方形包含围栏（N in [-50, 50], E in [-50, 50]）
    assert!(checker.set_polygon(&[[-50.0, -50.0], [50.0, -50.0], [50.0, 50.0], [-50.0, 50.0],]));

    // 安全点（内部、半径内、高度 20m）
    let (b_ok, act_ok) = checker.check([10.0, -15.0, -20.0], [0.0, 0.0, 0.0]);
    assert!(!b_ok.any());
    assert_eq!(act_ok, FailsafeAction::None);

    // 越出多边形但未超圆柱半径（N=60, E=0）
    let (b_poly, act_poly) = checker.check([60.0, 0.0, -20.0], [0.0, 0.0, 0.0]);
    assert!(b_poly.polygon && !b_poly.max_radius);
    assert_eq!(act_poly, FailsafeAction::ReturnToLaunch);

    // 同时超圆柱半径与最大高度（N=120, E=30, alt=65m）
    let (b_both, act_both) = checker.check([120.0, 30.0, -65.0], [0.0, 0.0, 0.0]);
    assert!(b_both.max_radius && b_both.max_alt && b_both.polygon);
    assert_eq!(act_both, FailsafeAction::ReturnToLaunch);

    // 低于最小高度保护（alt=1.0m < 2.0m）
    let (b_min, _) = checker.check([0.0, 0.0, -1.0], [0.0, 0.0, 0.0]);
    assert!(b_min.min_alt);
}

#[test]
fn rally_store_selects_nearest_target_to_vehicle() {
    let mut rally: RallyStore<8> = RallyStore::new();
    assert!(rally.add(RallyPoint::from_ned(200.0, 0.0, -15.0)));
    assert!(rally.add(RallyPoint::from_ned(0.0, 300.0, -20.0)));

    // 位于 (180, 10) 时，第一备降点 (200, 0) 比 Home (0, 0) 近得多
    let near_rally = rally.nearest_rtl_target([180.0, 10.0, -30.0], [0.0, 0.0, 0.0]);
    assert!((near_rally[0] - 200.0).abs() < 1e-4);

    // 位于 (15, 10) 时，Home 最近
    let near_home = rally.nearest_rtl_target([15.0, 10.0, -30.0], [0.0, 0.0, 0.0]);
    assert!(near_home[0].abs() < 1e-4 && near_home[1].abs() < 1e-4);
}

#[test]
fn mission_item_converts_global_wgs84_to_local_ned() {
    let home_lat = 300_000_000; // 30.0 deg N
    let home_lon = 1_200_000_000; // 120.0 deg E
                                  // 北移 0.001 deg (~111.3 m), 高度 25 m
    let wp = MissionItem {
        seq: 0,
        frame: MAV_FRAME_GLOBAL_RELATIVE_ALT,
        command: MAV_CMD_NAV_WAYPOINT,
        x_lat_1e7: home_lat + 10_000,
        y_lon_1e7: home_lon,
        z_alt_m: 25.0,
        ..Default::default()
    };
    let ned = wp.to_local_ned(home_lat, home_lon, 50.0);
    assert!(
        (ned[0] - 111.32).abs() < 0.5,
        "expected ~111.3m north, got {}",
        ned[0]
    );
    assert!(ned[1].abs() < 1e-3);
    assert!((ned[2] - (-25.0)).abs() < 1e-3);
}
