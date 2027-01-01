//! 飞行状态快照：P2 写入，遥测与外设任务按值读取。类型用 `rp-runtime` 的统一定义。

use core::cell::Cell;

use embassy_sync::blocking_mutex::CriticalSectionMutex;

pub use rp_runtime::state::RtSnapshot;

/// `None` 表示 P2 还没有发布过。
static RT_SNAPSHOT: CriticalSectionMutex<Cell<Option<RtSnapshot>>> =
    CriticalSectionMutex::new(Cell::new(None));

/// 首次发布前读者看到的值：共享默认值，辅助输出 5..=8 取中位。
fn initial_snapshot() -> RtSnapshot {
    RtSnapshot {
        pwm_us: [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500],
        gps_eph: 99.99,
        gps_epv: f32::from(u16::MAX),
        gps_cog_cdeg: u16::MAX,
        ..RtSnapshot::default()
    }
}

/// X7+ 对地面站上报的口径与内核原值不同的字段。
pub(super) fn apply_x7_wire_values(snap: &mut RtSnapshot, pdop: f32, baro_initialized: bool) {
    snap.imu_healthy = snap.attitude_healthy;
    snap.ekf_ok = baro_initialized || snap.position_healthy;
    snap.ekf_flags = 0;
    // `GPS_RAW_INT.eph` 上报 PDOP；epv 与 cog 按未知上报。
    snap.gps_eph = pdop;
    snap.gps_epv = f32::from(u16::MAX);
    snap.gps_cog_cdeg = u16::MAX;
    // `ATTITUDE_TARGET` 的角速率字段上报实测角速率。
    snap.target_rates_rad_s = snap.gyro_rad_s;
    // 油门百分比取 1 号电机输出，而不是遥控杆量。
    snap.throttle_pct = if snap.armed {
        (snap.pwm_us[0].saturating_sub(1000) / 10).min(100) as u8
    } else {
        0
    };
}

#[inline]
pub(super) fn publish_snapshot(snap: RtSnapshot) {
    RT_SNAPSHOT.lock(|c| c.set(Some(snap)));
}

#[inline]
pub fn read_snapshot() -> RtSnapshot {
    RT_SNAPSHOT
        .lock(|c| c.get())
        .unwrap_or_else(initial_snapshot)
}
