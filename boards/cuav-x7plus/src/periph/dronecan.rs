//! FDCAN1 纯 no_std DroneCAN 节点（1 Mbps，1 Hz NodeStatus + 电池/磁罗盘/GNSS 接收）。

use core::sync::atomic::Ordering;

use embassy_futures::select::{select, Either};
use embassy_stm32::can::{Can, Frame as StmCanFrame};
use embassy_time::{with_timeout, Duration, Instant, Timer};
use embedded_can::Id as EmbeddedCanId;
use rp_bus::TimestampUs;
use rp_pal::CanFrame;
use rp_protocols::dronecan::DroneCanNode;
use rp_protocols::ubx::GeoOrigin;
use rp_protocols::CanDeviceProtocol;

use super::compass::publish_ext_mag_priority;
use super::{BUS, CAN_BATTERY};
use crate::rt_loop;

#[embassy_executor::task]
pub async fn dronecan_task(can: Can<'static>) {
    let (mut tx, mut rx, _props) = can.split();
    let mut node = DroneCanNode::new(10);
    let mut origin: Option<GeoOrigin> = None;
    let mut quality_fixes: u8 = 0;
    let mut next_tick = Instant::now() + Duration::from_millis(100);

    loop {
        match select(rx.read(), Timer::at(next_tick)).await {
            Either::First(Ok(env)) => {
                let now = TimestampUs(Instant::now().as_micros());
                let (raw_id, extended) = match env.frame.id() {
                    EmbeddedCanId::Extended(eid) => (eid.as_raw(), true),
                    EmbeddedCanId::Standard(sid) => (sid.as_raw() as u32, false),
                };
                let mut data = [0u8; 64];
                let raw_data = env.frame.data();
                let copy_len = raw_data.len().min(64);
                data[..copy_len].copy_from_slice(&raw_data[..copy_len]);
                let frame = CanFrame {
                    id: raw_id,
                    extended,
                    fd: false,
                    len: copy_len as u8,
                    data,
                    timestamp: now,
                };
                node.on_rx_frame(&frame);
                BUS.can_rx.fetch_add(1, Ordering::Relaxed);
                if let Some(batt) = node.last_battery() {
                    if batt.rx_timestamp == now {
                        CAN_BATTERY
                            .voltage_mv
                            .store((batt.voltage_v.max(0.0) * 1000.0) as u32, Ordering::Relaxed);
                        CAN_BATTERY
                            .current_ma
                            .store((batt.current_a * 1000.0) as i32, Ordering::Relaxed);
                        CAN_BATTERY
                            .timestamp_us
                            .store(now.as_u64() as u32, Ordering::Relaxed);
                        CAN_BATTERY
                            .health
                            .store(batt.state_of_health_pct, Ordering::Relaxed);
                    }
                }

                // 若收到外部 DroneCAN 磁罗盘或 GNSS Fix2，实时馈入估计器
                if let Some(mag) = node.last_mag() {
                    if mag.rx_timestamp == now {
                        let ut = mag.magnetic_field_ut();
                        publish_ext_mag_priority(
                            3,
                            ut,
                            [
                                (ut[0] * 10.0) as i16,
                                (ut[1] * 10.0) as i16,
                                (ut[2] * 10.0) as i16,
                            ],
                            now.as_u64(),
                        );
                    }
                }
                if let Some(fix2) = node.last_fix2() {
                    if fix2.rx_timestamp == now && fix2.status >= 3 {
                        quality_fixes = quality_fixes.saturating_add(1);
                        if quality_fixes < 5 {
                            continue;
                        }
                        let lat_e7 = (fix2.latitude_deg_1e8 / 10) as i32;
                        let lon_e7 = (fix2.longitude_deg_1e8 / 10) as i32;
                        let orig = *origin.get_or_insert(GeoOrigin::new(
                            lat_e7,
                            lon_e7,
                            fix2.height_msl_mm,
                        ));
                        let fix = rp_protocols::ubx::GnssFix {
                            timestamp: now,
                            i_tow_ms: (now.as_u64() / 1000) as u32,
                            fix_type: fix2.status,
                            num_sv: fix2.sats_used,
                            lat_deg_1e7: lat_e7,
                            lon_deg_1e7: lon_e7,
                            alt_msl_mm: fix2.height_msl_mm,
                            alt_ellipsoid_mm: fix2.height_ellipsoid_mm,
                            vel_ned_mps: fix2.ned_velocity_mps,
                            ground_speed_mps: 0.0,
                            heading_deg: 0.0,
                            h_acc_m: 1.5,
                            v_acc_m: 2.5,
                            s_acc_mps: 0.5,
                            pdop: fix2.pdop,
                            valid_fix: true,
                        };
                        let ned = orig.gnss_to_local_ned(&fix);
                        rt_loop::publish_gnss_fix(fix, Some(ned));
                    }
                }
            }
            Either::First(Err(_)) => {
                Timer::after_millis(10).await;
            }
            Either::Second(()) => {
                let now_inst = Instant::now();
                next_tick = now_inst + Duration::from_millis(100);
                let now = TimestampUs(now_inst.as_micros());
                while let Some(out) = node.next_tx_frame(now) {
                    if let Ok(stm_frame) =
                        StmCanFrame::new_extended(out.id, &out.data[..out.len as usize])
                    {
                        // 带 15 ms 超时发送：桌面未接第二个 CAN 节点时绝不挂起
                        let _ = with_timeout(Duration::from_millis(15), tx.write(&stm_frame)).await;
                        BUS.can_tx.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
        }
    }
}
