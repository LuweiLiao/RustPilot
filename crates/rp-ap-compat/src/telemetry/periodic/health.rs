//! 周期遥测：心跳组（系统状态、电源、EKF、RC、VFR、传感器偏置）。

use super::super::oneshot::sqrt_approx;
use super::super::{
    emit_sensor_offsets, heartbeat_sys_state, TelemetryBoardInfo, TelemetrySnapshotInput,
};
use super::Tx;
use crate::encode_heartbeat_with_state;
use crate::mavlink_ardupilot::{
    encode_battery_status, encode_hwstatus, encode_meminfo, encode_system_time, MavBatteryStatus,
};
use crate::mavlink_ext::{
    encode_sys_status, SysStatus, MAV_SYS_STATUS_PREARM_CHECK, MAV_SYS_STATUS_SENSOR_3D_ACCEL,
    MAV_SYS_STATUS_SENSOR_3D_GYRO, MAV_SYS_STATUS_SENSOR_3D_MAG,
    MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, MAV_SYS_STATUS_SENSOR_AHRS,
    MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL, MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION,
    MAV_SYS_STATUS_SENSOR_BATTERY, MAV_SYS_STATUS_SENSOR_GPS, MAV_SYS_STATUS_SENSOR_LOGGING,
    MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS, MAV_SYS_STATUS_SENSOR_RC_RECEIVER,
    MAV_SYS_STATUS_SENSOR_YAW_POSITION,
};
use crate::mavlink_gcs::{
    encode_ekf_status_report, encode_power_status, encode_rc_channels, encode_vfr_hud,
    EkfStatusReport, PowerStatus, RcChannels, VfrHud, MAV_POWER_STATUS_BRICK_VALID,
    MAV_POWER_STATUS_SERVO_VALID, MAV_POWER_STATUS_USB_CONNECTED,
};
use rp_params::CoreParams;

pub(super) fn emit_health<F: FnMut(&[u8])>(
    tx: &mut Tx<'_, F>,
    sys_id: u8,
    boot_ms: u32,
    heading: u16,
    s: &TelemetrySnapshotInput,
    p: &CoreParams,
    board: &TelemetryBoardInfo,
) {
    tx.put(|seq, out| {
        encode_heartbeat_with_state(
            sys_id,
            1,
            seq,
            s.vehicle_class,
            s.mode,
            s.armed,
            heartbeat_sys_state(s.armed, s.prearm_mask == 0, s.cal_active),
            out,
        )
    });
    let status = sys_status(s, board);
    tx.put(|seq, out| encode_sys_status(sys_id, 1, seq, &status, out));
    tx.put(|seq, out| encode_system_time(sys_id, 1, seq, 0, boot_ms, out));
    let mut b = MavBatteryStatus::default();
    b.voltages_mv[0] = (s.batt_voltage_v * 1000.0) as u16;
    b.current_battery_ca = (s.batt_current_a * 100.0) as i16;
    b.battery_remaining_pct = s.batt_remaining_pct;
    tx.put(|seq, out| encode_battery_status(sys_id, 1, seq, &b, out));
    let mut power_flags = 0;
    if s.batt_healthy {
        power_flags |= MAV_POWER_STATUS_BRICK_VALID;
    }
    if s.vservo_v >= 4.0 {
        power_flags |= MAV_POWER_STATUS_SERVO_VALID;
    }
    if s.usb_connected {
        power_flags |= MAV_POWER_STATUS_USB_CONNECTED;
    }
    tx.put(|seq, out| {
        encode_power_status(
            sys_id,
            1,
            seq,
            &PowerStatus {
                vcc_mv: (s.vdd_5v_v * 1000.0) as u16,
                vservo_mv: (s.vservo_v * 1000.0) as u16,
                flags: power_flags,
            },
            out,
        )
    });
    tx.put(|seq, out| encode_meminfo(sys_id, 1, seq, 0, u16::MAX, s.free_mem_bytes, out));
    tx.put(|seq, out| encode_hwstatus(sys_id, 1, seq, (s.vdd_5v_v * 1000.0) as u16, 0, out));
    tx.put(|seq, out| {
        encode_ekf_status_report(
            sys_id,
            1,
            seq,
            &EkfStatusReport {
                velocity_variance: s.ekf_variances[0],
                pos_horiz_variance: s.ekf_variances[1],
                pos_vert_variance: s.ekf_variances[2],
                compass_variance: s.ekf_variances[3],
                terrain_alt_variance: s.ekf_variances[4],
                flags: s.ekf_flags,
            },
            out,
        )
    });
    let mut c = [u16::MAX; 18];
    c[..16].copy_from_slice(&s.rc_channels_us);
    tx.put(|seq, out| {
        encode_rc_channels(
            sys_id,
            1,
            seq,
            &RcChannels {
                time_boot_ms: boot_ms,
                chan_raw: c,
                chancount: 16,
                rssi: s.rc_rssi,
            },
            out,
        )
    });
    tx.put(|seq, out| {
        encode_vfr_hud(
            sys_id,
            1,
            seq,
            &VfrHud {
                airspeed: 0.0,
                groundspeed: sqrt_approx(s.vel_ned[0] * s.vel_ned[0] + s.vel_ned[1] * s.vel_ned[1]),
                alt: s.alt_m,
                climb: -s.vel_ned[2],
                heading: (heading / 100) as i16,
                throttle: s.throttle_pct,
            },
            out,
        )
    });
    emit_sensor_offsets(sys_id, tx.seq, s, p, &mut tx.emit);
}

/// 由快照与板载状态计算 `SYS_STATUS` 的传感器位掩码、负载与电源读数
fn sys_status(s: &TelemetrySnapshotInput, board: &TelemetryBoardInfo) -> SysStatus {
    let mut present = MAV_SYS_STATUS_SENSOR_3D_GYRO
        | MAV_SYS_STATUS_SENSOR_3D_ACCEL
        | MAV_SYS_STATUS_SENSOR_3D_MAG
        | MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
        | MAV_SYS_STATUS_SENSOR_GPS
        | MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL
        | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION
        | MAV_SYS_STATUS_SENSOR_YAW_POSITION
        | MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS
        | MAV_SYS_STATUS_SENSOR_RC_RECEIVER
        | MAV_SYS_STATUS_SENSOR_AHRS
        | MAV_SYS_STATUS_SENSOR_BATTERY
        | MAV_SYS_STATUS_PREARM_CHECK;
    if board.sd_card_ok {
        present |= MAV_SYS_STATUS_SENSOR_LOGGING;
    }
    let mut health = MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
    if s.batt_healthy {
        health |= MAV_SYS_STATUS_SENSOR_BATTERY;
    }
    if s.imu_healthy {
        health |= MAV_SYS_STATUS_SENSOR_3D_GYRO
            | MAV_SYS_STATUS_SENSOR_3D_ACCEL
            | MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL
            | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION
            | MAV_SYS_STATUS_SENSOR_YAW_POSITION
            | MAV_SYS_STATUS_SENSOR_AHRS;
    }
    if s.baro_ok {
        health |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
    }
    if s.mag_ok {
        health |= MAV_SYS_STATUS_SENSOR_3D_MAG;
    }
    if !s.rc_failsafe {
        health |= MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
    }
    if s.gps_fix_type >= 3 {
        health |= MAV_SYS_STATUS_SENSOR_GPS;
    }
    if board.sd_card_ok {
        health |= MAV_SYS_STATUS_SENSOR_LOGGING;
    }
    if s.prearm_mask == 0 {
        health |= MAV_SYS_STATUS_PREARM_CHECK;
    }
    SysStatus {
        sensors_present: present,
        sensors_enabled: present,
        sensors_health: health,
        load_dpercent: s.cpu_load_permille,
        voltage_battery_mv: (s.batt_voltage_v * 1000.0) as u16,
        current_battery_ca: (s.batt_current_a * 100.0) as i16,
        battery_remaining_pct: s.batt_remaining_pct,
        drop_rate_comm: 0,
        errors_comm: 0,
        errors_count: [0; 4],
    }
}
