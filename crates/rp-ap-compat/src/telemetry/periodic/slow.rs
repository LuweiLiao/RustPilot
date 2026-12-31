//! 周期遥测：低速组（GPS、振动、AHRS）。

use super::super::TelemetrySnapshotInput;
use super::Tx;
use crate::mavlink_ardupilot::{
    encode_ahrs, encode_ahrs2, encode_vibration, Ahrs2Status, AhrsStatus, VibrationReport,
};
use crate::mavlink_gcs::{encode_gps_raw_int, GpsRawInt};

pub(super) fn emit_slow<F: FnMut(&[u8])>(
    tx: &mut Tx<'_, F>,
    sys_id: u8,
    s: &TelemetrySnapshotInput,
) {
    tx.put(|seq, out| {
        encode_gps_raw_int(
            sys_id,
            1,
            seq,
            &GpsRawInt {
                time_usec: s.timestamp_us,
                lat: s.gps_lat_e7,
                lon: s.gps_lon_e7,
                alt: s.gps_alt_mm,
                eph: s.gps_eph,
                epv: s.gps_epv,
                vel: s.gps_vel_cms,
                cog: s.gps_cog_cdeg,
                fix_type: s.gps_fix_type,
                satellites_visible: s.gps_sats,
            },
            out,
        )
    });
    tx.put(|seq, out| {
        encode_vibration(
            sys_id,
            1,
            seq,
            &VibrationReport {
                time_usec: s.timestamp_us,
                vibration_mps2: s.vibe_mps2,
                clipping: s.vibe_clips,
            },
            out,
        )
    });
    tx.put(|seq, out| encode_ahrs(sys_id, 1, seq, &AhrsStatus::default(), out));
    tx.put(|seq, out| {
        encode_ahrs2(
            sys_id,
            1,
            seq,
            &Ahrs2Status {
                roll_rad: s.roll_rad,
                pitch_rad: s.pitch_rad,
                yaw_rad: s.yaw_rad,
                altitude_m: s.alt_m,
                lat_e7: s.gps_lat_e7,
                lng_e7: s.gps_lon_e7,
            },
            out,
        )
    });
}
