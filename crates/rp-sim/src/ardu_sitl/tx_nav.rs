//! 导航与状态遥测：GPS/振动/AHRS（2 Hz）与舵机/位置/HUD/RC/导航（5 Hz）。

use rp_ap_compat::mavlink_ardupilot::{
    encode_ahrs, encode_ahrs2, encode_local_position_ned, encode_nav_controller_output,
    encode_vibration, Ahrs2Status, AhrsStatus, LocalPositionNed, NavControllerOutput,
    VibrationReport,
};
use rp_ap_compat::mavlink_ext::encode_servo_output_raw;
use rp_ap_compat::mavlink_gcs::{
    encode_global_position_int, encode_gps_raw_int, encode_rc_channels, encode_vfr_hud,
    GlobalPositionInt, GpsRawInt, RcChannels, VfrHud, GPS_FIX_TYPE_3D_FIX,
};

use super::telemetry::TelemetrySnapshot;
use super::ArduSitl;

impl ArduSitl {
    pub(super) fn send_nav_2hz(&mut self, snap: &TelemetrySnapshot) {
        let TelemetrySnapshot {
            sys_id,
            e,
            lat_e7,
            lon_e7,
            alt_amsl_mm,
            rel_alt_m,
            gs,
            hdg_deg,
            ..
        } = *snap;
        let mut pkt = [0u8; 280];
        let gps = GpsRawInt {
            time_usec: self.sim_time_us,
            lat: lat_e7,
            lon: lon_e7,
            alt: alt_amsl_mm,
            eph: 80,
            epv: 110,
            vel: (gs * 100.0).min(65535.0) as u16,
            cog: ((hdg_deg * 100.0) as u16).min(35999),
            fix_type: GPS_FIX_TYPE_3D_FIX,
            satellites_visible: 14,
        };
        let seq = self.next_seq();
        if let Some(n) = encode_gps_raw_int(sys_id, 1, seq, &gps, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let vibe = VibrationReport {
            time_usec: self.sim_time_us,
            vibration_mps2: [0.12, 0.11, 0.18],
            clipping: [0, 0, 0],
        };
        let seq = self.next_seq();
        if let Some(n) = encode_vibration(sys_id, 1, seq, &vibe, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let bg = self.eskf.gyro_bias().raw;
        let ahrs = AhrsStatus {
            omega_ix: bg[0],
            omega_iy: bg[1],
            omega_iz: bg[2],
            accel_weight: 1.0,
            renorm_val: 1.0,
            error_rp: 0.0,
            error_yaw: 0.0,
        };
        let seq = self.next_seq();
        if let Some(n) = encode_ahrs(sys_id, 1, seq, &ahrs, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let ahrs2 = Ahrs2Status {
            roll_rad: e.roll,
            pitch_rad: e.pitch,
            yaw_rad: e.yaw,
            altitude_m: rel_alt_m,
            lat_e7,
            lng_e7: lon_e7,
        };
        let seq = self.next_seq();
        if let Some(n) = encode_ahrs2(sys_id, 1, seq, &ahrs2, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn send_state_5hz(&mut self, snap: &TelemetrySnapshot) {
        let TelemetrySnapshot {
            sys_id,
            boot_ms,
            lat_e7,
            lon_e7,
            alt_amsl_mm,
            rel_alt_m,
            vel,
            gs,
            hdg_deg,
            ..
        } = *snap;
        let mut pkt = [0u8; 280];
        let mut pwm8 = [1000u16; 8];
        pwm8.copy_from_slice(&self.bus.actuators.pwm_us[..8]);
        let seq = self.next_seq();
        if let Some(n) =
            encode_servo_output_raw(sys_id, 1, seq, self.sim_time_us as u32, 0, &pwm8, &mut pkt)
        {
            self.queue_frame(&pkt[..n]);
        }

        let gpos = GlobalPositionInt {
            time_boot_ms: boot_ms,
            lat: lat_e7,
            lon: lon_e7,
            alt: alt_amsl_mm,
            relative_alt: (rel_alt_m * 1000.0) as i32,
            vx: (vel[0] * 100.0) as i16,
            vy: (vel[1] * 100.0) as i16,
            vz: (vel[2] * 100.0) as i16,
            hdg: ((hdg_deg * 100.0) as u16).min(35999),
        };
        let seq = self.next_seq();
        if let Some(n) = encode_global_position_int(sys_id, 1, seq, &gpos, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let lpos = LocalPositionNed {
            time_boot_ms: boot_ms,
            x: self.bus.state.pos_ned.x(),
            y: self.bus.state.pos_ned.y(),
            z: self.bus.state.pos_ned.z(),
            vx: vel[0],
            vy: vel[1],
            vz: vel[2],
        };
        let seq = self.next_seq();
        if let Some(n) = encode_local_position_ned(sys_id, 1, seq, &lpos, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let hud = VfrHud {
            airspeed: gs,
            groundspeed: gs,
            alt: rel_alt_m,
            climb: -vel[2],
            heading: (hdg_deg as i16).clamp(0, 360),
            throttle: if self.is_armed() {
                ((self.bus.actuators.pwm_us[0].saturating_sub(1000)) / 10).min(100)
            } else {
                0
            },
        };
        let seq = self.next_seq();
        if let Some(n) = encode_vfr_hud(sys_id, 1, seq, &hud, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let mut chan18 = [u16::MAX; 18];
        chan18[..16].copy_from_slice(&self.rc_channels_us);
        let rc_msg = RcChannels {
            time_boot_ms: boot_ms,
            chan_raw: chan18,
            chancount: 16,
            rssi: 255,
        };
        let seq = self.next_seq();
        if let Some(n) = encode_rc_channels(sys_id, 1, seq, &rc_msg, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }

        let rad2deg = 180.0 / core::f32::consts::PI;
        let tgt_e = self.last_target.target_euler_for_telemetry();
        let nav_out = NavControllerOutput {
            nav_roll_deg: tgt_e.roll * rad2deg,
            nav_pitch_deg: tgt_e.pitch * rad2deg,
            alt_error_m: 0.0,
            aspd_error_mps: 0.0,
            xtrack_error_m: 0.0,
            nav_bearing_deg: (hdg_deg as i16).clamp(0, 360),
            target_bearing_deg: (hdg_deg as i16).clamp(0, 360),
            wp_dist_m: 0,
        };
        let seq = self.next_seq();
        if let Some(n) = encode_nav_controller_output(sys_id, 1, seq, &nav_out, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }
}
