//! 加速度计六面校准提示与磁罗盘即时校准回报。

use rp_ap_compat::mavlink_ext::{encode_command_long, MAV_SEVERITY_INFO};
use rp_ap_compat::mavlink_gcs::{
    encode_mag_cal_progress, encode_mag_cal_report, MagCalProgress, MagCalReport, MAG_CAL_SUCCESS,
    MAV_CMD_ACCELCAL_VEHICLE_POS,
};

use super::ArduSitl;

impl ArduSitl {
    pub(super) fn handle_command_ack(&mut self, command: u16) {
        if command == MAV_CMD_ACCELCAL_VEHICLE_POS && self.pending_accel_face > 0 {
            let next = self.pending_accel_face + 1;
            if next <= 6 {
                self.pending_accel_face = next;
                self.prompt_accel_face(next);
            } else {
                self.pending_accel_face = 0;
                self.cal_active = false;
                self.push_statustext(MAV_SEVERITY_INFO, "Calibration successful");
            }
        }
    }

    pub(super) fn prompt_accel_face(&mut self, pos: u8) {
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_command_long(
            self.sys_id(),
            1,
            seq,
            255,
            0,
            MAV_CMD_ACCELCAL_VEHICLE_POS,
            0,
            [pos as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
        let text = match pos {
            1 => "Place vehicle LEVEL and press any key",
            2 => "Place vehicle on its LEFT side and press any key",
            3 => "Place vehicle on its RIGHT side and press any key",
            4 => "Place vehicle NOSE DOWN and press any key",
            5 => "Place vehicle NOSE UP and press any key",
            _ => "Place vehicle on its BACK and press any key",
        };
        self.push_statustext(MAV_SEVERITY_INFO, text);
    }

    pub(super) fn send_instant_mag_cal_success(&mut self) {
        let mut pkt = [0u8; 280];
        let prog = MagCalProgress {
            direction_x: 0.0,
            direction_y: 0.0,
            direction_z: 0.0,
            compass_id: 0,
            cal_mask: 1,
            cal_status: MAG_CAL_SUCCESS,
            attempt: 1,
            completion_pct: 100,
            completion_mask: [0xFF; 10],
        };
        let seq = self.next_seq();
        if let Some(n) = encode_mag_cal_progress(self.sys_id(), 1, seq, &prog, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
        let rep = MagCalReport {
            fitness: 0.05,
            ofs_x: 0.0,
            ofs_y: 0.0,
            ofs_z: 0.0,
            diag_x: 1.0,
            diag_y: 1.0,
            diag_z: 1.0,
            offdiag_x: 0.0,
            offdiag_y: 0.0,
            offdiag_z: 0.0,
            compass_id: 0,
            cal_mask: 1,
            cal_status: MAG_CAL_SUCCESS,
            autosaved: 1,
        };
        let seq2 = self.next_seq();
        if let Some(n) = encode_mag_cal_report(self.sys_id(), 1, seq2, &rep, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
        self.push_statustext(MAV_SEVERITY_INFO, "Compass calibration successful");
    }
}
