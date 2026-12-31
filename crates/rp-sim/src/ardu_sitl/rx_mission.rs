//! 任务协议：下载、上传与清空。

use rp_ap_compat::mavlink_ext::MAV_SEVERITY_INFO;
use rp_ap_compat::mavlink_gcs::{
    encode_mission_ack, encode_mission_count, encode_mission_item_int, encode_mission_request_int,
    MissionClearAll, MissionCount, MissionItemInt, MissionRequestInt, MissionRequestList,
    MAV_MISSION_ACCEPTED, MAV_MISSION_INVALID_SEQUENCE, MAV_MISSION_NO_SPACE,
    MAV_MISSION_TYPE_MISSION,
};
use rp_flight_core::MissionItem;

use super::ArduSitl;

impl ArduSitl {
    pub(super) fn handle_mission_request_list(&mut self, req: MissionRequestList) {
        let sys_id = self.sys_id();
        let count = if req.mission_type == MAV_MISSION_TYPE_MISSION {
            self.mode_mgr.mission.len() as u16
        } else {
            0
        };
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_mission_count(
            sys_id,
            1,
            seq,
            count,
            req.src_sys_id,
            req.src_comp_id,
            req.mission_type,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn handle_mission_request_int(&mut self, req: MissionRequestInt) {
        let sys_id = self.sys_id();
        if let Some(it) = self.mode_mgr.mission.get_item(req.seq as usize).copied() {
            let wire = MissionItemInt {
                src_sys_id: sys_id,
                src_comp_id: 1,
                param1: it.params[0],
                param2: it.params[1],
                param3: it.params[2],
                param4: it.params[3],
                x: it.x_lat_1e7,
                y: it.y_lon_1e7,
                z: it.z_alt_m,
                seq: it.seq,
                command: it.command,
                target_system: req.src_sys_id,
                target_component: req.src_comp_id,
                frame: it.frame,
                current: it.current as u8,
                autocontinue: it.autocontinue as u8,
                mission_type: MAV_MISSION_TYPE_MISSION,
            };
            let mut pkt = [0u8; 280];
            let seq = self.next_seq();
            if let Some(n) = encode_mission_item_int(sys_id, 1, seq, &wire, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }
        }
    }

    pub(super) fn handle_mission_count(&mut self, mc: MissionCount) {
        let sys_id = self.sys_id();
        let mut pkt = [0u8; 280];
        if mc.count > 64 {
            let seq = self.next_seq();
            if let Some(n) = encode_mission_ack(
                sys_id,
                1,
                seq,
                mc.src_sys_id,
                mc.src_comp_id,
                MAV_MISSION_NO_SPACE,
                mc.mission_type,
                &mut pkt,
            ) {
                self.queue_frame(&pkt[..n]);
            }
            return;
        }
        self.mode_mgr.mission.clear();
        self.mode_mgr.mission.set_expected_count(mc.count);
        self.upload_expected = mc.count;
        self.upload_next_seq = 0;
        self.upload_active = mc.count > 0;
        let seq = self.next_seq();
        if mc.count == 0 {
            if let Some(n) = encode_mission_ack(
                sys_id,
                1,
                seq,
                mc.src_sys_id,
                mc.src_comp_id,
                MAV_MISSION_ACCEPTED,
                mc.mission_type,
                &mut pkt,
            ) {
                self.queue_frame(&pkt[..n]);
            }
        } else if let Some(n) = encode_mission_request_int(
            sys_id,
            1,
            seq,
            0,
            mc.src_sys_id,
            mc.src_comp_id,
            mc.mission_type,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn handle_mission_item_int(&mut self, item: MissionItemInt) {
        let sys_id = self.sys_id();
        let mut pkt = [0u8; 280];
        if !self.upload_active || item.seq != self.upload_next_seq {
            let seq = self.next_seq();
            if let Some(n) = encode_mission_ack(
                sys_id,
                1,
                seq,
                item.src_sys_id,
                item.src_comp_id,
                MAV_MISSION_INVALID_SEQUENCE,
                item.mission_type,
                &mut pkt,
            ) {
                self.queue_frame(&pkt[..n]);
            }
            return;
        }
        let mi = MissionItem {
            seq: item.seq,
            frame: item.frame,
            command: item.command,
            current: item.current != 0,
            autocontinue: item.autocontinue != 0,
            params: [item.param1, item.param2, item.param3, item.param4],
            x_lat_1e7: item.x,
            y_lon_1e7: item.y,
            z_alt_m: item.z,
        };
        let _ = self.mode_mgr.mission.set_item(mi);
        self.upload_next_seq += 1;
        let seq = self.next_seq();
        if self.upload_next_seq >= self.upload_expected {
            self.upload_active = false;
            self.mode_mgr.mission.reset_to_start();
            if let Some(n) = encode_mission_ack(
                sys_id,
                1,
                seq,
                item.src_sys_id,
                item.src_comp_id,
                MAV_MISSION_ACCEPTED,
                item.mission_type,
                &mut pkt,
            ) {
                self.queue_frame(&pkt[..n]);
            }
            self.push_statustext(MAV_SEVERITY_INFO, "Mission received");
        } else if let Some(n) = encode_mission_request_int(
            sys_id,
            1,
            seq,
            self.upload_next_seq,
            item.src_sys_id,
            item.src_comp_id,
            item.mission_type,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn handle_mission_clear_all(&mut self, clr: MissionClearAll) {
        let sys_id = self.sys_id();
        if clr.mission_type == MAV_MISSION_TYPE_MISSION {
            self.mode_mgr.mission.clear();
            self.upload_active = false;
        }
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_mission_ack(
            sys_id,
            1,
            seq,
            clr.src_sys_id,
            clr.src_comp_id,
            MAV_MISSION_ACCEPTED,
            clr.mission_type,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
    }
}
