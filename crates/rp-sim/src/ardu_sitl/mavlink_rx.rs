//! 入站 MAVLink 帧分发，以及心跳、RC 覆盖、模式、命令、原点与时间同步处理。

use rp_ap_compat::mavlink_ardupilot::{
    encode_gps_global_origin, encode_timesync, RcChannelsOverride, SetGpsGlobalOrigin, TimesyncMsg,
};
use rp_ap_compat::mavlink_ext::encode_command_ack_targeted;
use rp_ap_compat::mavlink_gcs::{decode_gcs_mavlink_v2, GcsInboundFrame};
use rp_ap_compat::{decode_common_inbound, decode_service_inbound, CommandLong};
use rp_vehicles::{from_ardupilot_custom_mode, to_ardupilot_custom_mode};

use super::ArduSitl;

impl ArduSitl {
    /// 处理一条来自 Mission Planner / QGC / MAVProxy 的完整入站 MAVLink v1/v2 帧
    pub fn handle_inbound_frame(&mut self, raw_frame: &[u8]) {
        if let Some(service) = decode_service_inbound(raw_frame) {
            self.handle_service_inbound(service);
            return;
        }
        // common.xml 外部控制消息优先于普通地面站分发器。这样 SET_ATTITUDE_TARGET
        // 和 SET_POSITION_TARGET_* 可以直接进入四元数/位置制导链路，避免先绕成欧拉角。
        if let Some(common) = decode_common_inbound(raw_frame) {
            self.handle_common_inbound(common);
            return;
        }
        let Some(frame) = decode_gcs_mavlink_v2(raw_frame) else {
            return;
        };
        match frame {
            GcsInboundFrame::Heartbeat { .. } | GcsInboundFrame::RequestDataStream(_) => {
                if !self.banner_sent {
                    self.banner_sent = true;
                    self.send_ardupilot_banner();
                }
            }
            GcsInboundFrame::RcChannelsOverride(ov) => self.handle_rc_override(ov),
            GcsInboundFrame::ParamRequestList { .. } => self.send_param_list(),
            GcsInboundFrame::ParamRequestRead(req) => self.send_param_read(req),
            GcsInboundFrame::ParamSet {
                name_buf,
                name_len,
                value,
                ..
            } => self.apply_param_set(&name_buf[..name_len], value),
            GcsInboundFrame::SetMode(sm) => {
                if let Some(new_mode) = from_ardupilot_custom_mode(self.vehicle, sm.custom_mode) {
                    if self.mode_mgr.set_mode(new_mode, &self.bus.state) {
                        self.blackbox.log_mode(
                            self.sim_time_us,
                            to_ardupilot_custom_mode(self.vehicle, new_mode) as u8,
                            1,
                        );
                    }
                }
            }
            GcsInboundFrame::CommandLong(cmd) => self.reply_command_long(cmd),
            GcsInboundFrame::MissionRequestList(req) => self.handle_mission_request_list(req),
            GcsInboundFrame::MissionRequestInt(req) => self.handle_mission_request_int(req),
            GcsInboundFrame::MissionCount(mc) => self.handle_mission_count(mc),
            GcsInboundFrame::MissionItemInt(item) => self.handle_mission_item_int(item),
            GcsInboundFrame::MissionClearAll(clr) => self.handle_mission_clear_all(clr),
            GcsInboundFrame::CommandAck { command, .. } => self.handle_command_ack(command),
            GcsInboundFrame::SetGpsGlobalOrigin(org) => self.handle_set_global_origin(org),
            GcsInboundFrame::Timesync(ts) => self.handle_timesync(ts),
            GcsInboundFrame::LogRequestList(_) => self.send_log_entry(),
            GcsInboundFrame::LogRequestData(req) => self.start_log_download(req),
            GcsInboundFrame::LogErase { .. } => self.erase_logs(),
            GcsInboundFrame::LogRequestEnd { .. } => self.end_log_download(),
            GcsInboundFrame::FileTransferProtocol { .. } => self.handle_ftp(raw_frame),
        }
    }

    fn handle_rc_override(&mut self, ov: RcChannelsOverride) {
        let valid = |v: u16| (800..=2200).contains(&v);
        if ov.chan_raw[..8].iter().any(|&v| valid(v)) {
            for i in 0..8 {
                if valid(ov.chan_raw[i]) {
                    self.rc_channels_us[i] = ov.chan_raw[i];
                }
            }
            let norm_bi = |us: u16| (((us as f32) - 1500.0) / 500.0).clamp(-1.0, 1.0);
            let norm_thr = |us: u16| (((us as f32) - 1000.0) / 1000.0).clamp(0.0, 1.0);
            self.bus.rc.roll = norm_bi(self.rc_channels_us[0]);
            self.bus.rc.pitch = norm_bi(self.rc_channels_us[1]);
            self.bus.rc.throttle = norm_thr(self.rc_channels_us[2]);
            self.bus.rc.yaw = norm_bi(self.rc_channels_us[3]);
            self.bus.rc.failsafe = false;
        }
    }

    fn reply_command_long(&mut self, cmd: CommandLong) {
        let sys_id = self.sys_id();
        let result = self.handle_command_long(&cmd);
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_command_ack_targeted(
            sys_id,
            1,
            seq,
            cmd.command,
            result,
            cmd.src_sys_id,
            cmd.src_comp_id,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
    }

    fn handle_set_global_origin(&mut self, org: SetGpsGlobalOrigin) {
        let sys_id = self.sys_id();
        self.home.lat_deg = (org.latitude_e7 as f64) * 1e-7;
        self.home.lon_deg = (org.longitude_e7 as f64) * 1e-7;
        self.home.alt_m = (org.altitude_mm as f32) * 0.001;
        self.mode_mgr.set_home_from_state(
            &self.bus.state,
            org.latitude_e7,
            org.longitude_e7,
            self.home.alt_m,
        );
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_gps_global_origin(
            sys_id,
            1,
            seq,
            org.latitude_e7,
            org.longitude_e7,
            org.altitude_mm,
            self.sim_time_us,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
    }

    fn handle_timesync(&mut self, ts: TimesyncMsg) {
        let sys_id = self.sys_id();
        if ts.tc1 == 0 {
            let mut pkt = [0u8; 280];
            let seq = self.next_seq();
            let local_ns = (self.sim_time_us as i64).saturating_mul(1000);
            if let Some(n) = encode_timesync(sys_id, 1, seq, local_ns, ts.ts1, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }
        }
    }
}
