//! 对外桥接接口：状态查询、出站帧队列与解锁/上锁。

use rp_ap_compat::mavlink_ext::{encode_statustext, MAV_SEVERITY_ERROR, MAV_SEVERITY_INFO};
use rp_ap_compat::{DF_EV_ARMED, DF_EV_DISARMED};
use rp_control::InnerLoopController;
use rp_vehicles::FlightMode;

use super::ArduSitl;

impl ArduSitl {
    pub fn is_armed(&self) -> bool {
        self.armed_stage.is_some()
    }

    pub fn mode(&self) -> FlightMode {
        self.mode_mgr.mode()
    }

    pub fn altitude_rel_m(&self) -> f32 {
        -self.bus.state.pos_ned.z()
    }

    pub fn truth_pos_ned(&self) -> [f32; 3] {
        self.truth_pos_ned
    }

    pub fn sys_id(&self) -> u8 {
        self.params.sysid_thismav.max(1)
    }

    pub(super) fn next_seq(&mut self) -> u8 {
        let s = self.tx_seq;
        self.tx_seq = self.tx_seq.wrapping_add(1);
        s
    }

    pub(super) fn queue_frame(&mut self, buf: &[u8]) {
        self.outbound.push_back(buf.to_vec());
    }

    pub(super) fn push_statustext(&mut self, severity: u8, text: &str) {
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_statustext(self.sys_id(), 1, seq, severity, text, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }

    /// 当新 GCS 客户端连接 TCP 5760 时重置横幅标志，确保 Mission Planner 立即看到 8 行 ArduCopter 提示
    pub fn on_gcs_connected(&mut self) {
        self.banner_sent = false;
    }

    /// 拉取当前所有待发送 MAVLink 帧
    pub fn drain_outbound(&mut self) -> Vec<Vec<u8>> {
        self.outbound.drain(..).collect()
    }

    pub fn try_arm(&mut self, force: bool) -> bool {
        if self.armed_stage.is_some() {
            return true;
        }
        if force {
            self.bus.rc.throttle = 0.0;
            self.bus.rc.failsafe = false;
        }
        if let Some(disarmed) = self.disarmed_stage.take() {
            match disarmed.try_arm(
                &self.bus.state,
                &self.bus.battery,
                &self.bus.rc,
                &self.params,
                false,
            ) {
                Ok(armed) => {
                    self.armed_stage = Some(armed);
                    let (lat_e7, lon_e7, alt_mm) = self.home.ned_to_geo(self.bus.state.pos_ned.raw);
                    self.mode_mgr.set_home_from_state(
                        &self.bus.state,
                        lat_e7,
                        lon_e7,
                        (alt_mm as f32) * 0.001,
                    );
                    self.blackbox.log_ev(self.sim_time_us, DF_EV_ARMED);
                    self.push_statustext(MAV_SEVERITY_INFO, "Arming motors");
                    true
                }
                Err((still_disarmed, flags)) => {
                    self.disarmed_stage = Some(still_disarmed);
                    let reason = if flags.throttle_not_low {
                        "PreArm: Throttle not low"
                    } else if flags.rc_failsafe {
                        "PreArm: RC failsafe active"
                    } else if flags.battery_too_low {
                        "PreArm: Battery voltage too low"
                    } else {
                        "PreArm: Attitude not healthy"
                    };
                    self.push_statustext(MAV_SEVERITY_ERROR, reason);
                    false
                }
            }
        } else {
            false
        }
    }

    pub fn disarm(&mut self) {
        if let Some(armed) = self.armed_stage.take() {
            self.disarmed_stage = Some(armed.disarm());
            self.controller.reset();
            self.blackbox.log_ev(self.sim_time_us, DF_EV_DISARMED);
            self.push_statustext(MAV_SEVERITY_INFO, "Disarming motors");
        }
    }
}
