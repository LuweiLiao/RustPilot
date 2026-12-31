//! common.xml 外部控制（offboard）消息：姿态/位置目标、COMMAND_INT 与任务项。

use rp_ap_compat::mavlink_ardupilot::{
    MAV_CMD_NAV_LAND, MAV_CMD_NAV_RETURN_TO_LAUNCH, MAV_CMD_NAV_TAKEOFF,
};
use rp_ap_compat::mavlink_ext::MAV_SEVERITY_NOTICE;
use rp_ap_compat::mavlink_gcs::{encode_mission_item_int, MissionItemInt};
use rp_ap_compat::CommonInbound;
use rp_flight_core::{MissionItem, MAV_CMD_NAV_WAYPOINT};
use rp_math::Quat;
use rp_vehicles::FlightMode;

use super::ArduSitl;

impl ArduSitl {
    pub(super) fn handle_common_inbound(&mut self, common: CommonInbound) {
        match common {
            CommonInbound::SetAttitudeTarget(target) => {
                if target.target_system != 0 && target.target_system != self.sys_id() {
                    return;
                }
                let q =
                    Quat::from_wxyz_normalized(target.q[0], target.q[1], target.q[2], target.q[3]);
                let mode = if target.type_mask & 0x80 != 0 {
                    rp_control::AttitudeControlMode::RateOnly
                } else {
                    rp_control::AttitudeControlMode::GeometricSo3
                };
                self.mode_mgr.set_guided_attitude(q, target.thrust, mode);
                let _ = self
                    .mode_mgr
                    .set_mode(FlightMode::GuidedNoGps, &self.bus.state);
            }
            CommonInbound::SetPositionTargetLocalNed(target) => {
                if target.target_system != 0 && target.target_system != self.sys_id() {
                    return;
                }
                // 位置位有效时使用位置目标。只有速度/加速度位有效时，沿当前状态短步进，
                // 保持 MAVLink offboard 的连续性并避免产生 NaN 目标。
                let position_valid = target.type_mask & 0x0007 == 0;
                let target_ned = if position_valid {
                    target.position_ned
                } else {
                    [
                        self.bus.state.pos_ned.x() + target.velocity_ned[0] * 0.1,
                        self.bus.state.pos_ned.y() + target.velocity_ned[1] * 0.1,
                        self.bus.state.pos_ned.z() + target.velocity_ned[2] * 0.1,
                    ]
                };
                self.mode_mgr.set_guided_target_ned(target_ned);
                let _ = self.mode_mgr.set_mode(FlightMode::Guided, &self.bus.state);
            }
            CommonInbound::SetPositionTargetGlobalInt(target) => {
                if target.target_system != 0 && target.target_system != self.sys_id() {
                    return;
                }
                let relative_alt = matches!(target.coordinate_frame, 3 | 6 | 11);
                let rel_alt_m = if relative_alt {
                    target.altitude_m
                } else {
                    target.altitude_m - self.home.alt_m
                };
                let ned = self.home.geo_to_ned(
                    target.latitude_e7 as f64 * 1e-7,
                    target.longitude_e7 as f64 * 1e-7,
                    rel_alt_m,
                );
                self.mode_mgr.set_guided_target_ned(ned);
                let _ = self.mode_mgr.set_mode(FlightMode::Guided, &self.bus.state);
            }
            CommonInbound::CommandInt(command) => {
                if command.target_system != 0 && command.target_system != self.sys_id() {
                    return;
                }
                match command.command {
                    MAV_CMD_NAV_WAYPOINT | MAV_CMD_NAV_TAKEOFF => {
                        let relative_alt = matches!(command.frame, 3 | 6 | 11);
                        let rel_alt_m = if relative_alt {
                            command.z
                        } else {
                            command.z - self.home.alt_m
                        };
                        let ned = self.home.geo_to_ned(
                            command.x as f64 * 1e-7,
                            command.y as f64 * 1e-7,
                            rel_alt_m,
                        );
                        self.mode_mgr.set_guided_target_ned(ned);
                        let _ = self.mode_mgr.set_mode(FlightMode::Guided, &self.bus.state);
                    }
                    MAV_CMD_NAV_RETURN_TO_LAUNCH => {
                        let _ = self.mode_mgr.set_mode(FlightMode::Rtl, &self.bus.state);
                    }
                    MAV_CMD_NAV_LAND => {
                        let _ = self.mode_mgr.set_mode(FlightMode::Land, &self.bus.state);
                    }
                    _ => {}
                }
            }
            CommonInbound::MissionSetCurrent(current) => {
                if current.target_system != 0 && current.target_system != self.sys_id() {
                    return;
                }
                let _ = self
                    .mode_mgr
                    .mission
                    .set_current_index(current.seq as usize);
            }
            CommonInbound::MissionRequest(request) => {
                if request.target_system != 0 && request.target_system != self.sys_id() {
                    return;
                }
                if let Some(it) = self
                    .mode_mgr
                    .mission
                    .get_item(request.seq as usize)
                    .copied()
                {
                    let wire = MissionItemInt {
                        src_sys_id: self.sys_id(),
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
                        target_system: request.src_sys_id,
                        target_component: request.src_comp_id,
                        frame: it.frame,
                        current: it.current as u8,
                        autocontinue: it.autocontinue as u8,
                        mission_type: request.mission_type,
                    };
                    let mut pkt = [0u8; 280];
                    let seq = self.next_seq();
                    if let Some(n) = encode_mission_item_int(self.sys_id(), 1, seq, &wire, &mut pkt)
                    {
                        self.queue_frame(&pkt[..n]);
                    }
                }
            }
            CommonInbound::MissionItemLegacy(item) => {
                if item.target_system != 0 && item.target_system != self.sys_id() {
                    return;
                }
                let global_frame = matches!(item.frame, 0 | 3 | 6 | 10 | 11);
                let mission_item = MissionItem {
                    seq: item.seq,
                    frame: item.frame,
                    command: item.command,
                    current: item.current != 0,
                    autocontinue: item.autocontinue != 0,
                    params: item.params,
                    x_lat_1e7: if global_frame {
                        (item.x * 1e7).round() as i32
                    } else {
                        (item.x * 1e4).round() as i32
                    },
                    y_lon_1e7: if global_frame {
                        (item.y * 1e7).round() as i32
                    } else {
                        (item.y * 1e4).round() as i32
                    },
                    z_alt_m: item.z,
                };
                let _ = self.mode_mgr.mission.set_item(mission_item);
                self.push_statustext(MAV_SEVERITY_NOTICE, "MISSION_ITEM legacy accepted");
            }
        }
    }
}
