//! Mission protocol: list, item request, upload and clear handlers.

use super::{GcsHost, MavLinkSink};
use crate::state::MissionSyncCmd;
use rp_ap_compat::mavlink_gcs::*;
use rp_flight_core::MissionItem;

fn mission_ack<H: GcsHost>(
    h: &mut H,
    sink: MavLinkSink,
    seq: &mut u8,
    target: u8,
    target_component: u8,
    ty: u8,
    result: u8,
) {
    let mut b = [0u8; 280];
    if let Some(n) = encode_mission_ack(
        h.sys_id(),
        1,
        *seq,
        target,
        target_component,
        result,
        ty,
        &mut b,
    ) {
        h.send_reply(sink, &b[..n]);
        *seq = seq.wrapping_add(1);
    }
}

pub(super) async fn request_list<H: GcsHost>(
    h: &mut H,
    r: MissionRequestList,
    seq: &mut u8,
    sink: MavLinkSink,
) {
    let count = if r.mission_type == MAV_MISSION_TYPE_MISSION {
        h.with_mission_state(|s| s.store.len() as u16).await
    } else {
        0
    };
    let mut b = [0u8; 280];
    if let Some(n) = encode_mission_count(
        h.sys_id(),
        1,
        *seq,
        count,
        r.src_sys_id,
        r.src_comp_id,
        r.mission_type,
        &mut b,
    ) {
        h.send_reply(sink, &b[..n]);
        *seq = seq.wrapping_add(1);
    }
}

pub(super) async fn request_int<H: GcsHost>(
    h: &mut H,
    r: MissionRequestInt,
    seq: &mut u8,
    sink: MavLinkSink,
) {
    if let Some(item) = h
        .with_mission_state(|s| s.store.get_item(r.seq as usize).copied())
        .await
    {
        let i = MissionItemInt {
            src_sys_id: h.sys_id(),
            src_comp_id: 1,
            param1: item.params[0],
            param2: item.params[1],
            param3: item.params[2],
            param4: item.params[3],
            x: item.x_lat_1e7,
            y: item.y_lon_1e7,
            z: item.z_alt_m,
            seq: item.seq,
            command: item.command,
            target_system: r.src_sys_id,
            target_component: r.src_comp_id,
            frame: item.frame,
            current: item.current as u8,
            autocontinue: item.autocontinue as u8,
            mission_type: r.mission_type,
        };
        let mut b = [0u8; 280];
        if let Some(n) = encode_mission_item_int(h.sys_id(), 1, *seq, &i, &mut b) {
            h.send_reply(sink, &b[..n]);
            *seq = seq.wrapping_add(1);
        }
    }
}

pub(super) async fn count<H: GcsHost>(h: &mut H, m: MissionCount, seq: &mut u8, sink: MavLinkSink) {
    if m.mission_type != MAV_MISSION_TYPE_MISSION {
        mission_ack(
            h,
            sink,
            seq,
            m.src_sys_id,
            m.src_comp_id,
            m.mission_type,
            MAV_MISSION_UNSUPPORTED,
        );
    } else if m.count > 64 {
        mission_ack(
            h,
            sink,
            seq,
            m.src_sys_id,
            m.src_comp_id,
            m.mission_type,
            MAV_MISSION_NO_SPACE,
        );
    } else {
        h.with_mission_state(|s| {
            s.store.clear();
            s.store.set_expected_count(m.count);
            s.upload_active = m.count > 0;
            s.upload_expected = m.count;
            s.upload_next_seq = 0;
        })
        .await;
        h.push_mission_sync(MissionSyncCmd::Clear);
        if m.count == 0 {
            mission_ack(
                h,
                sink,
                seq,
                m.src_sys_id,
                m.src_comp_id,
                m.mission_type,
                MAV_MISSION_ACCEPTED,
            );
        } else {
            let mut b = [0u8; 280];
            if let Some(n) = encode_mission_request_int(
                h.sys_id(),
                1,
                *seq,
                0,
                m.src_sys_id,
                m.src_comp_id,
                m.mission_type,
                &mut b,
            ) {
                h.send_reply(sink, &b[..n]);
                *seq = seq.wrapping_add(1);
            }
        }
    }
}

pub(super) async fn item_int<H: GcsHost>(
    h: &mut H,
    i: MissionItemInt,
    seq: &mut u8,
    sink: MavLinkSink,
) {
    let valid = h
        .with_mission_state(|s| s.upload_active && i.seq == s.upload_next_seq && i.seq < 64)
        .await;
    if !valid {
        mission_ack(
            h,
            sink,
            seq,
            i.src_sys_id,
            i.src_comp_id,
            i.mission_type,
            MAV_MISSION_INVALID_SEQUENCE,
        );
        return;
    }
    let accepted = h
        .with_mission_state(|s| {
            if s.upload_active && i.seq == s.upload_next_seq && i.seq < 64 {
                let item = MissionItem {
                    seq: i.seq,
                    frame: i.frame,
                    command: i.command,
                    current: i.current != 0,
                    autocontinue: i.autocontinue != 0,
                    params: [i.param1, i.param2, i.param3, i.param4],
                    x_lat_1e7: i.x,
                    y_lon_1e7: i.y,
                    z_alt_m: i.z,
                };
                if s.store.set_item(item) {
                    s.upload_next_seq += 1;
                    return Some(item);
                }
            }
            None
        })
        .await;
    if let Some(item) = accepted {
        h.push_mission_sync(MissionSyncCmd::SetItem(item));
    }
    let state = h
        .with_mission_state(|s| (s.upload_active, s.upload_next_seq, s.upload_expected))
        .await;
    if state.0 {
        if state.1 >= state.2 {
            h.with_mission_state(|s| s.upload_active = false).await;
            mission_ack(
                h,
                sink,
                seq,
                i.src_sys_id,
                i.src_comp_id,
                i.mission_type,
                MAV_MISSION_ACCEPTED,
            );
        } else {
            let mut b = [0u8; 280];
            if let Some(n) = encode_mission_request_int(
                h.sys_id(),
                1,
                *seq,
                state.1,
                i.src_sys_id,
                i.src_comp_id,
                i.mission_type,
                &mut b,
            ) {
                h.send_reply(sink, &b[..n]);
                *seq = seq.wrapping_add(1);
            }
        }
    }
}

pub(super) async fn clear_all<H: GcsHost>(
    h: &mut H,
    c: MissionClearAll,
    seq: &mut u8,
    sink: MavLinkSink,
) {
    if c.mission_type == MAV_MISSION_TYPE_MISSION {
        h.with_mission_state(|s| {
            s.store.clear();
            s.upload_active = false;
        })
        .await;
        h.push_mission_sync(MissionSyncCmd::Clear);
    }
    mission_ack(
        h,
        sink,
        seq,
        c.src_sys_id,
        c.src_comp_id,
        c.mission_type,
        MAV_MISSION_ACCEPTED,
    );
}
