//! Parameter, dataflash log, global origin, timesync and MAVFTP handlers.

use super::{GcsHost, MavLinkSink};
use crate::state::LogDownloadJob;
use rp_ap_compat::mavlink_ardupilot::{
    encode_gps_global_origin, encode_log_entry, encode_timesync, LogEntryMsg, LogRequestData,
    SetGpsGlobalOrigin, TimesyncMsg,
};
use rp_ap_compat::mavlink_gcs::*;
use rp_ap_compat::telemetry::emit_param_by_combined_index;
use rp_params::{CoreParams, ExtendedParams};

pub(super) async fn param_read<H: GcsHost>(
    h: &mut H,
    r: ParamRequestRead,
    seq: &mut u8,
    sink: MavLinkSink,
) {
    let core = h.get_core_params().await;
    let ext = h.get_ext_params().await;
    let idx = if r.param_index >= 0 {
        Some(r.param_index as usize)
    } else {
        core::str::from_utf8(&r.param_id).ok().and_then(|n| {
            CoreParams::find_index(n.trim_end_matches('\0')).or_else(|| {
                ExtendedParams::<768>::find_index(n.trim_end_matches('\0'))
                    .map(|i| CoreParams::param_count() + i)
            })
        })
    };
    if let Some(i) = idx.filter(|i| *i < CoreParams::param_count() + ext.count()) {
        if emit_param_by_combined_index(h.sys_id(), seq, &core, &ext, i, |x| h.send_reply(sink, x))
        {
        }
    }
}

pub(super) async fn param_set<H: GcsHost>(h: &mut H, name: &[u8], value: f32, sink: MavLinkSink) {
    if let Ok(n) = core::str::from_utf8(name) {
        if let Some((i, p)) = h.set_core_param(n, value).await {
            h.on_core_param_updated(n, &p);
            h.schedule_param_echo(sink, i);
        } else if let Some(i) = h.set_ext_param(n, value).await {
            h.schedule_param_echo(sink, CoreParams::param_count() + i);
        }
    }
}

pub(super) fn timesync<H: GcsHost>(h: &mut H, t: TimesyncMsg, seq: &mut u8, sink: MavLinkSink) {
    let mut b = [0u8; 280];
    if let Some(n) = encode_timesync(h.sys_id(), 1, *seq, h.now_us() as i64, t.ts1, &mut b) {
        h.send_reply(sink, &b[..n]);
        *seq = seq.wrapping_add(1);
    }
}

pub(super) async fn log_list<H: GcsHost>(h: &mut H, seq: &mut u8, sink: MavLinkSink) {
    let size = h.blackbox_ram_used_bytes().await;
    let id = h.current_log_id();
    let mut b = [0u8; 280];
    let e = LogEntryMsg {
        time_utc: 0,
        size,
        id,
        num_logs: 1,
        last_log_num: id,
    };
    if let Some(n) = encode_log_entry(h.sys_id(), 1, *seq, &e, &mut b) {
        h.send_reply(sink, &b[..n]);
        *seq = seq.wrapping_add(1);
    }
}

pub(super) fn log_data<H: GcsHost>(h: &mut H, r: LogRequestData) {
    h.set_log_download_job(LogDownloadJob {
        active: true,
        id: r.id,
        next_ofs: r.ofs,
        end_ofs: r.ofs.saturating_add(r.count),
    })
}

pub(super) fn set_global_origin<H: GcsHost>(
    h: &mut H,
    o: SetGpsGlobalOrigin,
    seq: &mut u8,
    sink: MavLinkSink,
) {
    h.request_set_home(o.latitude_e7, o.longitude_e7, o.altitude_mm as f32 * 0.001);
    let mut b = [0u8; 280];
    if let Some(n) = encode_gps_global_origin(
        h.sys_id(),
        1,
        *seq,
        o.latitude_e7,
        o.longitude_e7,
        o.altitude_mm,
        h.now_us(),
        &mut b,
    ) {
        h.send_reply(sink, &b[..n]);
        *seq = seq.wrapping_add(1);
    }
}

pub(super) async fn mavftp<H: GcsHost>(h: &mut H, raw: &[u8], seq: &mut u8, sink: MavLinkSink) {
    let mut b = [0u8; 280];
    let (n, rev) = h.handle_mavftp(*seq, raw, &mut b).await;
    if let Some(n) = n {
        h.send_reply(sink, &b[..n]);
        *seq = seq.wrapping_add(1);
    }
    if let Some(r) = rev {
        h.notify_wasm_hot_reload(r);
    }
}
