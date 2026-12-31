//! 时间、协议版本、时间同步与日志下载消息的编码器。

use super::{
    LogEntryMsg, CRC_EXTRA_LOG_DATA, CRC_EXTRA_LOG_ENTRY, CRC_EXTRA_PROTOCOL_VERSION,
    CRC_EXTRA_SYSTEM_TIME, CRC_EXTRA_TIMESYNC, MSG_ID_LOG_DATA, MSG_ID_LOG_ENTRY,
    MSG_ID_PROTOCOL_VERSION, MSG_ID_SYSTEM_TIME, MSG_ID_TIMESYNC,
};
use crate::encode_mavlink_v2;

// SYSTEM_TIME (msg 2, 12B)
pub fn encode_system_time(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    time_unix_usec: u64,
    time_boot_ms: u32,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 12];
    payload[0..8].copy_from_slice(&time_unix_usec.to_le_bytes());
    payload[8..12].copy_from_slice(&time_boot_ms.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_SYSTEM_TIME,
        CRC_EXTRA_SYSTEM_TIME,
        &payload,
        out,
    )
}

pub fn encode_protocol_version(sys_id: u8, comp_id: u8, seq: u8, out: &mut [u8]) -> Option<usize> {
    let mut payload = [0u8; 22];
    payload[0..2].copy_from_slice(&200u16.to_le_bytes());
    payload[2..4].copy_from_slice(&100u16.to_le_bytes());
    payload[4..6].copy_from_slice(&200u16.to_le_bytes());
    payload[6..14].copy_from_slice(b"mavlink2");
    payload[14..22].copy_from_slice(b"rp-v0.70");
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_PROTOCOL_VERSION,
        CRC_EXTRA_PROTOCOL_VERSION,
        &payload,
        out,
    )
}

pub fn encode_timesync(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    tc1: i64,
    ts1: i64,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 16];
    payload[0..8].copy_from_slice(&tc1.to_le_bytes());
    payload[8..16].copy_from_slice(&ts1.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_TIMESYNC,
        CRC_EXTRA_TIMESYNC,
        &payload,
        out,
    )
}

pub fn encode_log_entry(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    e: &LogEntryMsg,
    out: &mut [u8],
) -> Option<usize> {
    let mut payload = [0u8; 14];
    payload[0..4].copy_from_slice(&e.time_utc.to_le_bytes());
    payload[4..8].copy_from_slice(&e.size.to_le_bytes());
    payload[8..10].copy_from_slice(&e.id.to_le_bytes());
    payload[10..12].copy_from_slice(&e.num_logs.to_le_bytes());
    payload[12..14].copy_from_slice(&e.last_log_num.to_le_bytes());
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_LOG_ENTRY,
        CRC_EXTRA_LOG_ENTRY,
        &payload,
        out,
    )
}

pub fn encode_log_data(
    sys_id: u8,
    comp_id: u8,
    seq: u8,
    id: u16,
    ofs: u32,
    chunk: &[u8],
    out: &mut [u8],
) -> Option<usize> {
    let n = chunk.len().min(90);
    let mut payload = [0u8; 97];
    payload[0..4].copy_from_slice(&ofs.to_le_bytes());
    payload[4..6].copy_from_slice(&id.to_le_bytes());
    payload[6] = n as u8;
    payload[7..7 + n].copy_from_slice(&chunk[..n]);
    encode_mavlink_v2(
        sys_id,
        comp_id,
        seq,
        MSG_ID_LOG_DATA,
        CRC_EXTRA_LOG_DATA,
        &payload,
        out,
    )
}
