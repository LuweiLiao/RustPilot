//! `GPS`、`ISBH`/`ISBD`、`RPKI`/`RPKO` 记录的解析与批次拼装。

use rp_ap_compat::{DfRpki, DfRpko};

use crate::decode::{find_array, find_f32, find_f64_and_fmt, find_u64, Fields};
use crate::log::{GpsFix, IsbBatch, LogEvent, ParsedLog};

/// 处理一条扩展记录；名称不认识时什么也不做。字段缺失计入 `decode_errors`。
pub(crate) fn parse_extended(parsed: &mut ParsedLog, name: &str, time_us: u64, fields: &Fields) {
    let ok = match name {
        "GPS" => parse_gps(parsed, time_us, fields),
        "ISBH" => parse_isbh(parsed, time_us, fields),
        "ISBD" => parse_isbd(parsed, fields),
        "RPKI" => parse_rpki(parsed, time_us, fields),
        "RPKO" => parse_rpko(parsed, time_us, fields),
        _ => return,
    };
    if ok.is_none() {
        parsed.counts.decode_errors += 1;
    }
}

/// 日志读完后，样本数不足的批次计为解码错误
pub(crate) fn finish(parsed: &mut ParsedLog) {
    let incomplete = parsed
        .isb_batches
        .iter()
        .filter(|b| !b.is_complete())
        .count();
    parsed.counts.decode_errors += incomplete;
}

fn f32s<const N: usize>(fields: &Fields, names: [&str; N]) -> Option<[f32; N]> {
    let mut out = [0.0; N];
    for (slot, name) in out.iter_mut().zip(names) {
        *slot = find_f32(fields, name)?;
    }
    Some(out)
}

fn parse_gps(parsed: &mut ParsedLog, time_us: u64, fields: &Fields) -> Option<()> {
    // 多接收机日志只用实例 0，避免位置在两台之间跳变
    if find_u64(fields, "I").is_some_and(|i| i != 0) {
        return Some(());
    }
    // `L` 已换算为度；`i` 是 degE7 原始值
    let degrees =
        |name| find_f64_and_fmt(fields, name).map(|(v, ch)| if ch == 'L' { v } else { v * 1e-7 });
    // `e` 已换算为米；本项目的 `i` 是毫米
    let alt_m = find_f64_and_fmt(fields, "Alt").map(|(v, ch)| match ch {
        'i' => v * 1e-3,
        _ => v,
    })?;
    let fix = GpsFix {
        time_us,
        status: find_u64(fields, "Status")? as u8,
        lat_deg: degrees("Lat")?,
        lng_deg: degrees("Lng")?,
        alt_m,
        speed_mps: find_f32(fields, "Spd")?,
        course_deg: find_f32(fields, "GCrs"),
        vz_mps: find_f32(fields, "VZ")?,
    };
    parsed.counts.gps += 1;
    parsed.events.push(LogEvent::Gps(fix));
    Some(())
}

fn parse_isbh(parsed: &mut ParsedLog, time_us: u64, fields: &Fields) -> Option<()> {
    let batch = IsbBatch {
        time_us,
        batch_seq: find_u64(fields, "N")? as u16,
        sensor_type: find_u64(fields, "type")? as u8,
        instance: find_u64(fields, "instance")? as u8,
        mul: find_u64(fields, "mul")? as u16,
        sample_count: find_u64(fields, "smp_cnt")? as usize,
        sample_us: find_u64(fields, "SampleUS")?,
        sample_rate_hz: find_f32(fields, "smp_rate")?,
        x: Vec::new(),
        y: Vec::new(),
        z: Vec::new(),
        blocks: 0,
    };
    parsed.counts.isbh += 1;
    parsed.isb_batches.push(batch);
    Some(())
}

/// 找不到对应 `ISBH` 或块序号不连续时返回 `None`
fn parse_isbd(parsed: &mut ParsedLog, fields: &Fields) -> Option<()> {
    let batch_seq = find_u64(fields, "N")? as u16;
    let block = find_u64(fields, "seqno")? as usize;
    let x = find_array(fields, "x")?;
    let y = find_array(fields, "y")?;
    let z = find_array(fields, "z")?;
    parsed.counts.isbd += 1;
    let batch = parsed
        .isb_batches
        .iter_mut()
        .rev()
        .find(|b| b.batch_seq == batch_seq)?;
    if batch.blocks != block || batch.is_complete() {
        return None;
    }
    let take = (batch.sample_count - batch.x.len()).min(x.len());
    batch.x.extend_from_slice(x.get(..take)?);
    batch.y.extend_from_slice(y.get(..take)?);
    batch.z.extend_from_slice(z.get(..take)?);
    batch.blocks += 1;
    Some(())
}

fn parse_rpki(parsed: &mut ParsedLog, time_us: u64, fields: &Fields) -> Option<()> {
    let rec = DfRpki {
        time_us,
        kind: find_u64(fields, "Kind")? as u8,
        instance: find_u64(fields, "I")? as u8,
        obs_us: find_u64(fields, "ObsUS")?,
        v: f32s(fields, ["V0", "V1", "V2", "V3", "V4", "V5"])?,
        r: f32s(fields, ["R0", "R1"])?,
    };
    parsed.counts.rpki += 1;
    parsed.events.push(LogEvent::Rpki(rec));
    Some(())
}

fn parse_rpko(parsed: &mut ParsedLog, time_us: u64, fields: &Fields) -> Option<()> {
    let rec = DfRpko {
        time_us,
        lane: find_u64(fields, "Lane")? as u8,
        rpy_rad: f32s(fields, ["R", "P", "Y"])?,
        vel_ned: f32s(fields, ["VN", "VE", "VD"])?,
        pos_ned: f32s(fields, ["PN", "PE", "PD"])?,
        wind_ne: f32s(fields, ["WN", "WE"])?,
        terrain_m: find_f32(fields, "TH")?,
    };
    parsed.counts.rpko += 1;
    parsed.events.push(LogEvent::Rpko(rec));
    Some(())
}
