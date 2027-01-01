//! 单字段与单记录解码，以及按列名查找。

use crate::log::{FieldValue, FormatDef};

pub(crate) fn trim_nul_ascii(slice: &[u8]) -> String {
    let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
    String::from_utf8_lossy(&slice[..end]).trim().to_string()
}

/// 按 ArduPilot DataFlash 格式字符解码单个字段并返回 `(FieldValue, 字节宽度)`
fn decode_field(payload: &[u8], offset: usize, fmt: char) -> Option<(FieldValue, usize)> {
    let rem = payload.get(offset..)?;
    match fmt {
        'b' => {
            let v = i8::from_le_bytes([*rem.first()?]);
            Some((FieldValue::I64(v as i64), 1))
        }
        'B' | 'M' => {
            let v = *rem.first()?;
            Some((FieldValue::U64(v as u64), 1))
        }
        'h' => {
            if rem.len() < 2 {
                return None;
            }
            let v = i16::from_le_bytes([rem[0], rem[1]]);
            Some((FieldValue::I64(v as i64), 2))
        }
        'H' => {
            if rem.len() < 2 {
                return None;
            }
            let v = u16::from_le_bytes([rem[0], rem[1]]);
            Some((FieldValue::U64(v as u64), 2))
        }
        'c' => {
            if rem.len() < 2 {
                return None;
            }
            let v = i16::from_le_bytes([rem[0], rem[1]]) as f64 * 1e-2;
            Some((FieldValue::F64(v), 2))
        }
        'C' => {
            if rem.len() < 2 {
                return None;
            }
            let v = u16::from_le_bytes([rem[0], rem[1]]) as f64 * 1e-2;
            Some((FieldValue::F64(v), 2))
        }
        'i' => {
            if rem.len() < 4 {
                return None;
            }
            let v = i32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]);
            Some((FieldValue::I64(v as i64), 4))
        }
        'I' => {
            if rem.len() < 4 {
                return None;
            }
            let v = u32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]);
            Some((FieldValue::U64(v as u64), 4))
        }
        'e' => {
            if rem.len() < 4 {
                return None;
            }
            let v = i32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]) as f64 * 1e-2;
            Some((FieldValue::F64(v), 4))
        }
        'E' => {
            if rem.len() < 4 {
                return None;
            }
            let v = u32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]) as f64 * 1e-2;
            Some((FieldValue::F64(v), 4))
        }
        'L' => {
            if rem.len() < 4 {
                return None;
            }
            let v = i32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]) as f64 * 1e-7;
            Some((FieldValue::F64(v), 4))
        }
        'f' => {
            if rem.len() < 4 {
                return None;
            }
            let v = f32::from_le_bytes([rem[0], rem[1], rem[2], rem[3]]) as f64;
            Some((FieldValue::F64(v), 4))
        }
        'd' => {
            if rem.len() < 8 {
                return None;
            }
            let v = f64::from_le_bytes([
                rem[0], rem[1], rem[2], rem[3], rem[4], rem[5], rem[6], rem[7],
            ]);
            Some((FieldValue::F64(v), 8))
        }
        'q' => {
            if rem.len() < 8 {
                return None;
            }
            let v = i64::from_le_bytes([
                rem[0], rem[1], rem[2], rem[3], rem[4], rem[5], rem[6], rem[7],
            ]);
            Some((FieldValue::I64(v), 8))
        }
        'Q' => {
            if rem.len() < 8 {
                return None;
            }
            let v = u64::from_le_bytes([
                rem[0], rem[1], rem[2], rem[3], rem[4], rem[5], rem[6], rem[7],
            ]);
            Some((FieldValue::U64(v), 8))
        }
        'n' => {
            if rem.len() < 4 {
                return None;
            }
            Some((FieldValue::Text(trim_nul_ascii(&rem[..4])), 4))
        }
        'N' => {
            if rem.len() < 16 {
                return None;
            }
            Some((FieldValue::Text(trim_nul_ascii(&rem[..16])), 16))
        }
        'Z' => {
            if rem.len() < 64 {
                return None;
            }
            Some((FieldValue::Text(trim_nul_ascii(&rem[..64])), 64))
        }
        'a' => {
            // ArduPilot int16[32] 固定数组（64 字节）
            if rem.len() < 64 {
                return None;
            }
            let samples = rem[..64]
                .chunks_exact(2)
                .map(|c| i16::from_le_bytes([c[0], c[1]]))
                .collect();
            Some((FieldValue::Array(samples), 64))
        }
        _ => None,
    }
}

/// 一条记录的 `(列名, 格式字符, 值)`
pub(crate) type Fields = [(String, char, FieldValue)];

pub(crate) fn find_f64_and_fmt(fields: &Fields, name: &str) -> Option<(f64, char)> {
    fields
        .iter()
        .find(|(c, _, _)| c == name)
        .and_then(|(_, ch, v)| match *v {
            FieldValue::U64(x) => Some((x as f64, *ch)),
            FieldValue::I64(x) => Some((x as f64, *ch)),
            FieldValue::F64(x) => Some((x, *ch)),
            _ => None,
        })
}

pub(crate) fn find_array<'a>(fields: &'a Fields, name: &str) -> Option<&'a [i16]> {
    fields
        .iter()
        .find(|(c, _, _)| c == name)
        .and_then(|(_, _, v)| match v {
            FieldValue::Array(a) => Some(a.as_slice()),
            _ => None,
        })
}

pub(crate) fn decode_record_fields(
    def: &FormatDef,
    payload: &[u8],
) -> Option<Vec<(String, char, FieldValue)>> {
    let mut out = Vec::with_capacity(def.format.len());
    let mut offset = 0usize;
    for (idx, &fmt_ch) in def.format.iter().enumerate() {
        let (val, width) = decode_field(payload, offset, fmt_ch)?;
        offset += width;
        let col_name = def.columns.get(idx).cloned().unwrap_or_default();
        out.push((col_name, fmt_ch, val));
    }
    Some(out)
}

pub(crate) fn find_u64(fields: &[(String, char, FieldValue)], name: &str) -> Option<u64> {
    fields
        .iter()
        .find(|(c, _, _)| c == name)
        .and_then(|(_, _, v)| v.as_u64())
}

pub(crate) fn find_f32(fields: &[(String, char, FieldValue)], name: &str) -> Option<f32> {
    fields
        .iter()
        .find(|(c, _, _)| c == name)
        .and_then(|(_, _, v)| v.as_f32())
}

pub(crate) fn find_f32_and_fmt(
    fields: &[(String, char, FieldValue)],
    name: &str,
) -> Option<(f32, char)> {
    fields
        .iter()
        .find(|(c, _, _)| c == name)
        .and_then(|(_, ch, v)| v.as_f32().map(|x| (x, *ch)))
}

pub(crate) fn find_str<'a>(
    fields: &'a [(String, char, FieldValue)],
    name: &str,
) -> Option<&'a str> {
    fields
        .iter()
        .find(|(c, _, _)| c == name)
        .and_then(|(_, _, v)| v.as_str())
}
