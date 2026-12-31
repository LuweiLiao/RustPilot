//! 单一职责：FAT32 8.3 短文件名与 `NNNNNNNN.BIN` 日志名的编码、校验和解析。

use super::Fat32Error;

/// 可转换为 FAT32 8.3 短文件名（11 字节大写空格填充）的参数契约
pub trait FatName83 {
    fn to_83(&self) -> Result<[u8; 11], Fat32Error>;
}

impl FatName83 for [u8; 11] {
    fn to_83(&self) -> Result<[u8; 11], Fat32Error> {
        validate_raw_83(self)?;
        Ok(*self)
    }
}

impl FatName83 for &[u8; 11] {
    fn to_83(&self) -> Result<[u8; 11], Fat32Error> {
        validate_raw_83(self)?;
        Ok(**self)
    }
}

impl FatName83 for str {
    fn to_83(&self) -> Result<[u8; 11], Fat32Error> {
        format_83_name(self)
    }
}

impl FatName83 for &str {
    fn to_83(&self) -> Result<[u8; 11], Fat32Error> {
        format_83_name(self)
    }
}

fn is_valid_83_char(b: u8) -> bool {
    b.is_ascii_alphanumeric()
        || matches!(
            b,
            b'!' | b'#'
                | b'$'
                | b'%'
                | b'&'
                | b'\''
                | b'('
                | b')'
                | b'-'
                | b'@'
                | b'^'
                | b'_'
                | b'`'
                | b'{'
                | b'}'
                | b'~'
        )
}

fn validate_raw_83(raw: &[u8; 11]) -> Result<(), Fat32Error> {
    if raw[0] == b' ' || raw[0] == 0x00 || raw[0] == 0xE5 {
        return Err(Fat32Error::InvalidName);
    }
    for &b in raw {
        if b != b' ' && !is_valid_83_char(b) {
            return Err(Fat32Error::InvalidName);
        }
    }
    Ok(())
}

/// 将标准短文件名（如 `"APM"`、`"LOGS"`、`"SCRIPTS"`、`"00000001.BIN"`、`"MAIN.WSM"`）
/// 格式化为 11 字节 FAT32 8.3 大写空格填充名。
pub fn format_83_name(name: &str) -> Result<[u8; 11], Fat32Error> {
    let bytes = name.as_bytes();
    if bytes.is_empty() || bytes == b"." || bytes == b".." {
        return Err(Fat32Error::InvalidName);
    }

    let mut dot_pos: Option<usize> = None;
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'.' {
            if dot_pos.is_some() {
                return Err(Fat32Error::InvalidName);
            }
            dot_pos = Some(i);
        }
    }

    let (base, ext) = match dot_pos {
        Some(idx) => {
            let b = &bytes[..idx];
            let e = &bytes[idx + 1..];
            if b.is_empty() || e.is_empty() || b.len() > 8 || e.len() > 3 {
                return Err(Fat32Error::InvalidName);
            }
            (b, e)
        }
        None => {
            if bytes.len() > 8 {
                return Err(Fat32Error::InvalidName);
            }
            (bytes, &[][..])
        }
    };

    let mut out = [b' '; 11];
    for (i, &b) in base.iter().enumerate() {
        if !is_valid_83_char(b) {
            return Err(Fat32Error::InvalidName);
        }
        out[i] = b.to_ascii_uppercase();
    }
    for (i, &b) in ext.iter().enumerate() {
        if !is_valid_83_char(b) {
            return Err(Fat32Error::InvalidName);
        }
        out[8 + i] = b.to_ascii_uppercase();
    }

    Ok(out)
}

/// 将 1..=99_999_999 序号编码为 ArduPilot 8.3 日志名 `NNNNNNNN.BIN`（`[u8; 11]`）
pub fn format_log_filename_83(mut num: u32) -> [u8; 11] {
    let mut out = *b"00000000BIN";
    for i in (0..8).rev() {
        out[i] = b'0' + (num % 10) as u8;
        num /= 10;
    }
    out
}

/// 若 11 字节 8.3 名称符合 `NNNNNNNN.BIN`（8 位十进制数字 + `BIN`），解析其序号
pub fn parse_log_filename_83(name83: &[u8; 11]) -> Option<u32> {
    if &name83[8..11] != b"BIN" {
        return None;
    }
    let mut val = 0u32;
    for &b in &name83[0..8] {
        if !b.is_ascii_digit() {
            return None;
        }
        val = val.checked_mul(10)?.checked_add((b - b'0') as u32)?;
    }
    Some(val)
}
