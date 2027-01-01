use std::fmt::Write;

pub fn adler32(input: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &byte in input {
        a = (a + u32::from(byte)) % 65521;
        b = (b + a) % 65521;
    }
    b << 16 | a
}

pub fn zlib(input: &[u8]) -> Vec<u8> {
    let mut out = vec![0x78, 0x01];
    let mut rest = input;
    // Even the empty stream needs a final stored block.
    loop {
        let len = rest.len().min(u16::MAX as usize) as u16;
        let (block, tail) = rest.split_at(len as usize);
        out.push(u8::from(tail.is_empty()));
        out.extend(len.to_le_bytes());
        out.extend((!len).to_le_bytes());
        out.extend_from_slice(block);
        if tail.is_empty() {
            break;
        }
        rest = tail;
    }
    out.extend(adler32(input).to_be_bytes());
    out
}

pub fn base64(input: &[u8]) -> String {
    const ABC: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let mut buf = [0; 4];
        buf[1..=chunk.len()].copy_from_slice(chunk);
        let value = u32::from_be_bytes(buf);
        for (i, shift) in [18, 12, 6, 0].into_iter().enumerate() {
            out.push(if i > chunk.len() {
                '='
            } else {
                ABC[((value >> shift) & 63) as usize] as char
            });
        }
    }
    out
}

fn escape(text: &str) -> String {
    let mut out = String::new();
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\0'..='\x1f' => write!(out, "\\u{:04x}", c as u32).unwrap(),
            _ => out.push(c),
        }
    }
    out
}

pub fn package(
    board_id: u16,
    summary: &str,
    version: &str,
    git: &str,
    build_time: u64,
    raw: &[u8],
) -> String {
    let summary = escape(summary);
    let git = escape(git);
    let version = escape(version);
    let size = raw.len();
    let image = base64(&zlib(raw));
    format!(
        r#"{{
  "magic": "APJFWv1",
  "board_id": {board_id},
  "board_revision": 0,
  "summary": "{summary}",
  "description": "Firmware for {summary}",
  "version": "{version}",
  "image_size": {size},
  "extf_image_size": 0,
  "git_identity": "{git}",
  "build_time": {build_time},
  "brand_name": "RustPilot",
  "image": "{image}"
}}
"#
    )
}
