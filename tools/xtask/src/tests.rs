use crate::{apj::*, budget, elf32::Elf};

const ORIGIN: u32 = 0x0802_0000;
const PH: usize = 52;
const SH: usize = PH + 3 * 32;

fn put(buf: &mut [u8], i: usize, value: u32) {
    buf[i..i + 4].copy_from_slice(&value.to_le_bytes());
}

fn fixture() -> Vec<u8> {
    let mut f = vec![0; SH + 9 * 40];
    f[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
    put(&mut f, 16, 2 | (40 << 16));
    put(&mut f, 20, 1);
    put(&mut f, 28, PH as u32);
    put(&mut f, 32, SH as u32);
    put(&mut f, 40, 52 | (32 << 16));
    put(&mut f, 44, 3 | (40 << 16));
    put(&mut f, 48, 9 | (1 << 16));
    let names = f.len();
    f.push(0);
    for (i, name) in [
        ".shstrtab",
        ".vector_table",
        ".text",
        ".rodata",
        ".data",
        ".bss",
        ".dtcm",
        ".sram4",
    ]
    .iter()
    .enumerate()
    {
        let at = SH + (i + 1) * 40;
        let index = f.len() - names;
        put(&mut f, at, index as u32);
        f.extend(name.as_bytes());
        f.push(0);
    }
    let data = f.len() as u32;
    put(&mut f, SH + 44, 3);
    put(&mut f, SH + 56, names as u32);
    put(&mut f, SH + 60, data - names as u32);
    f.extend(0u8..16);
    for (i, addr) in [
        ORIGIN,
        ORIGIN + 4,
        ORIGIN + 12,
        0x24000000,
        0x24000004,
        0x20000000,
        0x38000000,
    ]
    .into_iter()
    .enumerate()
    {
        let at = SH + (i + 2) * 40;
        put(&mut f, at + 4, if i >= 4 { 8 } else { 1 });
        put(&mut f, at + 12, addr);
        put(&mut f, at + 16, data + i as u32 * 4);
        put(&mut f, at + 20, 4);
    }
    // Deliberately unordered, with a RAM-only segment and a four-byte Flash gap.
    for (i, (addr, off, len)) in [
        (ORIGIN + 12, data + 8, 8),
        (0x20000000, 0, 0),
        (ORIGIN, data, 8),
    ]
    .into_iter()
    .enumerate()
    {
        let at = PH + i * 32;
        put(&mut f, at, 1);
        put(&mut f, at + 4, off);
        put(&mut f, at + 12, addr);
        put(&mut f, at + 16, len);
        put(&mut f, at + 20, 8);
    }
    f
}

fn board() -> board_gen::BoardSpec {
    board_gen::parse_board_toml(include_str!("../../../boards/cuav-x7plus/board.toml")).unwrap()
}

#[test]
fn sections_and_flash() {
    let f = fixture();
    let e = Elf::parse(&f).unwrap();
    assert_eq!(e.sections.len(), 7);
    assert_eq!(e.sections[".vector_table"].addr, ORIGIN);
    assert_eq!(e.sections[".bss"].size, 4);
    assert_eq!(e.sections[".dtcm"].addr, 0x20000000);
    let image = budget::check(&board(), &e).unwrap();
    assert_eq!(
        image,
        [0, 1, 2, 3, 4, 5, 6, 7, 255, 255, 255, 255, 8, 9, 10, 11, 12, 13, 14, 15]
    );
}

#[test]
fn rejects_truncation_and_bad_identity() {
    let f = fixture();
    for end in 0..f.len() {
        assert!(Elf::parse(&f[..end]).is_err());
    }
    for i in [0, 4, 5, 18, 40, 42, 46, 50] {
        let mut bad = f.clone();
        bad[i] = 255;
        assert!(Elf::parse(&bad).is_err());
    }
}

#[test]
fn rejects_invalid_ranges_and_names() {
    for at in [
        28,
        32,
        SH + 56,
        SH + 80,
        SH + 96,
        SH + 100,
        PH + 4,
        PH + 12,
        PH + 16,
    ] {
        let mut f = fixture();
        put(&mut f, at, u32::MAX);
        assert!(Elf::parse(&f).is_err());
    }
    let mut f = fixture();
    let last_name_end = f.len() - 17;
    f[last_name_end] = 1;
    assert!(Elf::parse(&f).is_err());
}

#[test]
fn rejects_overlapping_below_origin_and_outside_flash() {
    for addr in [ORIGIN + 7, ORIGIN - 1, ORIGIN + 1017] {
        let mut f = fixture();
        put(&mut f, PH + 12, addr);
        assert!(Elf::parse(&f).unwrap().flat_image(ORIGIN, 1024).is_err());
    }
}

#[test]
fn vtor_and_flash_must_both_match() {
    let f = fixture();
    let e = Elf::parse(&f).unwrap();
    let mut spec = board();
    spec.flash.as_mut().unwrap().vtor_offset += 512;
    assert!(budget::check(&spec, &e).is_err());
    spec.flash.as_mut().unwrap().vtor_offset = ORIGIN;
    spec.flash.as_mut().unwrap().flash_origin += 512;
    assert!(budget::check(&spec, &e).is_err());
}

#[test]
fn hard_threshold_includes_data_in_flash_and_axi() {
    let f = fixture();
    let mut spec = board();
    spec.flash.as_mut().unwrap().flash_kb = 10;
    spec.memory.axi_sram_kb = Some(10);
    spec.memory.dtcm_kb = 10;
    spec.memory.sram4_kb = Some(10);
    for (name, other, region) in [
        (".text", 12, "Flash"),
        (".bss", 4, "AXI SRAM"),
        (".dtcm", 0, "DTCM"),
        (".sram4", 0, "SRAM4"),
    ] {
        let mut e = Elf::parse(&f).unwrap();
        e.sections.get_mut(name).unwrap().size = 9216 - other;
        assert!(budget::check(&spec, &e).is_ok());
        e.sections.get_mut(name).unwrap().size += 1;
        assert!(budget::check(&spec, &e).unwrap_err().contains(region));
    }
}

fn inflate(stream: &[u8]) -> Vec<u8> {
    assert_eq!(&stream[..2], &[0x78, 1]);
    let mut tail = &stream[2..];
    let mut out = Vec::new();
    loop {
        let flag = tail[0];
        assert!(flag <= 1);
        let len = u16::from_le_bytes([tail[1], tail[2]]);
        assert_eq!(!len, u16::from_le_bytes([tail[3], tail[4]]));
        let end = 5 + usize::from(len);
        out.extend_from_slice(&tail[5..end]);
        tail = &tail[end..];
        if flag == 1 {
            break;
        }
    }
    assert_eq!(tail, adler32(&out).to_be_bytes());
    out
}

fn decode(s: &str) -> Vec<u8> {
    let mut out = Vec::new();
    let (mut buf, mut bits) = (0u16, 0);
    for c in s.trim_end_matches('=').bytes() {
        let val = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            _ => panic!("bad base64"),
        };
        buf = (buf << 6) | u16::from(val);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((buf >> bits) as u8);
        }
    }
    out
}

#[test]
fn known_vectors() {
    assert_eq!(adler32(b"Wikipedia"), 0x11e60398);
    assert_eq!(zlib(b""), [120, 1, 1, 0, 0, 255, 255, 0, 0, 0, 1]);
    assert_eq!(base64(b""), "");
    assert_eq!(base64(b"f"), "Zg==");
    assert_eq!(base64(b"fo"), "Zm8=");
    assert_eq!(base64(b"foo"), "Zm9v");
}

#[test]
fn stored_block_roundtrip() {
    for n in [0, 1, 15, 65535, 65536, 131070, 132001] {
        let data: Vec<_> = (0..n).map(|i| i as u8).collect();
        let encoded = base64(&zlib(&data));
        assert_eq!(encoded.len() % 4, 0);
        assert_eq!(inflate(&decode(&encoded)), data);
    }
}

#[test]
fn package_fields_and_escaping() {
    let json = package(53, "test\"\\\n", "1.0.0", "a\tb", 123, b"abc");
    for field in [
        r#""magic": "APJFWv1""#,
        r#""board_id": 53"#,
        r#""board_revision": 0"#,
        r#""summary": "test\"\\\u000a""#,
        r#""description": "#,
        r#""version": "1.0.0""#,
        r#""image_size": 3"#,
        r#""extf_image_size": 0"#,
        r#""git_identity": "a\u0009b""#,
        r#""build_time": 123"#,
        r#""brand_name": "RustPilot""#,
    ] {
        assert!(json.contains(field), "{field}");
    }
    let image = json
        .split_once("\"image\": \"")
        .unwrap()
        .1
        .split('"')
        .next()
        .unwrap();
    assert_eq!(inflate(&decode(image)), b"abc");
}

#[test]
fn rejects_unsupported_firmware_options() {
    for args in [
        "fw --board stm32-pixhawk6x --renode",
        "fw --board invalid",
        "release-apj --board all --out no",
        "release-apj --board cuav-x7plus",
        "fw --skip-build",
    ] {
        assert!(crate::run(
            &args
                .split_whitespace()
                .map(String::from)
                .collect::<Vec<_>>()
        )
        .is_err());
    }
}
