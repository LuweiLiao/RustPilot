//! OSD DisplayPort 帧与 HUD 渲染测试。

use super::{
    encode_dp_clear_screen, encode_dp_draw_screen, encode_dp_heartbeat, encode_dp_options,
    encode_dp_release, encode_dp_write_string, msp_v1_checksum, render_displayport_frame,
    OsdCanvas, OsdTelemetry, DP_ATTR_BLINK, DP_ATTR_NORMAL, DP_OPTION_HD_50X18,
    DP_SUBCMD_CLEAR_SCREEN, DP_SUBCMD_DRAW_SCREEN, DP_SUBCMD_HEARTBEAT, DP_SUBCMD_OPTIONS,
    DP_SUBCMD_RELEASE, DP_SUBCMD_WRITE_STRING, MSP_DISPLAYPORT,
};

/// 解析流中的每一条 MSP v1 帧并严格校验 `$M<` 帧头与 XOR 校验和
fn parse_msp_stream(bytes: &[u8]) -> ([u8; 32], usize, [usize; 32], [usize; 32]) {
    let mut subcmds = [0u8; 32];
    let mut payload_starts = [0usize; 32];
    let mut payload_lens = [0usize; 32];
    let mut count = 0usize;
    let mut pos = 0usize;
    while pos < bytes.len() {
        assert!(pos + 6 <= bytes.len(), "truncated MSP frame at {pos}");
        assert_eq!(&bytes[pos..pos + 3], b"$M<", "bad MSP header at {pos}");
        let len = bytes[pos + 3] as usize;
        let cmd = bytes[pos + 4];
        assert_eq!(cmd, MSP_DISPLAYPORT);
        assert!(pos + 6 + len <= bytes.len(), "payload overflow at {pos}");
        let payload = &bytes[pos + 5..pos + 5 + len];
        let expected_crc = msp_v1_checksum(cmd, payload);
        assert_eq!(bytes[pos + 5 + len], expected_crc, "bad XOR CRC at {pos}");
        assert!(len >= 1);
        subcmds[count] = payload[0];
        payload_starts[count] = pos + 5;
        payload_lens[count] = len;
        count += 1;
        pos += 6 + len;
    }
    assert_eq!(pos, bytes.len());
    (subcmds, count, payload_starts, payload_lens)
}

#[test]
fn individual_displayport_subcommands_have_exact_wire_bytes_and_xor_crc() {
    let mut buf = [0u8; 64];

    // 1 ^ 182 ^ 0 = 183 (0xB7)
    let n = encode_dp_heartbeat(&mut buf).unwrap();
    assert_eq!(&buf[..n], &[b'$', b'M', b'<', 1, 182, 0, 183]);

    // 1 ^ 182 ^ 1 = 182 (0xB6)
    let n = encode_dp_release(&mut buf).unwrap();
    assert_eq!(&buf[..n], &[b'$', b'M', b'<', 1, 182, 1, 182]);

    // 1 ^ 182 ^ 2 = 181 (0xB5)
    let n = encode_dp_clear_screen(&mut buf).unwrap();
    assert_eq!(&buf[..n], &[b'$', b'M', b'<', 1, 182, 2, 181]);

    // 1 ^ 182 ^ 4 = 179 (0xB3)
    let n = encode_dp_draw_screen(&mut buf).unwrap();
    assert_eq!(&buf[..n], &[b'$', b'M', b'<', 1, 182, 4, 179]);

    // 3 ^ 182 ^ 5 ^ 0 ^ 1 = 177 (0xB1)
    let n = encode_dp_options(0, DP_OPTION_HD_50X18, &mut buf).unwrap();
    assert_eq!(&buf[..n], &[b'$', b'M', b'<', 3, 182, 5, 0, 1, 177]);

    // 6 ^ 182 ^ 3 ^ 2 ^ 5 ^ 0 ^ b'O' ^ b'K' = 182
    let expected_crc = msp_v1_checksum(MSP_DISPLAYPORT, &[3, 2, 5, 0, b'O', b'K']);
    let n = encode_dp_write_string(2, 5, DP_ATTR_NORMAL, "OK", &mut buf).unwrap();
    assert_eq!(
        &buf[..n],
        &[
            b'$',
            b'M',
            b'<',
            6,
            182,
            3,
            2,
            5,
            0,
            b'O',
            b'K',
            expected_crc
        ]
    );
}

#[test]
fn osd_canvas_hd_options_heartbeat_and_release_stream_validly() {
    let mut buf = [0u8; 512];
    let mut canvas = OsdCanvas::with_dimensions(&mut buf, 50, 18);
    assert_eq!((canvas.cols(), canvas.rows()), (50, 18));
    assert!(canvas.heartbeat());
    assert!(canvas.options(0, DP_OPTION_HD_50X18));
    canvas.render_hud(&OsdTelemetry {
        armed: true,
        mode_name: "AUTO",
        voltage_v: 24.1,
        current_a: 9.8,
        alt_m: 120.0,
        groundspeed_mps: 12.5,
        roll_deg: 22.0,
        pitch_deg: -14.0,
        gps_sats: 18,
        rssi_pct: 99,
        warning: None,
    });
    assert!(canvas.release());
    let total = canvas.finish();
    let (subcmds, count, _, _) = parse_msp_stream(&buf[..total]);
    assert_eq!(subcmds[0], DP_SUBCMD_HEARTBEAT);
    assert_eq!(subcmds[1], DP_SUBCMD_OPTIONS);
    assert_eq!(subcmds[2], DP_SUBCMD_CLEAR_SCREEN);
    assert_eq!(subcmds[count - 2], DP_SUBCMD_DRAW_SCREEN);
    assert_eq!(subcmds[count - 1], DP_SUBCMD_RELEASE);
}

#[test]
fn render_displayport_frame_emits_valid_hud_sequence() {
    let telem = OsdTelemetry {
        armed: true,
        mode_name: "LOITER",
        voltage_v: 22.8,
        current_a: 14.3,
        alt_m: 35.6,
        groundspeed_mps: 7.4,
        roll_deg: -12.4,
        pitch_deg: 5.2,
        gps_sats: 14,
        rssi_pct: 92,
        warning: Some("LOW BATT"),
    };

    let mut tx = [0u8; 512];
    let n = render_displayport_frame(&telem, &mut tx);
    assert!(n > 80 && n < 256, "unexpected OSD frame size: {n}");

    let (subcmds, count, starts, lens) = parse_msp_stream(&tx[..n]);
    assert!(count >= 7);
    assert_eq!(subcmds[0], DP_SUBCMD_CLEAR_SCREEN);
    assert_eq!(subcmds[count - 1], DP_SUBCMD_DRAW_SCREEN);

    // 检查各关键遥测字段均出现在 WRITE_STRING 帧中
    let mut saw_top = false;
    let mut saw_warning = false;
    let mut saw_bottom = false;
    let mut saw_att = false;
    for i in 1..count - 1 {
        assert_eq!(subcmds[i], DP_SUBCMD_WRITE_STRING);
        let payload = &tx[starts[i]..starts[i] + lens[i]];
        let row = payload[1];
        let attr = payload[3];
        let text = core::str::from_utf8(&payload[4..]).unwrap();
        if row == 0 && text.contains("LOITER") && text.contains("SAT14") && text.contains("92%") {
            saw_top = true;
        }
        if text.contains("LOW BATT") && attr == DP_ATTR_BLINK {
            saw_warning = true;
        }
        if text.contains("22.8V")
            && text.contains("14.3A")
            && text.contains("H35.6M")
            && text.contains("S7.4")
        {
            saw_bottom = true;
        }
        if text.contains("P+5") && text.contains("R-12") {
            saw_att = true;
        }
    }
    assert!(saw_top, "missing top status bar");
    assert!(saw_warning, "missing blinking warning banner");
    assert!(saw_bottom, "missing bottom telemetry bar");
    assert!(saw_att, "missing pitch/roll indicator");
}

#[test]
fn render_handles_disarmed_nan_and_small_buffer_without_panic() {
    let telem = OsdTelemetry {
        armed: false,
        mode_name: "STABILIZE",
        voltage_v: f32::NAN,
        current_a: -1.0,
        alt_m: f32::INFINITY,
        groundspeed_mps: f32::NEG_INFINITY,
        roll_deg: f32::NAN,
        pitch_deg: 25.0,
        gps_sats: 0,
        rssi_pct: 150,
        warning: None,
    };

    let mut tx = [0u8; 320];
    let n = render_displayport_frame(&telem, &mut tx);
    let (subcmds, count, starts, lens) = parse_msp_stream(&tx[..n]);
    assert_eq!(subcmds[0], DP_SUBCMD_CLEAR_SCREEN);
    assert_eq!(subcmds[count - 1], DP_SUBCMD_DRAW_SCREEN);
    let mut saw_disarmed = false;
    for i in 1..count - 1 {
        let text = core::str::from_utf8(&tx[starts[i] + 4..starts[i] + lens[i]]).unwrap();
        if text == "DISARMED" {
            saw_disarmed = true;
        }
    }
    assert!(saw_disarmed);

    // 极小缓冲区安全截断且所有已写入帧均保持完整与合法 CRC
    let mut tiny = [0u8; 50];
    let n_tiny = render_displayport_frame(&telem, &mut tiny);
    assert!(n_tiny <= tiny.len());
    let (_, tiny_cnt, _, _) = parse_msp_stream(&tiny[..n_tiny]);
    assert!(tiny_cnt >= 1);
}
