//! DroneCAN 单元测试（节点接收解码测试见子模块 `node_rx`）。

use super::*;

mod node_rx;

#[test]
fn can_id_roundtrip_message_and_service() {
    let msg = CanId::message(12, DTID_GNSS_FIX2, 42);
    let raw_msg = msg.encode();
    assert_eq!(CanId::decode(raw_msg), msg);
    assert_eq!((raw_msg >> 29), 0);

    let srv = CanId::service(7, 1, true, 125, 10);
    let raw_srv = srv.encode();
    assert_eq!(CanId::decode(raw_srv), srv);
    assert!(CanId::decode(raw_srv).service_not_msg);
    assert!(CanId::decode(raw_srv).request_not_response);
}

#[test]
fn crc16_ccitt_false_matches_standard_vector() {
    assert_eq!(crc16_ccitt_false_update(0xFFFF, b"123456789"), 0x29B1);
}

#[test]
fn f16_f32_conversion_handles_normal_subnormal_and_specials() {
    for &v in &[
        0.0f32,
        -0.0,
        1.0,
        -2.0,
        0.5,
        0.45,
        22.25,
        65504.0,
        -0.000_061_035_156,
    ] {
        let h = f32_to_f16(v);
        let back = f16_to_f32(h);
        let tol = (v.abs() * 1e-3).max(1e-6);
        assert!((back - v).abs() <= tol, "v={v}, h=0x{h:04X}, back={back}");
    }
    // 精确次正规数 2^-24 = 0x0001
    assert!((f16_to_f32(0x0001) - 5.960_464_5e-8).abs() < 1e-12);
    assert_eq!(f32_to_f16(f32::INFINITY), 0x7C00);
    assert_eq!(f32_to_f16(f32::NEG_INFINITY), 0xFC00);
    assert!(f16_to_f32(0x7C00).is_infinite());
    assert!(f16_to_f32(0x7E00).is_nan());
    assert!(f16_to_f32(f32_to_f16(f32::NAN)).is_nan());
}

#[test]
fn transfer_single_and_multiframe_roundtrip_and_crc_check() {
    let mut enc = TransferEncoder::new();
    let mut rx = TransferReassembler::<64>::new();
    let id = CanId::message(8, DTID_ESC_RAW_COMMAND, 10);

    // 1) 单帧（5 字节）
    let mut frames = [CanFrame::default(); 8];
    let n1 = enc
        .encode(
            id,
            SIG_ESC_RAW_COMMAND,
            &[1, 2, 3, 4, 5],
            TimestampUs(100),
            &mut frames,
        )
        .unwrap();
    assert_eq!(n1, 1);
    let out1 = rx.feed_frame(&frames[0], SIG_ESC_RAW_COMMAND).unwrap();
    assert_eq!(out1, &[1, 2, 3, 4, 5]);

    // 2) 多帧（19 字节 -> (19+2)/7 = 3 帧）
    let payload: [u8; 19] = [
        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
    ];
    let n2 = enc
        .encode(
            id,
            SIG_ESC_RAW_COMMAND,
            &payload,
            TimestampUs(200),
            &mut frames,
        )
        .unwrap();
    assert_eq!(n2, 3);
    assert!(rx.feed_frame(&frames[0], SIG_ESC_RAW_COMMAND).is_none());
    assert!(rx.feed_frame(&frames[1], SIG_ESC_RAW_COMMAND).is_none());
    let out2 = rx.feed_frame(&frames[2], SIG_ESC_RAW_COMMAND).unwrap();
    assert_eq!(out2, &payload);

    // 3) CRC 破坏必须拒收
    frames[1].data[2] ^= 0x80;
    assert!(rx.feed_frame(&frames[0], SIG_ESC_RAW_COMMAND).is_none());
    assert!(rx.feed_frame(&frames[1], SIG_ESC_RAW_COMMAND).is_none());
    assert!(rx.feed_frame(&frames[2], SIG_ESC_RAW_COMMAND).is_none());
    assert_eq!(rx.crc_errors(), 1);

    // 4) Toggle 位跳变错误必须拒收
    frames[1].data[2] ^= 0x80; // 恢复数据
    frames[1].data[(frames[1].len - 1) as usize] ^= 0x20; // 破坏 TOGGLE
    assert!(rx.feed_frame(&frames[0], SIG_ESC_RAW_COMMAND).is_none());
    assert!(rx.feed_frame(&frames[1], SIG_ESC_RAW_COMMAND).is_none());
    assert!(rx.feed_frame(&frames[2], SIG_ESC_RAW_COMMAND).is_none());
    assert_eq!(rx.toggle_errors(), 1);
}

#[test]
fn dronecan_node_emits_nodestatus_and_esc_raw_command() {
    let mut node = DroneCanNode::new(11);
    node.set_health(NodeHealth::Ok);
    node.set_mode(NodeMode::Operational);
    node.set_vendor_status(0x1234);

    // 首次调用即发射 t=0 的 NodeStatus
    let f0 = node
        .next_tx_frame(TimestampUs(5_000_000))
        .expect("status frame 0");
    assert_eq!(CanId::decode(f0.id).data_type_id, DTID_NODE_STATUS);
    assert_eq!(f0.len, 8); // 7 bytes payload + 1 tail byte
    let st0 = NodeStatus::decode(&f0.data[..7]).unwrap();
    assert_eq!(st0.uptime_sec, 0);
    assert_eq!(st0.health, NodeHealth::Ok);
    assert_eq!(st0.mode, NodeMode::Operational);
    assert_eq!(st0.vendor_specific_status_code, 0x1234);

    // 未满 1 秒不再重复发射 NodeStatus
    assert!(node.next_tx_frame(TimestampUs(5_999_999)).is_none());

    // 满 1 秒发射 uptime=1 的 NodeStatus
    let f1 = node
        .next_tx_frame(TimestampUs(6_000_000))
        .expect("status frame 1");
    let st1 = NodeStatus::decode(&f1.data[..7]).unwrap();
    assert_eq!(st1.uptime_sec, 1);

    // 发送 8 路 ESC RawCommand（14 字节 -> 多帧传输）
    let cmds: [i16; 8] = [0, 1000, 4096, 8191, -1, -2048, -8192, 2500];
    let queued = node.queue_esc_raw_command(&cmds, TimestampUs(6_100_000));
    assert_eq!(queued, 3); // (14+2)/7 = 3 帧

    let mut rx = TransferReassembler::<32>::new();
    let mut decoded_payload = [0u8; 14];
    let mut got_len = 0;
    while let Some(f) = node.next_tx_frame(TimestampUs(6_100_000)) {
        if let Some(p) = rx.feed_frame(&f, SIG_ESC_RAW_COMMAND) {
            decoded_payload[..p.len()].copy_from_slice(p);
            got_len = p.len();
        }
    }
    assert_eq!(got_len, 14);
    let (back, cnt) = decode_esc_raw_command(&decoded_payload[..got_len]);
    assert_eq!(cnt, 8);
    assert_eq!(back, cmds);
}
