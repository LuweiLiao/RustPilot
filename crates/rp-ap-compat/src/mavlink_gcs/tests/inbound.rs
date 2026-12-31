//! 统一入站分发器的往返测试。

use super::super::{
    decode_gcs_mavlink_v2, decode_mission_ack, decode_mission_current, decode_mission_item_int,
    encode_mission_ack, encode_mission_clear_all, encode_mission_count, encode_mission_current,
    encode_mission_item_int, encode_mission_request_int, encode_mission_request_list,
    encode_param_request_read, encode_set_mode, GcsInboundFrame, MissionAck, MissionClearAll,
    MissionCount, MissionItemInt, MissionRequestInt, MissionRequestList, SetMode,
    CRC_EXTRA_MISSION_ACK, CRC_EXTRA_MISSION_CLEAR_ALL, CRC_EXTRA_MISSION_COUNT,
    CRC_EXTRA_MISSION_CURRENT, CRC_EXTRA_MISSION_ITEM_INT, CRC_EXTRA_MISSION_REQUEST_INT,
    CRC_EXTRA_MISSION_REQUEST_LIST, CRC_EXTRA_PARAM_REQUEST_READ, CRC_EXTRA_SET_MODE,
    MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_ALL, MAV_MISSION_TYPE_FENCE, MAV_MISSION_TYPE_MISSION,
    MAV_MISSION_TYPE_RALLY, MSG_ID_MISSION_ACK, MSG_ID_MISSION_CLEAR_ALL, MSG_ID_MISSION_COUNT,
    MSG_ID_MISSION_CURRENT, MSG_ID_MISSION_ITEM_INT, MSG_ID_MISSION_REQUEST_INT,
    MSG_ID_MISSION_REQUEST_LIST, MSG_ID_PARAM_REQUEST_READ, MSG_ID_SET_MODE,
};
use super::assert_valid_frame;
use crate::mavlink_ext::{
    encode_command_long, encode_file_transfer_protocol, FileTransferProtocol,
    MAV_CMD_COMPONENT_ARM_DISARM,
};
use crate::{encode_mavlink_v2, CRC_EXTRA_PARAM_REQUEST_LIST, MSG_ID_PARAM_REQUEST_LIST};

#[test]
fn gcs_inbound_decoder_roundtrips_all_new_and_legacy_messages() {
    let mut buf = [0u8; 280];

    // 1. SET_MODE (11)
    let n = encode_set_mode(255, 190, 1, 1, 0x01, 5, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_SET_MODE, CRC_EXTRA_SET_MODE);
    assert_eq!(buf[1], 6);
    assert_eq!(
        decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
        GcsInboundFrame::SetMode(SetMode {
            src_sys_id: 255,
            src_comp_id: 190,
            custom_mode: 5,
            target_system: 1,
            base_mode: 0x01,
        })
    );

    // 2. PARAM_REQUEST_READ (20) by name (with MAVLink v2 zero trimming)
    let n = encode_param_request_read(255, 190, 2, 1, 1, -1, "ATC_RAT_RLL_P", &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_PARAM_REQUEST_READ,
        CRC_EXTRA_PARAM_REQUEST_READ,
    );
    match decode_gcs_mavlink_v2(&buf[..n]).unwrap() {
        GcsInboundFrame::ParamRequestRead(r) => {
            assert_eq!(r.src_sys_id, 255);
            assert_eq!(r.param_index, -1);
            assert_eq!(r.target_system, 1);
            assert_eq!(r.target_component, 1);
            assert_eq!(r.param_id_str(), Some("ATC_RAT_RLL_P"));
        }
        other => panic!("unexpected: {other:?}"),
    }

    // 2b. PARAM_REQUEST_READ (20) by index (trailing param_id zeros trimmed to 4B)
    let n = encode_param_request_read(255, 190, 22, 1, 1, 7, "", &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_PARAM_REQUEST_READ,
        CRC_EXTRA_PARAM_REQUEST_READ,
    );
    assert_eq!(buf[1], 4);
    match decode_gcs_mavlink_v2(&buf[..n]).unwrap() {
        GcsInboundFrame::ParamRequestRead(r) => {
            assert_eq!(r.param_index, 7);
            assert_eq!(r.param_id_bytes(), b"");
        }
        other => panic!("unexpected: {other:?}"),
    }

    // 3. MISSION_REQUEST_LIST (43)
    let n =
        encode_mission_request_list(255, 190, 3, 1, 1, MAV_MISSION_TYPE_MISSION, &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_MISSION_REQUEST_LIST,
        CRC_EXTRA_MISSION_REQUEST_LIST,
    );
    assert_eq!(buf[1], 2); // mission_type=0 trimmed
    assert_eq!(
        decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
        GcsInboundFrame::MissionRequestList(MissionRequestList {
            src_sys_id: 255,
            src_comp_id: 190,
            target_system: 1,
            target_component: 1,
            mission_type: MAV_MISSION_TYPE_MISSION,
        })
    );

    // 4. MISSION_COUNT (44)
    let n = encode_mission_count(255, 190, 4, 8, 1, 1, MAV_MISSION_TYPE_FENCE, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_MISSION_COUNT, CRC_EXTRA_MISSION_COUNT);
    assert_eq!(buf[1], 5);
    assert_eq!(
        decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
        GcsInboundFrame::MissionCount(MissionCount {
            src_sys_id: 255,
            src_comp_id: 190,
            count: 8,
            target_system: 1,
            target_component: 1,
            mission_type: MAV_MISSION_TYPE_FENCE,
        })
    );

    // 5. MISSION_REQUEST_INT (51)
    let n = encode_mission_request_int(255, 190, 5, 3, 1, 1, MAV_MISSION_TYPE_MISSION, &mut buf)
        .unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_MISSION_REQUEST_INT,
        CRC_EXTRA_MISSION_REQUEST_INT,
    );
    assert_eq!(
        decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
        GcsInboundFrame::MissionRequestInt(MissionRequestInt {
            src_sys_id: 255,
            src_comp_id: 190,
            seq: 3,
            target_system: 1,
            target_component: 1,
            mission_type: MAV_MISSION_TYPE_MISSION,
        })
    );

    // 6. MISSION_ITEM_INT (73)
    let item = MissionItemInt {
        src_sys_id: 255,
        src_comp_id: 190,
        param1: 2.0,
        param2: 1.5,
        param3: 0.0,
        param4: 90.0,
        x: 312_304_160,
        y: 1_214_737_010,
        z: 25.0,
        seq: 2,
        command: 16, // MAV_CMD_NAV_WAYPOINT
        target_system: 1,
        target_component: 1,
        frame: 6, // MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        current: 0,
        autocontinue: 1,
        mission_type: MAV_MISSION_TYPE_MISSION,
    };
    let n = encode_mission_item_int(255, 190, 6, &item, &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_MISSION_ITEM_INT,
        CRC_EXTRA_MISSION_ITEM_INT,
    );
    assert_eq!(buf[1], 37); // mission_type=0 trimmed -> 37B base
    assert_eq!(
        decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
        GcsInboundFrame::MissionItemInt(item)
    );

    let item_fence = MissionItemInt {
        mission_type: MAV_MISSION_TYPE_FENCE,
        ..item
    };
    let n = encode_mission_item_int(255, 190, 7, &item_fence, &mut buf).unwrap();
    assert_eq!(buf[1], 38);
    assert_eq!(decode_mission_item_int(&buf[..n]).unwrap(), item_fence);

    // 7. MISSION_CLEAR_ALL (45)
    let n = encode_mission_clear_all(255, 190, 8, 1, 1, MAV_MISSION_TYPE_ALL, &mut buf).unwrap();
    assert_valid_frame(
        &buf[..n],
        MSG_ID_MISSION_CLEAR_ALL,
        CRC_EXTRA_MISSION_CLEAR_ALL,
    );
    assert_eq!(buf[1], 3);
    assert_eq!(
        decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
        GcsInboundFrame::MissionClearAll(MissionClearAll {
            src_sys_id: 255,
            src_comp_id: 190,
            target_system: 1,
            target_component: 1,
            mission_type: MAV_MISSION_TYPE_ALL,
        })
    );

    // 8. MISSION_ACK (47) & MISSION_CURRENT (42)
    let n = encode_mission_ack(
        1,
        1,
        9,
        255,
        190,
        MAV_MISSION_ACCEPTED,
        MAV_MISSION_TYPE_RALLY,
        &mut buf,
    )
    .unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_MISSION_ACK, CRC_EXTRA_MISSION_ACK);
    assert_eq!(buf[1], 4);
    assert_eq!(
        decode_mission_ack(&buf[..n]).unwrap(),
        MissionAck {
            target_system: 255,
            target_component: 190,
            ack_type: MAV_MISSION_ACCEPTED,
            mission_type: MAV_MISSION_TYPE_RALLY,
        }
    );

    let n = encode_mission_current(1, 1, 10, 4, &mut buf).unwrap();
    assert_valid_frame(&buf[..n], MSG_ID_MISSION_CURRENT, CRC_EXTRA_MISSION_CURRENT);
    assert_eq!(decode_mission_current(&buf[..n]).unwrap(), 4);

    // 9. 验证旧版 InboundMavFrame 消息通过 decode_gcs_mavlink_v2 正常透传
    let n = encode_mavlink_v2(
        255,
        190,
        11,
        MSG_ID_PARAM_REQUEST_LIST,
        CRC_EXTRA_PARAM_REQUEST_LIST,
        &[1, 1],
        &mut buf,
    )
    .unwrap();
    assert_eq!(
        decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
        GcsInboundFrame::ParamRequestList {
            src_sys_id: 255,
            src_comp_id: 190,
        }
    );

    let n = encode_command_long(
        255,
        190,
        12,
        1,
        1,
        MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        &mut buf,
    )
    .unwrap();
    assert!(matches!(
        decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
        GcsInboundFrame::CommandLong(_)
    ));

    let ftp = FileTransferProtocol {
        target_network: 0,
        target_system: 1,
        target_component: 1,
        payload: [0u8; 251],
    };
    let n = encode_file_transfer_protocol(255, 190, 13, &ftp, &mut buf).unwrap();
    assert!(matches!(
        decode_gcs_mavlink_v2(&buf[..n]).unwrap(),
        GcsInboundFrame::FileTransferProtocol { .. }
    ));

    // 10. 损坏的 CRC 必须被拒绝
    buf[n - 1] ^= 0x55;
    assert!(decode_gcs_mavlink_v2(&buf[..n]).is_none());
}
