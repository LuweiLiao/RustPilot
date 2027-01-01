use super::*;
#[test]
fn baud_shorthand_and_ids() {
    assert_eq!(SerialProtocol::baud_from_ap_param(57), 57600);
    assert_eq!(SerialProtocol::baud_from_ap_param(420000), 420000);
    for p in [
        SerialProtocol::None,
        SerialProtocol::Mavlink1,
        SerialProtocol::Mavlink2,
        SerialProtocol::Gps,
        SerialProtocol::RcIn,
        SerialProtocol::MspDisplayPort,
    ] {
        assert_eq!(SerialProtocol::from_ap_value(p.to_ap_value()), Some(p));
    }
}
#[test]
fn armed_reconfig_and_disarmed_apply() {
    let mut m = SerialPortManager::<3>::new();
    m.stage_config(0, SerialProtocol::Mavlink2, 115).unwrap();
    assert_eq!(m.apply_if_disarmed(true), Err(SerialMgrError::Armed));
    assert_eq!(m.apply_if_disarmed(false), Ok(1));
    assert_eq!(m.active(0).unwrap().baud, 115200);
    assert_eq!(m.find_by_protocol(SerialProtocol::Mavlink2, 0), Some(0));
}
#[test]
fn lookup_instances() {
    let mut m = SerialPortManager::<4>::new();
    for (i, p) in [
        SerialProtocol::Gps,
        SerialProtocol::Mavlink2,
        SerialProtocol::Gps,
        SerialProtocol::MspDisplayPort,
    ]
    .into_iter()
    .enumerate()
    {
        m.stage_config(i, p, 57).unwrap();
    }
    m.apply_if_disarmed(false).unwrap();
    assert_eq!(m.find_by_protocol(SerialProtocol::Gps, 1), Some(2));
    assert_eq!(
        m.find_by_protocol(SerialProtocol::MspDisplayPort, 0),
        Some(3)
    );
}
