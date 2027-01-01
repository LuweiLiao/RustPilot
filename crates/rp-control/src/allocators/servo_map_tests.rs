//! 单一职责：`SERVOn_FUNCTION` 输出路由测试。

use super::*;
use rp_params::CoreParams;

#[test]
fn servo_function_ids_round_trip() {
    for id in 0u16..=200 {
        let f = ServoFunction::from_id(id);
        assert_eq!(f.id(), id, "round trip failed for {id} -> {f:?}");
    }
    assert_eq!(ServoFunction::from_id(33), ServoFunction::Motor(1));
    assert_eq!(ServoFunction::from_id(40), ServoFunction::Motor(8));
    assert_eq!(ServoFunction::from_id(82), ServoFunction::Motor(9));
    assert_eq!(ServoFunction::from_id(85), ServoFunction::Motor(12));
    assert_eq!(ServoFunction::from_id(51), ServoFunction::RcIn(1));
    assert_eq!(ServoFunction::from_id(66), ServoFunction::RcIn(16));
    assert_eq!(ServoFunction::from_id(41), ServoFunction::TiltMotorRear);
    assert_eq!(ServoFunction::from_id(99), ServoFunction::Custom(99));
}

#[test]
fn servo_map_routes_motors_reversed_trim_passthrough_and_disarmed_safety() {
    let mut p = CoreParams::default();
    // SERVO1..4 = Motor1..4（默认），SERVO5 = 反向副翼，SERVO6 = 升降舵（非对称 trim），
    // SERVO7 = RC 透传，SERVO8 = RCIN3
    p.servo_func[4] = 4;
    p.servo_rev[4] = 1;
    p.servo_func[5] = 19;
    p.servo_min[5] = 1000;
    p.servo_trim[5] = 1400;
    p.servo_max[5] = 2000;
    p.servo_func[6] = 1;
    p.servo_func[7] = 53;
    let map = ServoFunctionMap::from_core_params(&p);
    assert_eq!(map.channels[0].function, ServoFunction::Motor(1));
    assert_eq!(map.channel_of(ServoFunction::Motor(4)), Some(3));

    let mut act = [0.0f32; 16];
    act[..4].copy_from_slice(&[0.0, 0.25, 0.5, 1.0]);
    act[4] = 0.5;
    act[5] = -0.5;
    let mut rc = [0u16; 16];
    rc[2] = 1234;
    rc[6] = 1777;

    let pwm = map.map_to_pwm(&act, &rc, true);
    assert_eq!(&pwm[..4], &[1100, 1300, 1500, 1900]);
    // 反向副翼 +0.5 -> trim 向 min 走一半：1500 - 200
    assert_eq!(pwm[4], 1300);
    // 升降舵 -0.5 -> 1400 向 1000 走一半
    assert_eq!(pwm[5], 1200);
    assert_eq!(pwm[6], 1777);
    assert_eq!(pwm[7], 1234);
    assert!(pwm[8..].iter().all(|&v| v == 0));

    // 中立点：双极性 0 精确落在 trim
    let mut neutral = act;
    neutral[4] = 0.0;
    neutral[5] = 0.0;
    let pwm = map.map_to_pwm(&neutral, &rc, true);
    assert_eq!(pwm[4], 1500);
    assert_eq!(pwm[5], 1400);

    // 上锁：电机 = min，舵面 = trim，透传保持，禁用通道无脉冲
    let pwm = map.map_to_pwm(&act, &rc, false);
    assert_eq!(&pwm[..4], &[1100; 4]);
    assert_eq!(pwm[4], 1500);
    assert_eq!(pwm[5], 1400);
    assert_eq!(pwm[6], 1777);
    assert_eq!(pwm[8], 0);
}

#[test]
fn servo_map_motor_index_reorders_and_clamps_inputs() {
    let mut map = ServoFunctionMap::default();
    // 把 Motor3 接到 SERVO10，反向推进电机取反
    map.channels[9] = ServoChannelConfig::new(ServoFunction::Motor(3), 1000, 1500, 2000, true);
    map.channels[10] = ServoChannelConfig::new(ServoFunction::Throttle, 2000, 1000, 1000, false);
    let mut act = [0.0f32; 16];
    act[2] = 0.2;
    act[10] = f32::NAN;
    let rc = [0u16; 16];
    let pwm = map.map_to_pwm(&act, &rc, true);
    assert_eq!(pwm[2], 1260);
    assert_eq!(pwm[9], 1800);
    // min/max 颠倒时自动规整，NaN 视为 0
    assert_eq!(map.channels[10].min_us, 1000);
    assert_eq!(pwm[10], 1000);
    // 超范围输入被夹紧
    act[0] = 3.0;
    assert_eq!(map.map_to_pwm(&act, &rc, true)[0], 1900);
    // 无 RC 信号时透传输出 trim
    map.channels[11] = ServoChannelConfig::new(ServoFunction::RcIn(5), 1100, 1520, 1900, false);
    assert_eq!(map.map_to_pwm(&act, &rc, true)[11], 1520);
}
