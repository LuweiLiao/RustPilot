#![forbid(unsafe_code)]

use std::env;
use std::fs::File;
use std::io::Write;
use std::net::{SocketAddr, UdpSocket};
use std::thread;
use std::time::{Duration, Instant};

use rp_ap_compat::{
    decode_mavlink_v2_command, encode_attitude, encode_heartbeat, encode_param_value,
    InboundMavCommand,
};
use rp_control::AttitudeRateSetpoint;
use rp_math::EulerRpy;
use rp_params::CoreParams;
use rp_sim::SitlSession;
use rp_vehicles::VehicleClass;

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut steps: usize = 2000;
    let mut log_path: Option<String> = None;
    let mut udp_bind: Option<String> = None;
    let mut realtime = false;
    let mut vehicle = VehicleClass::QuadCopter;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--steps" if i + 1 < args.len() => {
                steps = args[i + 1].parse().unwrap_or(2000);
                i += 2;
            }
            "--log" if i + 1 < args.len() => {
                log_path = Some(args[i + 1].clone());
                i += 2;
            }
            "--udp" if i + 1 < args.len() => {
                udp_bind = Some(args[i + 1].clone());
                i += 2;
            }
            "--realtime" => {
                realtime = true;
                i += 1;
            }
            "--tri" => {
                vehicle = VehicleClass::TiltTricopter;
                i += 1;
            }
            _ => {
                i += 1;
            }
        }
    }

    let mut sim = SitlSession::new(vehicle);
    assert!(sim.try_arm(), "SITL pre-arm failed unexpectedly");

    let target = AttitudeRateSetpoint {
        target_euler: EulerRpy {
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        },
        target_rate_ff: [0.0; 3],
        collective_thrust: 0.50,
        forward_thrust: 0.0,
        tilt_angle_rad: 0.0,
    };

    let sock = udp_bind.as_ref().map(|addr| {
        let s = UdpSocket::bind(addr).expect("failed to bind MAVLink UDP socket");
        s.set_nonblocking(true).expect("failed to set nonblocking");
        println!("[RustPilot SITL] MAVLink v2 UDP listening on {addr} (QGC / Mission Planner ready)");
        s
    });
    let mut peer: Option<SocketAddr> = None;
    let mut seq: u8 = 0;
    let mut rx_buf = [0u8; 512];
    let mut tx_buf = [0u8; 128];
    let mut log_bytes = Vec::with_capacity(128 * 1024);

    let start_wall = Instant::now();
    let total_steps = if realtime && sock.is_some() {
        usize::MAX
    } else {
        steps
    };

    for step in 0..total_steps {
        sim.step_once(&target, &mut log_bytes);

        if let Some(ref s) = sock {
            // 接收地面站命令（如 PARAM_REQUEST_LIST / PARAM_SET）
            while let Ok((n, src)) = s.recv_from(&mut rx_buf) {
                peer = Some(src);
                if let Some(cmd) = decode_mavlink_v2_command(&rx_buf[..n]) {
                    match cmd {
                        InboundMavCommand::ParamRequestList => {
                            for idx in 0..CoreParams::param_count() {
                                if let Some(len) = encode_param_value(
                                    1,
                                    1,
                                    seq,
                                    &sim.params,
                                    idx,
                                    &mut tx_buf,
                                ) {
                                    seq = seq.wrapping_add(1);
                                    let _ = s.send_to(&tx_buf[..len], src);
                                }
                            }
                        }
                        InboundMavCommand::ParamSet {
                            name_buf,
                            name_len,
                            value,
                        } => {
                            if let Ok(name) = core::str::from_utf8(&name_buf[..name_len]) {
                                if let Ok(idx) = sim.params.set_ap_by_name(name, value) {
                                    if let Some(len) = encode_param_value(
                                        1,
                                        1,
                                        seq,
                                        &sim.params,
                                        idx,
                                        &mut tx_buf,
                                    ) {
                                        seq = seq.wrapping_add(1);
                                        let _ = s.send_to(&tx_buf[..len], src);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // 1 Hz HEARTBEAT + 25 Hz ATTITUDE 广播给最近连接的地面站
            if let Some(dst) = peer {
                if step % 500 == 0 {
                    if let Some(len) = encode_heartbeat(
                        1,
                        1,
                        seq,
                        sim.vehicle,
                        sim.mode,
                        sim.is_armed(),
                        &mut tx_buf,
                    ) {
                        seq = seq.wrapping_add(1);
                        let _ = s.send_to(&tx_buf[..len], dst);
                    }
                }
                if step % 20 == 0 {
                    let e = sim.bus.state.att_b2n.to_euler();
                    let g = sim.bus.state.gyro_body;
                    if let Some(len) = encode_attitude(
                        1,
                        1,
                        seq,
                        (sim.sim_time_us / 1000) as u32,
                        e.roll,
                        e.pitch,
                        e.yaw,
                        g.x(),
                        g.y(),
                        g.z(),
                        &mut tx_buf,
                    ) {
                        seq = seq.wrapping_add(1);
                        let _ = s.send_to(&tx_buf[..len], dst);
                    }
                }
            }
        }

        if realtime {
            let expected = Duration::from_micros(sim.sim_time_us);
            if let Some(rem) = expected.checked_sub(start_wall.elapsed()) {
                thread::sleep(rem);
            }
        }
    }

    let elapsed = start_wall.elapsed();
    let final_rpy = sim.bus.state.att_b2n.to_euler();
    let sim_s = (sim.sim_time_us as f64) * 1e-6;
    let wall_s = elapsed.as_secs_f64().max(1e-9);

    if let Some(path) = log_path {
        let mut f = File::create(&path).expect("failed to create DataFlash .bin log");
        f.write_all(&log_bytes).expect("failed to write .bin log");
        println!(
            "[RustPilot SITL] Wrote ArduPilot DataFlash log: {} ({} bytes, dropped={})",
            path,
            log_bytes.len(),
            sim.logger.dropped_bytes()
        );
    }

    println!(
        "[RustPilot SITL] Done: vehicle={:?}, sim={:.2}s in {:.3}ms ({:.0}x realtime), final rpy=({:.3}, {:.3}, {:.3}) deg, pwm={:?}",
        sim.vehicle,
        sim_s,
        wall_s * 1000.0,
        sim_s / wall_s,
        final_rpy.roll.to_degrees(),
        final_rpy.pitch.to_degrees(),
        final_rpy.yaw.to_degrees(),
        &sim.bus.actuators.pwm_us[0..4]
    );
}
