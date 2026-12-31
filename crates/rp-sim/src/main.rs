#![forbid(unsafe_code)]

//! RustPilot ArduPilot 同款软件在环仿真（SITL）与独立 6-DOF 物理服务 CLI。
//!
//! 典型用法：
//! 1. **ArduPilot 同款实时 SITL（默认 TCP `5760`，Mission Planner 直接选 TCP → 127.0.0.1:5760）**：
//!    `rustpilot-sitl --tcp 0.0.0.0:5760 --udp 0.0.0.0:14550`
//! 2. **对接 Gazebo (`ardupilot_gazebo`) / Simulink / 外部 JSON 物理引擎（UDP `9002`）**：
//!    `rustpilot-sitl --tcp 0.0.0.0:5760 --model json:127.0.0.1:9002`
//! 3. **启动独立 ArduPilot JSON 6-DOF 物理服务（同时服务原生 SITL 与 Renode STM32H743 联合仿真）**：
//!    `rustpilot-sitl --physics-server 127.0.0.1:9002`
//! 4. **CI 离线千倍速确定性回归与 DataFlash `.bin` 导出**：
//!    `rustpilot-sitl --steps 2000 --speedup 0 --log flight.bin`

use std::env;
use std::fs::File;
use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use rp_sim::ardu_sitl::{ArduSitl, MavStreamParser, PhysicsBackend, SitlHome};
use rp_sim::fixed_wing::FixedWingLandingJointSim;
use rp_sim::json_backend::{JsonPhysicsClient, StandalonePhysicsServer};
use rp_sim::RigidBodyPlant;

struct TcpGcsClient {
    stream: TcpStream,
    peer: SocketAddr,
    parser: MavStreamParser,
}

fn parse_frame_class(name: &str) -> u8 {
    match name.to_ascii_lowercase().as_str() {
        "quad" | "quadx" | "copter" => 1,
        "hexa" | "hexax" => 2,
        "octa" | "octax" => 3,
        "heli" => 6,
        "tri" | "tricopter" => 7,
        "plane" | "fixedwing" => 10,
        "tiltrotor" | "vtol" => 21,
        "quadplane" => 22,
        "rover" => 30,
        "boat" => 31,
        "sub" => 40,
        other => other.parse::<u8>().unwrap_or(1),
    }
}

fn print_help() {
    println!(
        "RustPilot ArduPilot-Parity SITL (v1.0.0 Euler-Free SO3/SE3)\n\
         \n\
         MODES:\n\
         \x20 --tcp <HOST:PORT>            Bind Mission Planner TCP MAVLink port (default: 0.0.0.0:5760 when interactive)\n\
         \x20 --udp <HOST:PORT>            Also bind MAVLink UDP port (e.g. 0.0.0.0:14550)\n\
         \x20 --model internal|json:H:P    Physics backend: internal 6-DOF or ArduPilot JSON UDP (e.g. json:127.0.0.1:9002)\n\
         \x20 --physics-server <HOST:PORT> Run standalone ArduPilot JSON 6-DOF physics server (for SITL & Renode STM32H743)\n\
         \x20 --frame <NAME|ID>            quad(1), hexa(2), octa(3), tri(7), plane(10), vtol(21), quadplane(22), rover(30)\n\
         \x20 --home <LAT,LON,ALT,HDG>     Home origin (default: 31.2304,121.4737,10.0,0.0)\n\
         \x20 --speedup <F64>              Simulation speedup (1.0=realtime, 0=max lockstep speed)\n\
         \x20 --steps <N>                  Run finite number of 500Hz steps and exit\n\
         \x20 --log <PATH.bin>             Write ArduPilot DataFlash .bin log on exit\n\
         \x20 --auto-arm                   Automatically arm on start (useful for headless CI regression)\n\
         \x20 --scenario fixedwing-land    Run fixed-wing automatic landing joint simulation and exit\n\
         \x20 --realtime                   Alias for --speedup 1.0\n\
         \x20 --tri                        Alias for --frame tri"
    );
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut physics_server_bind: Option<String> = None;
    let mut tcp_bind: Option<String> = None;
    let mut udp_bind: Option<String> = None;
    let mut model_spec = String::from("internal");
    let mut frame_class: u8 = 1;
    let mut home = SitlHome::default();
    let mut speedup: Option<f64> = None;
    let mut steps: Option<usize> = None;
    let mut log_path: Option<String> = None;
    let mut auto_arm = false;
    let mut scenario: Option<String> = None;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                print_help();
                return;
            }
            "--physics-server" if i + 1 < args.len() => {
                physics_server_bind = Some(args[i + 1].clone());
                i += 2;
            }
            "--tcp" if i + 1 < args.len() => {
                tcp_bind = Some(args[i + 1].clone());
                i += 2;
            }
            "--udp" if i + 1 < args.len() => {
                udp_bind = Some(args[i + 1].clone());
                i += 2;
            }
            "--model" if i + 1 < args.len() => {
                model_spec = args[i + 1].clone();
                i += 2;
            }
            "--frame" if i + 1 < args.len() => {
                frame_class = parse_frame_class(&args[i + 1]);
                i += 2;
            }
            "--home" if i + 1 < args.len() => {
                home = SitlHome::parse(&args[i + 1]).expect("invalid --home LAT,LON,ALT,HDG");
                i += 2;
            }
            "--speedup" if i + 1 < args.len() => {
                speedup = Some(args[i + 1].parse().expect("invalid --speedup"));
                i += 2;
            }
            "--steps" if i + 1 < args.len() => {
                steps = Some(args[i + 1].parse().expect("invalid --steps"));
                i += 2;
            }
            "--log" if i + 1 < args.len() => {
                log_path = Some(args[i + 1].clone());
                i += 2;
            }
            "--realtime" => {
                speedup = Some(1.0);
                i += 1;
            }
            "--tri" => {
                frame_class = 7;
                i += 1;
            }
            "--auto-arm" => {
                auto_arm = true;
                i += 1;
            }
            "--scenario" if i + 1 < args.len() => {
                scenario = Some(args[i + 1].clone());
                i += 2;
            }
            _ => {
                i += 1;
            }
        }
    }

    if scenario.as_deref() == Some("fixedwing-land") {
        let mut sim = FixedWingLandingJointSim::new();
        let completed = sim.run_until_complete(45.0);
        let last = sim.last_trace;
        println!(
            "[RustPilot FixedWing JointSim] completed={} phase={:?} t={:.2}s touchdown={} x={:.2}m alt={:.2}m airspeed={:.2}m/s flare={:.2}",
            completed,
            last.phase,
            last.time_s,
            sim.touchdown,
            last.position_n_m,
            last.altitude_m,
            last.airspeed_mps,
            last.flare_progress,
        );
        std::process::exit(if completed { 0 } else { 2 });
    }

    // 模式 A：独立 ArduPilot JSON 6-DOF 物理引擎服务端（UDP 9002）
    if let Some(bind_addr) = physics_server_bind {
        let mut server = StandalonePhysicsServer::bind(&bind_addr)
            .expect("failed to bind ArduPilot JSON physics UDP server");
        let actual = server.local_addr().unwrap();
        println!(
            "[RustPilot Physics Server] Listening on udp://{actual} (ArduPilot SIM_JSON magic=18458, ready for SITL & Renode STM32H743)"
        );
        let stop = Arc::new(AtomicBool::new(false));
        server
            .run_until(stop, true)
            .expect("physics server loop error");
        return;
    }

    // 若用户未显式给 `--steps` 且未指定 `--tcp`/`--udp`，默认按 ArduPilot SITL 惯例开启 TCP 5760 实时模式
    if steps.is_none() && tcp_bind.is_none() && udp_bind.is_none() {
        tcp_bind = Some(String::from("0.0.0.0:5760"));
    }
    let interactive = tcp_bind.is_some() || udp_bind.is_some();
    let eff_speedup = speedup.unwrap_or(if interactive && steps.is_none() {
        1.0
    } else {
        0.0
    });
    let total_steps = steps.unwrap_or(if interactive { usize::MAX } else { 2000 });

    let backend = if let Some(remote) = model_spec.strip_prefix("json:") {
        let client = JsonPhysicsClient::connect(remote)
            .expect("failed to connect to external ArduPilot JSON physics server");
        println!(
            "[RustPilot SITL] External ArduPilot JSON physics backend -> udp://{}",
            client.remote_addr()
        );
        PhysicsBackend::ExternalJson(Box::new(client))
    } else {
        PhysicsBackend::Internal(RigidBodyPlant::on_ground_level())
    };

    let mut sitl = ArduSitl::new(frame_class, home, backend);
    if auto_arm {
        let _ = sitl.try_arm(true);
    }

    let tcp_listener = tcp_bind.as_ref().map(|addr| {
        let l = TcpListener::bind(addr).expect("failed to bind MAVLink TCP listener");
        l.set_nonblocking(true)
            .expect("failed to set TCP listener nonblocking");
        println!(
            "[RustPilot SITL] MAVLink v2 TCP listening on {addr} (Mission Planner: TCP -> 127.0.0.1:5760)"
        );
        l
    });
    let udp_sock = udp_bind.as_ref().map(|addr| {
        let s = UdpSocket::bind(addr).expect("failed to bind MAVLink UDP socket");
        s.set_nonblocking(true)
            .expect("failed to set UDP socket nonblocking");
        println!("[RustPilot SITL] MAVLink v2 UDP listening on {addr}");
        s
    });

    println!(
        "[RustPilot SITL] Ready: vehicle={:?} frame={} home=({:.5},{:.5},{:.1}m) backend={} speedup={}x",
        sitl.vehicle,
        frame_class,
        home.lat_deg,
        home.lon_deg,
        home.alt_m,
        sitl.backend.name(),
        eff_speedup
    );

    let mut tcp_clients: Vec<TcpGcsClient> = Vec::new();
    let mut udp_peer: Option<SocketAddr> = None;
    let mut udp_parser = MavStreamParser::new();
    let mut rx_buf = [0u8; 2048];
    let start_wall = Instant::now();

    for _step in 0..total_steps {
        // 1. 接收新 TCP 地面站连接（支持 Mission Planner / QGC / 脚本多客户端与断线重连）
        if let Some(ref listener) = tcp_listener {
            loop {
                match listener.accept() {
                    Ok((stream, peer)) => {
                        let _ = stream.set_nodelay(true);
                        let _ = stream.set_nonblocking(true);
                        println!("[RustPilot SITL] GCS connected via TCP: {peer}");
                        tcp_clients.push(TcpGcsClient {
                            stream,
                            peer,
                            parser: MavStreamParser::new(),
                        });
                        sitl.on_gcs_connected();
                    }
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(_) => break,
                }
            }
        }

        // 2. 非阻塞读取所有 TCP 客户端入站 MAVLink v1/v2 帧
        let mut inbound_frames: Vec<Vec<u8>> = Vec::new();
        let mut idx = 0;
        while idx < tcp_clients.len() {
            let mut disconnected = false;
            loop {
                match tcp_clients[idx].stream.read(&mut rx_buf) {
                    Ok(0) => {
                        disconnected = true;
                        break;
                    }
                    Ok(n) => {
                        inbound_frames.extend(tcp_clients[idx].parser.push_bytes(&rx_buf[..n]));
                    }
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(_) => {
                        disconnected = true;
                        break;
                    }
                }
            }
            if disconnected {
                let peer = tcp_clients[idx].peer;
                println!("[RustPilot SITL] GCS disconnected: {peer}");
                tcp_clients.swap_remove(idx);
            } else {
                idx += 1;
            }
        }

        // 3. 非阻塞读取 UDP 地面站入站帧
        if let Some(ref sock) = udp_sock {
            while let Ok((n, src)) = sock.recv_from(&mut rx_buf) {
                udp_peer = Some(src);
                inbound_frames.extend(udp_parser.push_bytes(&rx_buf[..n]));
            }
        }

        for frame in inbound_frames {
            sitl.handle_inbound_frame(&frame);
        }

        // 4. 推进 500 Hz 飞控 + 物理引擎闭环
        if let Err(e) = sitl.step_once() {
            eprintln!("[RustPilot SITL] step error: {e}");
            break;
        }

        // 5. 广播全部出站遥测与应答帧至已连 TCP 客户端与 UDP Peer
        let frames = sitl.drain_outbound();
        if !frames.is_empty() {
            if !tcp_clients.is_empty() {
                let mut i_cli = 0;
                while i_cli < tcp_clients.len() {
                    let mut dead = false;
                    for f in &frames {
                        match tcp_clients[i_cli].stream.write_all(f) {
                            Ok(()) => {}
                            Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                            Err(_) => {
                                dead = true;
                                break;
                            }
                        }
                    }
                    if dead {
                        let peer = tcp_clients[i_cli].peer;
                        println!("[RustPilot SITL] GCS dropped: {peer}");
                        tcp_clients.swap_remove(i_cli);
                    } else {
                        i_cli += 1;
                    }
                }
            }
            if let (Some(ref sock), Some(dst)) = (&udp_sock, udp_peer) {
                for f in &frames {
                    let _ = sock.send_to(f, dst);
                }
            }
        }

        // 6. 精确仿真倍速节拍控制（speedup > 0）
        if eff_speedup > 0.0 {
            let target_wall_us = ((sitl.sim_time_us as f64) / eff_speedup) as u64;
            let expected = Duration::from_micros(target_wall_us);
            if let Some(rem) = expected.checked_sub(start_wall.elapsed()) {
                if rem >= Duration::from_millis(1) {
                    thread::sleep(rem);
                }
            }
        }
    }

    let elapsed = start_wall.elapsed();
    let final_rpy = sitl.bus.state.att_b2n.to_euler();
    let sim_s = (sitl.sim_time_us as f64) * 1e-6;
    let wall_s = elapsed.as_secs_f64().max(1e-9);

    if let Some(path) = log_path {
        let mut f = File::create(&path).expect("failed to create DataFlash .bin log");
        f.write_all(sitl.blackbox.ram_bytes())
            .expect("failed to write .bin log");
        println!(
            "[RustPilot SITL] Wrote ArduPilot DataFlash log: {} ({} bytes)",
            path,
            sitl.blackbox.ram_used_bytes()
        );
    }

    println!(
        "[RustPilot SITL] Done: vehicle={:?}, sim={:.2}s in {:.3}ms ({:.0}x realtime), alt={:.2}m, rpy=({:.2},{:.2},{:.2})deg, pwm={:?}",
        sitl.vehicle,
        sim_s,
        wall_s * 1000.0,
        sim_s / wall_s,
        sitl.altitude_rel_m(),
        final_rpy.roll.to_degrees(),
        final_rpy.pitch.to_degrees(),
        final_rpy.yaw.to_degrees(),
        &sitl.bus.actuators.pwm_us[0..4]
    );
}
