#![forbid(unsafe_code)]

//! ArduPilot 标准 JSON SITL 物理后端协议（UDP `9002`，完全兼容 `ardupilot_gazebo` / Simulink / Renode 联合仿真）。
//!
//! ## 线缆协议规范（严格对齐 ArduPilot `libraries/SITL/SIM_JSON.h`）
//! 1. **飞控 → 物理引擎（40 字节小端二进制 `servo_packet_16`）**：
//!    - `magic: u16 = 18458`（`0x481A`，32 通道扩展为 `29569`）
//!    - `frame_rate: u16`（仿真步频 Hz，例如 `400` / `500`）
//!    - `frame_count: u32`（单调递增帧号；`<= 1` 时物理引擎自动复位状态，方便重连/重启）
//!    - `pwm: [u16; 16]`（16 路执行器脉宽，单位 μs，范围 `1000..=2000`）
//! 2. **物理引擎 → 飞控（换行分隔 JSON `fdm_state`）**：
//!    ```json
//!    {"timestamp":0.002000,"imu":{"gyro":[0.0,0.0,0.0],"accel_body":[0.0,0.0,-9.80665]},"position":[0.0,0.0,0.0],"attitude":[0.0,0.0,0.0],"velocity":[0.0,0.0,0.0]}
//!    ```
//!    坐标系严格遵循 ArduPilot 约定：
//!    - `imu.gyro`：机体 FRD 角速率（rad/s）
//!    - `imu.accel_body`：机体 FRD 比力加速度（m/s²，水平静置为 `[0, 0, -9.80665]`）
//!    - `position`：导航系 NED 位置（m，向下为正，`alt_m = -position[2]`）
//!    - `velocity`：导航系 NED 速度（m/s）
//!    - `attitude`：欧拉角 `[roll, pitch, yaw]`（rad）
//!
//! 本模块同时提供：
//! - [`JsonPhysicsClient`]：供 `rustpilot-sitl --model json:127.0.0.1:9002` 连接 Gazebo 或独立物理服务；
//! - [`StandalonePhysicsServer`]：零外部依赖 6-DOF 刚体物理服务（`rustpilot-sitl --physics-server 127.0.0.1:9002`），
//!   可同时服务原生 `rustpilot-sitl` 与 **Renode STM32H743 虚拟 MCU 联合仿真**。

use std::fmt::Write as _;
use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use rp_bus::TimestampUs;
use rp_math::{clamp_f32, BodyFrd, EulerRpy, Mps, Mps2, Quat, RadPerSec, Vec3, WorldNed};

use crate::RigidBodyPlant;

/// ArduPilot `SIM_JSON` 16 通道 PWM 报文魔数（`libraries/SITL/SIM_JSON.h`）
pub const ARDUPILOT_JSON_MAGIC_16: u16 = 18458;
/// ArduPilot `SIM_JSON` 32 通道 PWM 报文魔数
pub const ARDUPILOT_JSON_MAGIC_32: u16 = 29569;
/// 16 通道 `servo_packet_16` 线缆字节长度
pub const SERVO_PACKET_16_LEN: usize = 40;
/// 32 通道 `servo_packet_32` 线缆字节长度
pub const SERVO_PACKET_32_LEN: usize = 72;

/// 飞控发往外部物理引擎的标准 ArduPilot 16 通道 PWM 二进制帧
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ServoPacket16 {
    pub magic: u16,
    pub frame_rate: u16,
    pub frame_count: u32,
    pub pwm: [u16; 16],
}

impl ServoPacket16 {
    pub const fn new(frame_rate: u16, frame_count: u32, pwm: [u16; 16]) -> Self {
        Self {
            magic: ARDUPILOT_JSON_MAGIC_16,
            frame_rate,
            frame_count,
            pwm,
        }
    }

    pub fn to_bytes(&self) -> [u8; SERVO_PACKET_16_LEN] {
        let mut out = [0u8; SERVO_PACKET_16_LEN];
        out[0..2].copy_from_slice(&self.magic.to_le_bytes());
        out[2..4].copy_from_slice(&self.frame_rate.to_le_bytes());
        out[4..8].copy_from_slice(&self.frame_count.to_le_bytes());
        for i in 0..16 {
            let off = 8 + i * 2;
            out[off..off + 2].copy_from_slice(&self.pwm[i].to_le_bytes());
        }
        out
    }

    /// 兼容解析 16 通道（40B, `18458`）或 32 通道（72B, `29569`，取前 16 通道）PWM 报文
    pub fn from_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() < SERVO_PACKET_16_LEN {
            return None;
        }
        let magic = u16::from_le_bytes([buf[0], buf[1]]);
        if magic != ARDUPILOT_JSON_MAGIC_16 && magic != ARDUPILOT_JSON_MAGIC_32 {
            return None;
        }
        if magic == ARDUPILOT_JSON_MAGIC_32 && buf.len() < SERVO_PACKET_32_LEN {
            return None;
        }
        let frame_rate = u16::from_le_bytes([buf[2], buf[3]]);
        let frame_count = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]);
        let mut pwm = [1000u16; 16];
        for (i, slot) in pwm.iter_mut().enumerate() {
            let off = 8 + i * 2;
            *slot = u16::from_le_bytes([buf[off], buf[off + 1]]);
        }
        Some(Self {
            magic,
            frame_rate,
            frame_count,
            pwm,
        })
    }
}

/// 外部物理引擎回传给飞控的 ArduPilot JSON 刚体物理状态帧
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct JsonFdmState {
    pub timestamp_s: f64,
    pub gyro_rad_s: [f32; 3],
    pub accel_body_mps2: [f32; 3],
    pub pos_ned_m: [f32; 3],
    pub vel_ned_mps: [f32; 3],
    pub att_rpy_rad: [f32; 3],
    pub airspeed_mps: Option<f32>,
}

impl Default for JsonFdmState {
    fn default() -> Self {
        Self {
            timestamp_s: 0.0,
            gyro_rad_s: [0.0; 3],
            accel_body_mps2: [0.0, 0.0, -9.80665],
            pos_ned_m: [0.0; 3],
            vel_ned_mps: [0.0; 3],
            att_rpy_rad: [0.0; 3],
            airspeed_mps: None,
        }
    }
}

impl JsonFdmState {
    /// 编码为标准 ArduPilot `SIM_JSON` 换行分隔 JSON 文本（可直接被 ArduPilot SITL / Gazebo 工具解析）
    pub fn to_json_line(&self) -> String {
        let mut s = String::with_capacity(256);
        let _ = write!(
            s,
            "{{\"timestamp\":{:.6},\"imu\":{{\"gyro\":[{:.6},{:.6},{:.6}],\"accel_body\":[{:.6},{:.6},{:.6}]}},\"position\":[{:.6},{:.6},{:.6}],\"attitude\":[{:.6},{:.6},{:.6}],\"velocity\":[{:.6},{:.6},{:.6}]",
            self.timestamp_s,
            self.gyro_rad_s[0],
            self.gyro_rad_s[1],
            self.gyro_rad_s[2],
            self.accel_body_mps2[0],
            self.accel_body_mps2[1],
            self.accel_body_mps2[2],
            self.pos_ned_m[0],
            self.pos_ned_m[1],
            self.pos_ned_m[2],
            self.att_rpy_rad[0],
            self.att_rpy_rad[1],
            self.att_rpy_rad[2],
            self.vel_ned_mps[0],
            self.vel_ned_mps[1],
            self.vel_ned_mps[2],
        );
        if let Some(aspd) = self.airspeed_mps {
            let _ = write!(s, ",\"airspeed\":{:.4}", aspd);
        }
        s.push_str("}\n");
        s
    }

    /// 零外部依赖解析 ArduPilot `SIM_JSON` 报文（兼容 `ardupilot_gazebo`、`attitude` 或 `quaternion` 格式）
    pub fn from_json_str(text: &str) -> Option<Self> {
        let timestamp_s = extract_json_f64(text, "\"timestamp\"")?;
        let gyro_rad_s = extract_json_vec3(text, "\"gyro\"")?;
        let accel_body_mps2 = extract_json_vec3(text, "\"accel_body\"")?;
        let pos_ned_m = extract_json_vec3(text, "\"position\"").unwrap_or([0.0; 3]);
        let vel_ned_mps = extract_json_vec3(text, "\"velocity\"").unwrap_or([0.0; 3]);

        let att_rpy_rad = if let Some(rpy) = extract_json_vec3(text, "\"attitude\"") {
            rpy
        } else if let Some(q) = extract_json_vec4(text, "\"quaternion\"") {
            let quat: Quat<BodyFrd, WorldNed> = Quat::from_wxyz_normalized(q[0], q[1], q[2], q[3]);
            let e = quat.to_euler();
            [e.roll, e.pitch, e.yaw]
        } else {
            [0.0; 3]
        };

        let airspeed_mps = extract_json_f64(text, "\"airspeed\"").map(|v| v as f32);

        Some(Self {
            timestamp_s,
            gyro_rad_s,
            accel_body_mps2,
            pos_ned_m,
            vel_ned_mps,
            att_rpy_rad,
            airspeed_mps,
        })
    }
}

fn find_value_after_key<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let idx = json.find(key)?;
    let rest = &json[idx + key.len()..];
    let colon = rest.find(':')?;
    Some(rest[colon + 1..].trim_start())
}

fn extract_json_f64(json: &str, key: &str) -> Option<f64> {
    let rest = find_value_after_key(json, key)?;
    let end = rest
        .find(|c: char| !matches!(c, '0'..='9' | '+' | '-' | '.' | 'e' | 'E'))
        .unwrap_or(rest.len());
    let val: f64 = rest[..end].parse().ok()?;
    val.is_finite().then_some(val)
}

fn extract_json_vec3(json: &str, key: &str) -> Option<[f32; 3]> {
    let rest = find_value_after_key(json, key)?;
    if !rest.starts_with('[') {
        return None;
    }
    let close = rest.find(']')?;
    let inner = &rest[1..close];
    let mut parts = inner.split(',');
    let a: f32 = parts.next()?.trim().parse().ok()?;
    let b: f32 = parts.next()?.trim().parse().ok()?;
    let c: f32 = parts.next()?.trim().parse().ok()?;
    if a.is_finite() && b.is_finite() && c.is_finite() {
        Some([a, b, c])
    } else {
        None
    }
}

fn extract_json_vec4(json: &str, key: &str) -> Option<[f32; 4]> {
    let rest = find_value_after_key(json, key)?;
    if !rest.starts_with('[') {
        return None;
    }
    let close = rest.find(']')?;
    let inner = &rest[1..close];
    let mut parts = inner.split(',');
    let a: f32 = parts.next()?.trim().parse().ok()?;
    let b: f32 = parts.next()?.trim().parse().ok()?;
    let c: f32 = parts.next()?.trim().parse().ok()?;
    let d: f32 = parts.next()?.trim().parse().ok()?;
    if a.is_finite() && b.is_finite() && c.is_finite() && d.is_finite() {
        Some([a, b, c, d])
    } else {
        None
    }
}

/// 飞控侧 ArduPilot JSON 物理后端客户端（发 40B PWM、收 JSON 物理状态，支持锁步同步）
#[derive(Debug)]
pub struct JsonPhysicsClient {
    socket: UdpSocket,
    remote: SocketAddr,
    frame_count: u32,
    last_state: JsonFdmState,
    connected: bool,
    rx_buf: [u8; 4096],
}

impl JsonPhysicsClient {
    pub fn connect(remote_addr: &str) -> io::Result<Self> {
        let remote: SocketAddr = remote_addr.parse().map_err(|e| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("invalid JSON physics remote address '{remote_addr}': {e}"),
            )
        })?;
        let bind_addr = if remote.is_ipv6() {
            "[::]:0"
        } else {
            "0.0.0.0:0"
        };
        let socket = UdpSocket::bind(bind_addr)?;
        socket.set_read_timeout(Some(Duration::from_millis(25)))?;
        Ok(Self {
            socket,
            remote,
            frame_count: 0,
            last_state: JsonFdmState::default(),
            connected: false,
            rx_buf: [0u8; 4096],
        })
    }

    pub fn remote_addr(&self) -> SocketAddr {
        self.remote
    }

    pub fn is_connected(&self) -> bool {
        self.connected
    }

    pub fn last_state(&self) -> JsonFdmState {
        self.last_state
    }

    /// 发送 16 通道 PWM 并等待物理引擎回传下一拍 JSON 传感器状态
    pub fn step(&mut self, frame_rate: u16, pwm: &[u16; 16]) -> io::Result<JsonFdmState> {
        self.frame_count = self.frame_count.wrapping_add(1);
        let pkt = ServoPacket16::new(frame_rate, self.frame_count, *pwm).to_bytes();
        self.socket.send_to(&pkt, self.remote)?;

        match self.socket.recv_from(&mut self.rx_buf) {
            Ok((n, _src)) => {
                if let Ok(text) = std::str::from_utf8(&self.rx_buf[..n]) {
                    if let Some(st) = JsonFdmState::from_json_str(text) {
                        self.last_state = st;
                        self.connected = true;
                        return Ok(st);
                    }
                }
                Ok(self.last_state)
            }
            Err(e)
                if e.kind() == io::ErrorKind::WouldBlock
                    || e.kind() == io::ErrorKind::TimedOut =>
            {
                Ok(self.last_state)
            }
            Err(e) => Err(e),
        }
    }
}

/// 独立 6-DOF 刚体物理服务（监听 UDP `9002`，同时兼容 `rustpilot-sitl --model json:...`、ArduPilot SITL 与 Renode STM32H743）
#[derive(Debug)]
pub struct StandalonePhysicsServer {
    socket: UdpSocket,
    plant: RigidBodyPlant,
    sim_time_s: f64,
    last_frame_count: u32,
    total_steps: u64,
}

impl StandalonePhysicsServer {
    pub fn bind(bind_addr: &str) -> io::Result<Self> {
        let socket = UdpSocket::bind(bind_addr)?;
        socket.set_read_timeout(Some(Duration::from_millis(50)))?;
        Ok(Self {
            socket,
            plant: RigidBodyPlant::on_ground_level(),
            sim_time_s: 0.0,
            last_frame_count: 0,
            total_steps: 0,
        })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.socket.local_addr()
    }

    pub fn plant(&self) -> &RigidBodyPlant {
        &self.plant
    }

    pub fn sim_time_s(&self) -> f64 {
        self.sim_time_s
    }

    pub fn total_steps(&self) -> u64 {
        self.total_steps
    }

    /// 处理单帧 UDP PWM 请求并回复标准 JSON 物理状态；超时无包时返回 `Ok(false)`
    pub fn poll_once(&mut self) -> io::Result<bool> {
        let mut buf = [0u8; 128];
        let (n, src) = match self.socket.recv_from(&mut buf) {
            Ok(v) => v,
            Err(e)
                if e.kind() == io::ErrorKind::WouldBlock
                    || e.kind() == io::ErrorKind::TimedOut =>
            {
                return Ok(false);
            }
            Err(e) => return Err(e),
        };

        let Some(pkt) = ServoPacket16::from_bytes(&buf[..n]) else {
            return Ok(false);
        };

        // 对齐 ardupilot_gazebo 行为：当飞控重启（frame_count 归零/回退至 <= 1）自动复位机体到原点
        if pkt.frame_count <= 1 && self.last_frame_count > 10 {
            self.plant = RigidBodyPlant::on_ground_level();
            self.sim_time_s = 0.0;
        }
        self.last_frame_count = pkt.frame_count;

        let rate_hz = (pkt.frame_rate as f32).clamp(25.0, 2000.0);
        let dt_s = 1.0 / rate_hz;
        self.sim_time_s += dt_s as f64;
        self.total_steps += 1;

        let mut motors = [0.0f32; 16];
        for (dst, &pw) in motors.iter_mut().zip(pkt.pwm.iter()) {
            *dst = clamp_f32((pw as f32 - 1000.0) / 1000.0, 0.0, 1.0);
        }

        let now = TimestampUs((self.sim_time_s * 1e6) as u64);
        let imu = self.plant.step_quad_x_with_drag(&motors, dt_s, now);
        let e = self.plant.att_b2n.to_euler();
        let airspeed = (self.plant.vel_ned.x().powi(2)
            + self.plant.vel_ned.y().powi(2)
            + self.plant.vel_ned.z().powi(2))
        .sqrt();

        let state = JsonFdmState {
            timestamp_s: self.sim_time_s,
            gyro_rad_s: imu.gyro.raw,
            accel_body_mps2: imu.accel.raw,
            pos_ned_m: self.plant.pos_ned.raw,
            vel_ned_mps: self.plant.vel_ned.raw,
            att_rpy_rad: [e.roll, e.pitch, e.yaw],
            airspeed_mps: Some(airspeed),
        };
        let reply = state.to_json_line();
        self.socket.send_to(reply.as_bytes(), src)?;
        Ok(true)
    }

    /// 阻塞运行独立物理服务直至 `stop` 置位
    pub fn run_until(&mut self, stop: Arc<AtomicBool>, verbose: bool) -> io::Result<()> {
        let mut last_print_s: f64 = -1.0;
        while !stop.load(Ordering::Relaxed) {
            if self.poll_once()? && verbose && self.sim_time_s - last_print_s >= 1.0 {
                last_print_s = self.sim_time_s;
                let e = self.plant.att_b2n.to_euler();
                let alt_m = -self.plant.pos_ned.z();
                println!(
                    "[Physics 9002] t={:.2}s steps={} alt={:.2}m pos=({:.2},{:.2})m rpy=({:.1},{:.1},{:.1})deg",
                    self.sim_time_s,
                    self.total_steps,
                    alt_m,
                    self.plant.pos_ned.x(),
                    self.plant.pos_ned.y(),
                    e.roll.to_degrees(),
                    e.pitch.to_degrees(),
                    e.yaw.to_degrees(),
                );
            }
        }
        Ok(())
    }
}

/// 将 `JsonFdmState` 转换为 `rp_bus::ImuSample`
pub fn fdm_to_imu_sample(st: &JsonFdmState, now: TimestampUs) -> rp_bus::ImuSample {
    rp_bus::ImuSample {
        imu_id: 0,
        sample_time: now,
        gyro: Vec3::<BodyFrd, RadPerSec>::new(st.gyro_rad_s[0], st.gyro_rad_s[1], st.gyro_rad_s[2]),
        accel: Vec3::<BodyFrd, Mps2>::new(
            st.accel_body_mps2[0],
            st.accel_body_mps2[1],
            st.accel_body_mps2[2],
        ),
        temp_c: 36.5,
        accel_clipped: false,
    }
}

/// 将 `JsonFdmState` 转换为导航系 NED 速度与姿态四元数
pub fn fdm_to_truth_att_vel(
    st: &JsonFdmState,
) -> (Quat<BodyFrd, WorldNed>, Vec3<WorldNed, Mps>) {
    let q = Quat::from_euler(EulerRpy {
        roll: st.att_rpy_rad[0],
        pitch: st.att_rpy_rad[1],
        yaw: st.att_rpy_rad[2],
    });
    let v = Vec3::<WorldNed, Mps>::new(st.vel_ned_mps[0], st.vel_ned_mps[1], st.vel_ned_mps[2]);
    (q, v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::thread;

    #[test]
    fn servo_packet_16_matches_ardupilot_sim_json_wire_layout() {
        let mut pwm = [1000u16; 16];
        pwm[0] = 1520;
        pwm[1] = 1480;
        pwm[2] = 1600;
        pwm[3] = 1500;
        let pkt = ServoPacket16::new(400, 42, pwm);
        let bytes = pkt.to_bytes();
        assert_eq!(bytes.len(), 40);
        // 18458 == 0x481A -> LE [0x1A, 0x48]
        assert_eq!(bytes[0], 0x1A);
        assert_eq!(bytes[1], 0x48);
        assert_eq!(u16::from_le_bytes([bytes[2], bytes[3]]), 400);
        assert_eq!(u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]), 42);
        assert_eq!(u16::from_le_bytes([bytes[8], bytes[9]]), 1520);

        let decoded = ServoPacket16::from_bytes(&bytes).expect("decode valid 40B servo packet");
        assert_eq!(decoded, pkt);
    }

    #[test]
    fn json_fdm_parses_official_ardupilot_gazebo_format_and_roundtrips() {
        let gazebo_sample = r#"{"timestamp":12.345,"imu":{"gyro":[0.01,-0.02,0.03],"accel_body":[0.1,-0.2,-9.81]},"position":[1.5,-2.5,-10.0],"attitude":[0.05,-0.04,1.57],"velocity":[0.5,-0.3,-0.2]}"#;
        let parsed = JsonFdmState::from_json_str(gazebo_sample).expect("parse gazebo JSON");
        assert!((parsed.timestamp_s - 12.345).abs() < 1e-6);
        assert!((parsed.gyro_rad_s[2] - 0.03).abs() < 1e-5);
        assert!((parsed.accel_body_mps2[2] + 9.81).abs() < 1e-4);
        assert!((parsed.pos_ned_m[2] + 10.0).abs() < 1e-4);
        assert!((parsed.att_rpy_rad[2] - 1.57).abs() < 1e-4);

        let line = parsed.to_json_line();
        let reparsed = JsonFdmState::from_json_str(&line).expect("roundtrip parse");
        assert!((reparsed.pos_ned_m[0] - 1.5).abs() < 1e-4);
        assert!((reparsed.vel_ned_mps[2] + 0.2).abs() < 1e-4);
    }

    #[test]
    fn json_udp_loopback_climbs_under_hover_plus_thrust() {
        let mut server = StandalonePhysicsServer::bind("127.0.0.1:0").expect("bind ephemeral UDP");
        let addr = server.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);

        let handle = thread::spawn(move || {
            let _ = server.run_until(stop_bg, false);
        });

        let mut client = JsonPhysicsClient::connect(&addr.to_string()).expect("connect client");
        let mut pwm = [1000u16; 16];
        // 4 路推力均给 70%（约 21N > 14.7N 重力），机体应垂直爬升（pos_ned.z < -1.0）
        pwm[0..4].fill(1700);

        let mut last = JsonFdmState::default();
        for _ in 0..400 {
            last = client.step(400, &pwm).expect("step json physics");
        }
        stop.store(true, Ordering::Relaxed);
        let _ = handle.join();

        assert!(client.is_connected());
        assert!(
            last.pos_ned_m[2] < -1.5,
            "quad should climb > 1.5m under 70% throttle, got z={}",
            last.pos_ned_m[2]
        );
        assert!(
            last.accel_body_mps2[2] < -12.0,
            "specific force should exceed 1g, got az={}",
            last.accel_body_mps2[2]
        );
    }
}
