//! CUAV X7+ 外设异步任务与纯 Rust Wasm 脚本沙箱（全部运行于 Thread Mode，零阻塞 1 kHz 硬实时环）。
//!
//! - `i2c3_compass_task`: 板载 `I2C3` (`PH7/PH8`) IST8310 / QMC5883L 50 Hz 磁罗盘采集
//! - `rc_uart8_task`: `UART8` (`PE0/PE1`, 420 kbps CRSF / 100 kbps SBUS) 遥控接收 + 500ms Failsafe 看门狗
//! - `gps_ubx_task`: `USART1` (`PB7/PB6`, 115.2 kbps) u-blox UBX `NAV-PVT` / `NAV-DOP` 解析
//! - `dronecan_task`: `FDCAN1` (`PI9/PH13`, 1 Mbps) 纯 `no_std` DroneCAN 节点（1 Hz NodeStatus + 传感器接收）
//! - `osd_displayport_task`: `USART6` (`PG9/PG14`, 115.2 kbps) MSP DisplayPort OSD 10 Hz HUD 输出
//! - `script_sandbox_task`: 零堆分配纯 Rust WebAssembly 1.0 燃料计费解释器（20 Hz）

use core::sync::atomic::{AtomicI32, AtomicU32, AtomicU8, Ordering};

use embassy_futures::select::{select, Either};
use embassy_stm32::can::{Can, Frame as StmCanFrame};
use embassy_stm32::i2c::I2c;
use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::{BufferedUartRx, Uart};
use embassy_time::{with_timeout, Duration, Instant, Timer};
use embedded_can::Id as EmbeddedCanId;
use embedded_io_async::Read as AsyncRead;

use rp_ap_compat::osd::{render_displayport_frame, OsdTelemetry};
use rp_bus::{TimestampUs, VehicleState};
use rp_drivers::ext_sensors::{ist8310, qmc5883l};
use rp_drivers::SensorRotation;
use rp_pal::CanFrame;
use rp_protocols::dronecan::DroneCanNode;
use rp_protocols::rc::{CrsfParser, RcFailsafeWatchdog, SbusParser};
use rp_protocols::ubx::{GeoOrigin, UbxMessage, UbxParser};
use rp_protocols::{CanDeviceProtocol, RcReceiverParser};
use rp_scripting::{
    samples::WASM_GIMBAL_STABILIZE, RustPilotWasmVm, ScriptCommand, ScriptEngine,
    ScriptReadSnapshot, ScriptStepOutcome,
};
use rp_vehicles::FlightMode;

use crate::rt_loop;

// ============================================================================
// 外设与脚本沙箱运行遥测原子指标（供控制台与 MAVLink 零锁读取）
// ============================================================================

pub static CAN_TX_FRAMES: AtomicU32 = AtomicU32::new(0);
pub static CAN_RX_FRAMES: AtomicU32 = AtomicU32::new(0);
pub static RC_FRAMES_RX: AtomicU32 = AtomicU32::new(0);
pub static GPS_FRAMES_RX: AtomicU32 = AtomicU32::new(0);
pub static OSD_FRAMES_TX: AtomicU32 = AtomicU32::new(0);
pub static COMPASS_I2C_KIND: AtomicU8 = AtomicU8::new(0); // 0=None, 1=IST8310, 2=QMC5883L

pub static WASM_STEPS: AtomicU32 = AtomicU32::new(0);
pub static WASM_LAST_FUEL: AtomicU32 = AtomicU32::new(0);
pub static WASM_FAULTS: AtomicU32 = AtomicU32::new(0);
pub static WASM_SERVO_MILLE: AtomicI32 = AtomicI32::new(0);
pub static WASM_ACTIVE_REV: AtomicU32 = AtomicU32::new(0);
pub static WASM_ACTIVE_BYTES: AtomicU32 = AtomicU32::new(0);
pub static WASM_RELOAD_SIGNAL: embassy_sync::signal::Signal<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    u32,
> = embassy_sync::signal::Signal::new();

pub fn notify_wasm_hot_reload(revision: u32) {
    WASM_RELOAD_SIGNAL.signal(revision);
}

// ============================================================================
// 1. 板载 I2C3 磁罗盘（IST8310 @ 0x0E / QMC5883L @ 0x0D，50 Hz）
// ============================================================================

#[derive(Copy, Clone, PartialEq, Eq)]
pub enum I2cCompassKind {
    None,
    Ist8310,
    Qmc5883l,
}

impl I2cCompassKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::None => "NONE",
            Self::Ist8310 => "IST8310@0x0E",
            Self::Qmc5883l => "QMC5883L@0x0D",
        }
    }
}

pub fn probe_i2c_compass(i2c: &mut I2c<'static, Blocking, embassy_stm32::i2c::Master>) -> I2cCompassKind {
    // 1. 探测 CUAV X7+ 板载默认 IST8310 (0x0E, WHO_AM_I = 0x10)
    let mut id = [0u8; 1];
    if i2c
        .blocking_write_read(ist8310::I2C_ADDR, &[ist8310::REG_WAI], &mut id)
        .is_ok()
        && id[0] == ist8310::WHO_AM_I_EXPECTED
    {
        for cmd in ist8310::INIT_SEQ {
            let _ = i2c.blocking_write(ist8310::I2C_ADDR, &[cmd.reg, cmd.val]);
        }
        COMPASS_I2C_KIND.store(1, Ordering::Relaxed);
        return I2cCompassKind::Ist8310;
    }

    // 2. 备选探测 QMC5883L (0x0D, CHIP_ID = 0xFF)
    if i2c
        .blocking_write_read(qmc5883l::I2C_ADDR, &[qmc5883l::REG_CHIP_ID], &mut id)
        .is_ok()
        && id[0] == qmc5883l::CHIP_ID_EXPECTED
    {
        for cmd in qmc5883l::INIT_SEQ_8G_100HZ {
            let _ = i2c.blocking_write(qmc5883l::I2C_ADDR, &[cmd.reg, cmd.val]);
        }
        COMPASS_I2C_KIND.store(2, Ordering::Relaxed);
        return I2cCompassKind::Qmc5883l;
    }

    COMPASS_I2C_KIND.store(0, Ordering::Relaxed);
    I2cCompassKind::None
}

#[embassy_executor::task]
pub async fn i2c3_compass_task(
    mut i2c: I2c<'static, Blocking, embassy_stm32::i2c::Master>,
    kind: I2cCompassKind,
) {
    if kind == I2cCompassKind::None {
        core::future::pending::<()>().await;
    }
    let mut raw6 = [0u8; 6];
    loop {
        match kind {
            I2cCompassKind::Ist8310 => {
                // 触发单次采样后等待 12 ms 读出（50 Hz 周期）
                let _ = i2c.blocking_write(
                    ist8310::I2C_ADDR,
                    &[ist8310::REG_CNTL1, ist8310::CNTL1_MODE_SINGLE],
                );
                Timer::after_millis(12).await;
                if i2c
                    .blocking_write_read(ist8310::I2C_ADDR, &[ist8310::REG_DATAXL], &mut raw6)
                    .is_ok()
                {
                    let ut = ist8310::parse_raw_6_ut(&raw6, SensorRotation::Roll180Yaw90);
                    let mg = ist8310::parse_raw_6_mgauss(&raw6, SensorRotation::Roll180Yaw90);
                    rt_loop::publish_ext_mag(
                        ut,
                        [mg[0] as i16, mg[1] as i16, mg[2] as i16],
                        Instant::now().as_micros(),
                    );
                }
                Timer::after_millis(8).await;
            }
            I2cCompassKind::Qmc5883l => {
                if i2c
                    .blocking_write_read(qmc5883l::I2C_ADDR, &[qmc5883l::REG_DATA_X_LSB], &mut raw6)
                    .is_ok()
                {
                    let ut = qmc5883l::parse_raw_6_ut(
                        &raw6,
                        qmc5883l::Qmc5883lRange::Gauss8,
                        SensorRotation::None,
                    );
                    let mg = qmc5883l::parse_raw_6_mgauss(
                        &raw6,
                        qmc5883l::Qmc5883lRange::Gauss8,
                        SensorRotation::None,
                    );
                    rt_loop::publish_ext_mag(
                        ut,
                        [mg[0] as i16, mg[1] as i16, mg[2] as i16],
                        Instant::now().as_micros(),
                    );
                }
                Timer::after_millis(20).await;
            }
            I2cCompassKind::None => break,
        }
    }
}

// ============================================================================
// 2. UART8 遥控接收任务（CRSF/ELRS + SBUS 双协议 + 500ms Failsafe 看门狗）
// ============================================================================

#[embassy_executor::task]
pub async fn rc_uart8_task(mut rx: BufferedUartRx<'static>, use_sbus: bool) {
    let mut crsf = CrsfParser::new();
    let mut sbus = SbusParser::new();
    let mut watchdog = RcFailsafeWatchdog::new(500_000);
    let mut buf = [0u8; 64];

    loop {
        match with_timeout(Duration::from_millis(100), rx.read(&mut buf)).await {
            Ok(Ok(n)) if n > 0 => {
                let now = TimestampUs(Instant::now().as_micros());
                for &b in &buf[..n] {
                    let parsed = if use_sbus {
                        sbus.feed_byte(b, now).map(|rc| (rc, sbus.channels_us()))
                    } else {
                        crsf.feed_byte(b, now).map(|rc| (rc, crsf.channels_us()))
                    };
                    if let Some((mut rc, ch_us)) = parsed {
                        watchdog.feed(&rc);
                        watchdog.apply(&mut rc, now);
                        RC_FRAMES_RX.fetch_add(1, Ordering::Relaxed);
                        rt_loop::publish_rc_input(rc, ch_us);
                    }
                }
            }
            _ => {
                let now = TimestampUs(Instant::now().as_micros());
                if watchdog.is_failsafe(now) {
                    rt_loop::mark_rc_failsafe();
                }
            }
        }
    }
}

// ============================================================================
// 3. USART1 u-blox UBX GPS 任务（NAV-PVT / NAV-DOP -> ESKF & MAVLink）
// ============================================================================

#[embassy_executor::task]
pub async fn gps_ubx_task(mut rx: BufferedUartRx<'static>) {
    let mut parser = UbxParser::new();
    let mut origin: Option<GeoOrigin> = None;
    let mut buf = [0u8; 64];

    loop {
        match with_timeout(Duration::from_millis(250), rx.read(&mut buf)).await {
            Ok(Ok(n)) if n > 0 => {
                let now = TimestampUs(Instant::now().as_micros());
                for &b in &buf[..n] {
                    if let Some(UbxMessage::NavPvt(fix)) = parser.feed_byte(b, now) {
                        GPS_FRAMES_RX.fetch_add(1, Ordering::Relaxed);
                        let local_ned = if fix.valid_fix && fix.fix_type >= 3 {
                            let orig = *origin.get_or_insert(GeoOrigin::new(
                                fix.lat_deg_1e7,
                                fix.lon_deg_1e7,
                                fix.alt_msl_mm,
                            ));
                            Some(orig.gnss_to_local_ned(&fix))
                        } else {
                            None
                        };
                        rt_loop::publish_gnss_fix(fix, local_ned);
                    }
                }
            }
            _ => {}
        }
    }
}

// ============================================================================
// 4. FDCAN1 纯 no_std DroneCAN 节点任务（1 Mbps，1 Hz NodeStatus + 传感器监听）
// ============================================================================

#[embassy_executor::task]
pub async fn dronecan_task(can: Can<'static>) {
    let (mut tx, mut rx, _props) = can.split();
    let mut node = DroneCanNode::new(10);
    let mut origin: Option<GeoOrigin> = None;
    let mut next_tick = Instant::now() + Duration::from_millis(100);

    loop {
        match select(rx.read(), Timer::at(next_tick)).await {
            Either::First(Ok(env)) => {
                let now = TimestampUs(Instant::now().as_micros());
                let (raw_id, extended) = match env.frame.id() {
                    EmbeddedCanId::Extended(eid) => (eid.as_raw(), true),
                    EmbeddedCanId::Standard(sid) => (sid.as_raw() as u32, false),
                };
                let mut data = [0u8; 64];
                let raw_data = env.frame.data();
                let copy_len = raw_data.len().min(64);
                data[..copy_len].copy_from_slice(&raw_data[..copy_len]);
                let frame = CanFrame {
                    id: raw_id,
                    extended,
                    fd: false,
                    len: copy_len as u8,
                    data,
                    timestamp: now,
                };
                node.on_rx_frame(&frame);
                CAN_RX_FRAMES.fetch_add(1, Ordering::Relaxed);

                // 若收到外部 DroneCAN 磁罗盘或 GNSS Fix2，实时馈入估计器
                if let Some(mag) = node.last_mag() {
                    if mag.rx_timestamp == now {
                        let ut = mag.magnetic_field_ut();
                        rt_loop::publish_ext_mag(
                            ut,
                            [
                                (ut[0] * 10.0) as i16,
                                (ut[1] * 10.0) as i16,
                                (ut[2] * 10.0) as i16,
                            ],
                            now.as_u64(),
                        );
                    }
                }
                if let Some(fix2) = node.last_fix2() {
                    if fix2.rx_timestamp == now && fix2.status >= 3 {
                        let lat_e7 = (fix2.latitude_deg_1e8 / 10) as i32;
                        let lon_e7 = (fix2.longitude_deg_1e8 / 10) as i32;
                        let orig = *origin.get_or_insert(GeoOrigin::new(
                            lat_e7,
                            lon_e7,
                            fix2.height_msl_mm,
                        ));
                        let fix = rp_protocols::ubx::GnssFix {
                            timestamp: now,
                            i_tow_ms: (now.as_u64() / 1000) as u32,
                            fix_type: fix2.status,
                            num_sv: fix2.sats_used,
                            lat_deg_1e7: lat_e7,
                            lon_deg_1e7: lon_e7,
                            alt_msl_mm: fix2.height_msl_mm,
                            alt_ellipsoid_mm: fix2.height_ellipsoid_mm,
                            vel_ned_mps: fix2.ned_velocity_mps,
                            ground_speed_mps: 0.0,
                            heading_deg: 0.0,
                            h_acc_m: 1.5,
                            v_acc_m: 2.5,
                            s_acc_mps: 0.5,
                            pdop: fix2.pdop,
                            valid_fix: true,
                        };
                        let ned = orig.gnss_to_local_ned(&fix);
                        rt_loop::publish_gnss_fix(fix, Some(ned));
                    }
                }
            }
            Either::First(Err(_)) => {
                Timer::after_millis(10).await;
            }
            Either::Second(()) => {
                let now_inst = Instant::now();
                next_tick = now_inst + Duration::from_millis(100);
                let now = TimestampUs(now_inst.as_micros());
                while let Some(out) = node.next_tx_frame(now) {
                    if let Ok(stm_frame) =
                        StmCanFrame::new_extended(out.id, &out.data[..out.len as usize])
                    {
                        // 带 15 ms 超时发送：桌面未接第二个 CAN 节点时绝不挂起
                        let _ = with_timeout(Duration::from_millis(15), tx.write(&stm_frame)).await;
                        CAN_TX_FRAMES.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
        }
    }
}

// ============================================================================
// 5. USART6 MSP DisplayPort OSD 10 Hz 输出任务（兼容 DJI O3 / Walksnail / HDZero）
// ============================================================================

fn flight_mode_short_name(mode: FlightMode) -> &'static str {
    match mode {
        FlightMode::Manual => "MANUAL",
        FlightMode::Acro => "ACRO",
        FlightMode::Stabilize => "STABILIZE",
        FlightMode::AltHold => "ALTHOLD",
        FlightMode::Loiter => "LOITER",
        FlightMode::Guided => "GUIDED",
        FlightMode::Auto => "AUTO",
        FlightMode::Rtl => "RTL",
        FlightMode::Land => "LAND",
        FlightMode::Fbwa => "FBWA",
        FlightMode::Cruise => "CRUISE",
        FlightMode::QStabilize => "QSTAB",
        FlightMode::QHover => "QHOVER",
        FlightMode::QLoiter => "QLOITER",
        FlightMode::QRtl => "QRTL",
    }
}

#[embassy_executor::task]
pub async fn osd_displayport_task(mut uart: Uart<'static, Blocking>) {
    let mut frame_buf = [0u8; 256];
    let rad2deg = 180.0 / core::f32::consts::PI;
    loop {
        Timer::after_millis(100).await; // 10 Hz DisplayPort HUD
        let snap = rt_loop::read_snapshot();
        let pwr = crate::power_adc::read_power_readings();
        let telem = OsdTelemetry {
            armed: snap.armed,
            mode_name: flight_mode_short_name(snap.mode),
            voltage_v: if pwr.batt_healthy { pwr.batt_voltage_v } else { pwr.vdd_5v_v },
            current_a: pwr.batt_current_a,
            alt_m: snap.alt_m,
            groundspeed_mps: snap.gps_groundspeed_mps,
            roll_deg: snap.roll_rad * rad2deg,
            pitch_deg: snap.pitch_rad * rad2deg,
            gps_sats: snap.gps_sats,
            rssi_pct: snap.rc_rssi,
            warning: if !snap.imu_healthy {
                Some("IMU FAULT")
            } else if crate::safety_buzzer::is_safety_engaged() {
                Some("SAFETY ON")
            } else {
                None
            },
        };
        let n = render_displayport_frame(&telem, &mut frame_buf);
        if n > 0 {
            let _ = uart.blocking_write(&frame_buf[..n]);
            OSD_FRAMES_TX.fetch_add(1, Ordering::Relaxed);
        }
    }
}

// ============================================================================
// 6. 纯 Rust 零堆分配 WebAssembly 1.0 燃料计费脚本沙箱任务（20 Hz）
// ============================================================================

#[embassy_executor::task]
pub async fn script_sandbox_task() {
    let mut vm: RustPilotWasmVm<2048> = RustPilotWasmVm::new();
    let _ = vm.load_module(WASM_GIMBAL_STABILIZE);
    WASM_ACTIVE_REV.store(0, Ordering::Relaxed);
    WASM_ACTIVE_BYTES.store(WASM_GIMBAL_STABILIZE.len() as u32, Ordering::Relaxed);
    let mut script_scratch = [0u8; 4096];

    loop {
        // 检查 MAVFTP 上传 `/APM/SCRIPTS/MAIN.WASM` 触发的免重启热加载信号
        if let Some(new_rev) = WASM_RELOAD_SIGNAL.try_take() {
            let n = crate::copy_uploaded_wasm_script(&mut script_scratch).await;
            vm.reset_sandbox();
            if n > 0 && vm.load_module(&script_scratch[..n]).is_ok() {
                WASM_ACTIVE_REV.store(new_rev, Ordering::Relaxed);
                WASM_ACTIVE_BYTES.store(n as u32, Ordering::Relaxed);
            } else {
                // 空脚本（被删除）或非法 Wasm：优雅回退至内置安全默认脚本，绝不宕机
                let _ = vm.load_module(WASM_GIMBAL_STABILIZE);
                WASM_ACTIVE_REV.store(0, Ordering::Relaxed);
                WASM_ACTIVE_BYTES.store(WASM_GIMBAL_STABILIZE.len() as u32, Ordering::Relaxed);
            }
        }

        let snap = rt_loop::read_snapshot();
        let params = rt_loop::read_current_params();
        let pwr = crate::power_adc::read_power_readings();

        if !params.scr_enable {
            Timer::after_millis(200).await;
            continue;
        }

        let read_snap = ScriptReadSnapshot {
            now: TimestampUs(snap.timestamp_us),
            state: VehicleState {
                timestamp: TimestampUs(snap.timestamp_us),
                att_b2n: rp_math::Quat::from_euler(rp_math::EulerRpy {
                    roll: snap.roll_rad,
                    pitch: snap.pitch_rad,
                    yaw: snap.yaw_rad,
                }),
                gyro_body: rp_math::Vec3::new(
                    snap.gyro_rad_s[0],
                    snap.gyro_rad_s[1],
                    snap.gyro_rad_s[2],
                ),
                pos_ned: rp_math::Vec3::new(snap.pos_ned[0], snap.pos_ned[1], snap.pos_ned[2]),
                vel_ned: rp_math::Vec3::new(snap.vel_ned[0], snap.vel_ned[1], snap.vel_ned[2]),
                airspeed_mps: None,
                active_ekf_lane: 0,
                attitude_healthy: snap.imu_healthy,
                position_healthy: snap.baro_ok,
            },
            battery: pwr.to_battery_status(params.batt_low_volt, params.batt_low_volt + 3.6),
            armed: snap.armed,
        };

        let mut out_cmd: Option<ScriptCommand> = None;
        let budget = params.scr_vm_i_count.clamp(100, 100_000);
        let outcome = vm.step(&read_snap, budget, &mut out_cmd);

        WASM_STEPS.store(vm.step_count(), Ordering::Relaxed);
        WASM_LAST_FUEL.store(vm.last_fuel_used(), Ordering::Relaxed);
        WASM_FAULTS.store(vm.fault_count(), Ordering::Relaxed);

        if let Some(cmd) = out_cmd {
            match cmd {
                ScriptCommand::SetAuxServo { channel: _, normalized } => {
                    WASM_SERVO_MILLE.store((normalized * 1000.0) as i32, Ordering::Relaxed);
                }
                ScriptCommand::RequestModeSwitch(mode) => {
                    rt_loop::request_mode_switch(mode);
                }
                ScriptCommand::SendStatusText { .. } => {}
            }
        }

        let delay_ms = match outcome {
            ScriptStepOutcome::Yielded { next_delay_ms, .. } => next_delay_ms.clamp(20, 500) as u64,
            ScriptStepOutcome::FuelExhausted { .. } => 100,
            ScriptStepOutcome::Faulted => {
                vm.reset_sandbox();
                let _ = vm.load_module(WASM_GIMBAL_STABILIZE);
                WASM_ACTIVE_REV.store(0, Ordering::Relaxed);
                250
            }
            ScriptStepOutcome::Halted => 500,
        };
        Timer::after_millis(delay_ms).await;
    }
}
