//! CUAV X7+ 外设异步任务与纯 Rust Wasm 脚本沙箱（全部运行于 Thread Mode，零阻塞 1 kHz 硬实时环）。
//!
//! - `i2c3_compass_task`: 板载 `I2C3` (`PH7/PH8`) IST8310 / QMC5883L 50 Hz 磁罗盘采集
//! - `rc_uart8_task`: `UART8` (`PE0/PE1`, 420 kbps CRSF / 100 kbps SBUS) 遥控接收 + 500ms Failsafe 看门狗
//! - `gps_ubx_task`: `USART1` (`PB7/PB6`, 115.2 kbps) u-blox UBX `NAV-PVT` / `NAV-DOP` 解析
//! - `dronecan_task`: `FDCAN1` (`PI9/PH13`, 1 Mbps) 纯 `no_std` DroneCAN 节点（1 Hz NodeStatus + 传感器接收）
//! - `osd_displayport_task`: `USART6` (`PG9/PG14`, 115.2 kbps) MSP DisplayPort OSD 10 Hz HUD 输出
//! - `script_sandbox_task`: 零堆分配纯 Rust WebAssembly 1.0 燃料计费解释器（20 Hz）

use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU8, Ordering};

use embassy_futures::select::{select, Either};
use embassy_stm32::gpio::Output;
use embassy_stm32::can::{Can, Frame as StmCanFrame};
use embassy_stm32::i2c::I2c;
use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::{
    BufferedUartRx, BufferedUartTx, Config as UartConfig, DataBits, Parity, StopBits, Uart,
};
use embassy_time::{with_timeout, Duration, Instant, Timer};
use embedded_can::Id as EmbeddedCanId;
use embedded_io_async::{Read as AsyncRead, Write as AsyncWrite};

use rp_ap_compat::osd::{render_displayport_frame, OsdTelemetry};
use rp_bus::{TimestampUs, VehicleState};
use rp_drivers::ext_sensors::{ist8310, qmc5883l};
use rp_drivers::SensorRotation;
use rp_pal::CanFrame;
use rp_protocols::dronecan::DroneCanNode;
use rp_protocols::rc::{CrsfParser, RcFailsafeWatchdog, SbusParser};
use rp_protocols::ubx::{encode_cfg_msg_nav_pvt, encode_cfg_rate_10hz, GeoOrigin, UbxMessage, UbxParser};
use rp_protocols::{CanDeviceProtocol, RcReceiverParser};
use rp_scripting::{
    samples::WASM_GIMBAL_STABILIZE, RustPilotWasmVm, ScriptCommand, ScriptEngine,
    ScriptReadSnapshot, ScriptStepOutcome,
};
use rp_vehicles::{from_ardupilot_custom_mode, FlightMode};

use crate::rt_loop;

// ============================================================================
// 外设与脚本沙箱运行遥测原子指标（供控制台与 MAVLink 零锁读取）
// ============================================================================

pub static CAN_TX_FRAMES: AtomicU32 = AtomicU32::new(0);
pub static CAN_RX_FRAMES: AtomicU32 = AtomicU32::new(0);
pub static RC_FRAMES_RX: AtomicU32 = AtomicU32::new(0);
pub static RC_RAW_BYTES: AtomicU32 = AtomicU32::new(0);
/// 0=WAIT, 1=U8_SBUS_INV, 2=U8_SBUS_NORM, 3=U8_CRSF, 4=PB4_SBUS
pub static RC_LINK_MODE: AtomicU8 = AtomicU8::new(0);
pub static RC_FAILSAFE_ACTIVE: AtomicBool = AtomicBool::new(true);
/// 最近一次任意入口（PB4 RCIN 或 UART8）收到非 Failsafe 合法 RC 帧的启动毫秒数（0 表示尚未收到）
static RC_LAST_VALID_MS: AtomicU32 = AtomicU32::new(0);
pub static GPS_FRAMES_RX: AtomicU32 = AtomicU32::new(0);
pub static OSD_FRAMES_TX: AtomicU32 = AtomicU32::new(0);
pub static COMPASS_I2C_KIND: AtomicU8 = AtomicU8::new(0); // 0=None, 1=IST8310, 2=QMC5883L
static EXT_MAG_SOURCE: AtomicU8 = AtomicU8::new(0);
static EXT_MAG_TIMESTAMP_US: AtomicU32 = AtomicU32::new(0);

/// 外部磁罗盘优先级 Can > I2C3 > SPI2，旧数据超过 1 秒后允许低优先级源接管。
fn publish_ext_mag_priority(source: u8, mag_ut: [f32; 3], mag_mgauss: [i16; 3], timestamp_us: u64) {
    let old_source = EXT_MAG_SOURCE.load(Ordering::Acquire);
    let old_ts = EXT_MAG_TIMESTAMP_US.load(Ordering::Acquire);
    let age_us = (timestamp_us as u32).wrapping_sub(old_ts);
    if old_source != 0 && age_us < 1_000_000 && source < old_source { return; }
    EXT_MAG_SOURCE.store(source, Ordering::Release);
    EXT_MAG_TIMESTAMP_US.store(timestamp_us as u32, Ordering::Release);
    rt_loop::publish_ext_mag(mag_ut, mag_mgauss, timestamp_us);
}
pub static DRONECAN_BATTERY_VOLTAGE_MV: AtomicU32 = AtomicU32::new(0);
pub static DRONECAN_BATTERY_CURRENT_MA: AtomicI32 = AtomicI32::new(0);
pub static DRONECAN_BATTERY_TIMESTAMP_US: AtomicU32 = AtomicU32::new(0);
pub static DRONECAN_BATTERY_HEALTH: AtomicU8 = AtomicU8::new(0);

pub fn rc_link_mode_str() -> &'static str {
    match RC_LINK_MODE.load(Ordering::Relaxed) {
        1 => "SBUS_INV",
        2 => "SBUS_NORM",
        3 => "CRSF",
        4 => "PB4_SBUS",
        _ => "WAIT",
    }
}

#[allow(dead_code)]
pub fn mark_rc_valid_now() {
    RC_LAST_VALID_MS.store((Instant::now().as_millis() as u32).max(1), Ordering::Release);
    RC_FAILSAFE_ACTIVE.store(false, Ordering::Release);
}

/// 统一遥控摇杆解锁/上锁 + CH5 三段模式开关状态机（供 `PB4 RCIN` 与 `UART8` 共用）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RcSwitchEvents {
    pub arm_switch: bool,
    pub estop_active: bool,
    pub interlock_enabled: bool,
}

/// 解码 CoreParams.rc_options 的安全开关位。低三位分别表示解锁、急停和电机联锁。
#[allow(dead_code)]
pub fn decode_rc_options(aux_options: &[u16; 8], ch_us: &[u16; 16], failsafe: bool) -> RcSwitchEvents {
    let mut events = RcSwitchEvents::default();
    for (i, &opt) in aux_options.iter().enumerate() {
        let pwm = ch_us[4 + i];
        let high = pwm >= 1700;
        let low = pwm <= 1300;
        events.arm_switch |= !failsafe && (opt == 41 || opt == 153) && high;
        events.estop_active |= opt == 31 && low;
        events.interlock_enabled |= !failsafe && opt == 32 && high;
    }
    events
}

pub struct RcStickHandler {
    arm_hold_start: Option<Instant>,
    disarm_hold_start: Option<Instant>,
    stick_arm_latched: bool,
    stick_disarm_latched: bool,
    last_ch5_bucket: Option<u8>,
    pending_ch5_bucket: Option<u8>,
    ch5_stable_cnt: u8,
    switch_events: RcSwitchEvents,
    last_arm_switch: bool,
    last_estop: bool,
}

impl RcStickHandler {
    pub const fn new() -> Self {
        Self {
            arm_hold_start: None,
            disarm_hold_start: None,
            stick_arm_latched: false,
            stick_disarm_latched: false,
            last_ch5_bucket: None,
            pending_ch5_bucket: None,
            ch5_stable_cnt: 0,
            switch_events: RcSwitchEvents { arm_switch: false, estop_active: false, interlock_enabled: false },
            last_arm_switch: false,
            last_estop: false,
        }
    }

    #[allow(dead_code)]
    pub fn switch_events(&self) -> RcSwitchEvents { self.switch_events }

    pub fn update(&mut self, rc: &rp_bus::RcInput, ch_us: &[u16; 16], now_inst: Instant) {
        let params = rt_loop::read_current_params();
        self.switch_events = decode_rc_options(&[
            params.rc5_option, params.rc6_option, params.rc7_option, params.rc8_option,
            0, 0, 0, 0,
        ], ch_us, rc.failsafe);
        if self.switch_events.estop_active != self.last_estop {
            rt_loop::set_emergency_stop(self.switch_events.estop_active);
            self.last_estop = self.switch_events.estop_active;
        }
        if self.switch_events.arm_switch && !self.last_arm_switch && rc.throttle < 0.08
            && !rt_loop::read_snapshot().safety_engaged {
            rt_loop::set_arm_request(true);
        } else if !self.switch_events.arm_switch && self.last_arm_switch {
            rt_loop::set_arm_request(false);
        }
        self.last_arm_switch = self.switch_events.arm_switch;
        if rc.failsafe {
            self.arm_hold_start = None;
            self.disarm_hold_start = None;
            return;
        }

        // 1. 低油门 + 右满偏航持续 1.5 s => 解锁
        if rc.throttle < 0.08 && rc.yaw > 0.80 {
            self.disarm_hold_start = None;
            self.stick_disarm_latched = false;
            let start = *self.arm_hold_start.get_or_insert(now_inst);
            if !self.stick_arm_latched
                && now_inst.saturating_duration_since(start) >= Duration::from_millis(1500)
            {
                self.stick_arm_latched = true;
                rt_loop::set_arm_request(true);
            }
        } else if rc.throttle < 0.08 && rc.yaw < -0.80 {
            // 2. 低油门 + 左满偏航持续 1.5 s => 上锁
            self.arm_hold_start = None;
            self.stick_arm_latched = false;
            let start = *self.disarm_hold_start.get_or_insert(now_inst);
            if !self.stick_disarm_latched
                && now_inst.saturating_duration_since(start) >= Duration::from_millis(1500)
            {
                self.stick_disarm_latched = true;
                rt_loop::set_arm_request(false);
            }
        } else {
            self.arm_hold_start = None;
            self.disarm_hold_start = None;
            self.stick_arm_latched = false;
            self.stick_disarm_latched = false;
        }

        // 3. ArduPilot 6 段飞行模式开关（严格读取 FLTMODE_CH 与 FLTMODE1..6，防抖 4 帧后生效）
        let mode_ch_idx = (params.fltmode_ch.clamp(5, 16) - 1) as usize;
        let mut mode_pwm = ch_us[mode_ch_idx];
        if mode_ch_idx < params.rc_rev.len() && params.rc_rev[mode_ch_idx] != 0 {
            mode_pwm = 3000u16.saturating_sub(mode_pwm);
        }
        let bkt = fltmode_slot(mode_pwm);
        match self.last_ch5_bucket {
            None => {
                self.last_ch5_bucket = Some(bkt);
                let snap = rt_loop::read_snapshot();
                let custom = params.fltmode[(bkt as usize).min(5)] as u32;
                if let Some(new_mode) = from_ardupilot_custom_mode(snap.vehicle_class, custom) {
                    rt_loop::request_mode_switch(new_mode);
                }
            }
            Some(prev) if prev != bkt => {
                if self.pending_ch5_bucket == Some(bkt) {
                    self.ch5_stable_cnt = self.ch5_stable_cnt.saturating_add(1);
                    if self.ch5_stable_cnt >= 4 {
                        self.last_ch5_bucket = Some(bkt);
                        self.pending_ch5_bucket = None;
                        self.ch5_stable_cnt = 0;
                        let snap = rt_loop::read_snapshot();
                        let custom = params.fltmode[(bkt as usize).min(5)] as u32;
                        if let Some(new_mode) =
                            from_ardupilot_custom_mode(snap.vehicle_class, custom)
                        {
                            rt_loop::request_mode_switch(new_mode);
                        }
                    }
                } else {
                    self.pending_ch5_bucket = Some(bkt);
                    self.ch5_stable_cnt = 1;
                }
            }
            _ => {
                self.pending_ch5_bucket = None;
                self.ch5_stable_cnt = 0;
            }
        }
    }
}

/// 依据 Mission Planner 标定参数 `RCMAP_*` + `RC1..RC8_MIN/TRIM/MAX/REVERSED` + `FS_THR_VALUE` 归一化遥控输入
#[allow(dead_code)]
pub fn rc_calibration_valid(params: &rp_params::CoreParams) -> bool {
    let thr_idx = (params.rcmap[2].clamp(1, 8) - 1) as usize;
    params.rcmap.iter().enumerate().all(|(axis, &ch_1based)| {
        let idx = (ch_1based.clamp(1, 8) - 1) as usize;
        let min_v = params.rc_min[idx];
        let trim_v = params.rc_trim[idx];
        let max_v = params.rc_max[idx];
        let span_ok = max_v.saturating_sub(min_v) >= 200;
        if axis == 2 || idx == thr_idx {
            // ArduPilot 油门通道允许 RC3_TRIM == RC3_MIN
            span_ok && min_v <= trim_v && trim_v < max_v
        } else {
            span_ok && min_v < trim_v && trim_v < max_v
        }
    })
}

pub fn apply_rc_calibration(
    ch_us: &[u16; 16],
    mut rc: rp_bus::RcInput,
    params: &rp_params::CoreParams,
) -> rp_bus::RcInput {
    let norm_axis = |ch_1based: u8, unipolar: bool| -> f32 {
        let idx = (ch_1based.clamp(1, 16) - 1) as usize;
        let raw = ch_us[idx] as f32;
        let (min_v, trim_v, max_v, rev) = if idx < params.rc_min.len() {
            (params.rc_min[idx] as f32, params.rc_trim[idx] as f32,
             params.rc_max[idx] as f32, params.rc_rev[idx] != 0)
        } else {
            (1000.0, 1500.0, 2000.0, false)
        };
        let span_full = (max_v - min_v).max(100.0);
        if unipolar {
            let mut v = ((raw - min_v) / span_full).clamp(0.0, 1.0);
            if rev {
                v = 1.0 - v;
            }
            v
        } else {
            let mut v = if raw >= trim_v {
                ((raw - trim_v) / (max_v - trim_v).max(50.0)).clamp(0.0, 1.0)
            } else {
                -((trim_v - raw) / (trim_v - min_v).max(50.0)).clamp(0.0, 1.0)
            };
            if rev {
                v = -v;
            }
            v
        }
    };

    rc.roll = norm_axis(params.rcmap[0], false);
    rc.pitch = norm_axis(params.rcmap[1], false);
    rc.throttle = norm_axis(params.rcmap[2], true);
    rc.yaw = norm_axis(params.rcmap[3], false);
    for aux_idx in 0..12 {
        rc.aux[aux_idx] = norm_axis((aux_idx as u8) + 5, true);
    }

    let thr_idx = (params.rcmap[2].clamp(1, 16) - 1) as usize;
    if params.fs_thr_enable > 0 && ch_us[thr_idx] > 0 && ch_us[thr_idx] < params.fs_thr_value {
        rc.failsafe = true;
    }
    rc
}

/// 由 `PB4 RCIN` 或 `UART8` 任一通道解出合法帧后统一调用：应用 MP 遥控标定、刷新链路并驱动 6 段模式与摇杆逻辑
pub fn on_valid_rc_frame(
    mode_code: u8,
    raw_rc: rp_bus::RcInput,
    ch_us: [u16; 16],
    now_inst: Instant,
    stick_handler: &mut RcStickHandler,
) {
    let params = rt_loop::read_current_params();
    let rc = apply_rc_calibration(&ch_us, raw_rc, &params);
    RC_LINK_MODE.store(mode_code, Ordering::Relaxed);
    RC_FRAMES_RX.fetch_add(1, Ordering::Relaxed);
    RC_FAILSAFE_ACTIVE.store(rc.failsafe, Ordering::Relaxed);
    if !rc.failsafe {
        let ms = (now_inst.as_millis() as u32).max(1);
        RC_LAST_VALID_MS.store(ms, Ordering::Relaxed);
    }
    rt_loop::publish_rc_input(rc, ch_us);
    stick_handler.update(&rc, &ch_us, now_inst);
}

/// 统一检查全系统 RC 链路 500 ms 超时 Failsafe（防止空闲口覆盖活跃口状态）
pub fn check_shared_rc_failsafe(now_inst: Instant) {
    let last_ms = RC_LAST_VALID_MS.load(Ordering::Relaxed);
    let now_ms = now_inst.as_millis() as u32;
    if last_ms == 0 || now_ms.wrapping_sub(last_ms) > 500 {
        RC_FAILSAFE_ACTIVE.store(true, Ordering::Relaxed);
        rt_loop::mark_rc_failsafe();
    }
}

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

pub fn probe_i2c_compass(
    i2c: &mut I2c<'static, Blocking, embassy_stm32::i2c::Master>,
) -> I2cCompassKind {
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
                    publish_ext_mag_priority(2,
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
                    publish_ext_mag_priority(2,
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
// 2. UART8 遥控接收任务（SBUS 100k 8E2 硬件反相自适应 + CRSF 420k + 摇杆解锁/模式切换）
// ============================================================================

#[derive(Copy, Clone, PartialEq, Eq)]
enum RcProbeProfile {
    SbusInverted,
    SbusNormal,
    Crsf,
}

impl RcProbeProfile {
    const fn mode_code(self) -> u8 {
        match self {
            Self::SbusInverted => 1,
            Self::SbusNormal => 2,
            Self::Crsf => 3,
        }
    }

    fn uart_config(self) -> UartConfig {
        let mut cfg = UartConfig::default();
        match self {
            Self::SbusInverted => {
                cfg.baudrate = 100_000;
                cfg.data_bits = DataBits::DataBits8;
                cfg.parity = Parity::ParityEven;
                cfg.stop_bits = StopBits::STOP2;
                cfg.invert_rx = true;
            }
            Self::SbusNormal => {
                cfg.baudrate = 100_000;
                cfg.data_bits = DataBits::DataBits8;
                cfg.parity = Parity::ParityEven;
                cfg.stop_bits = StopBits::STOP2;
                cfg.invert_rx = false;
            }
            Self::Crsf => {
                cfg.baudrate = 420_000;
                cfg.data_bits = DataBits::DataBits8;
                cfg.parity = Parity::ParityNone;
                cfg.stop_bits = StopBits::STOP1;
                cfg.invert_rx = false;
            }
        }
        cfg
    }
}

/// ArduPilot 标准 6 段飞行模式 PWM 区间（与 Mission Planner Flight Modes 页完全一致）
fn fltmode_slot(pwm_us: u16) -> u8 {
    if pwm_us <= 1230 {
        0
    } else if pwm_us <= 1360 {
        1
    } else if pwm_us <= 1490 {
        2
    } else if pwm_us <= 1620 {
        3
    } else if pwm_us <= 1749 {
        4
    } else {
        5
    }
}

#[embassy_executor::task]
pub async fn rc_uart8_task(mut rx: BufferedUartRx<'static>, rc_protocols: u16) {
    // 依据 ArduPilot RC_PROTOCOLS 构造探测序列（默认 1=ALL：优先 SBUS 反相 -> SBUS 正相 -> CRSF）
    let mut profiles = [RcProbeProfile::SbusInverted; 3];
    let mut profile_len = 0usize;
    let allow_all = (rc_protocols & 0x01) != 0;
    let allow_sbus = allow_all || (rc_protocols & (0x08 | 0x10)) != 0;
    let allow_crsf = allow_all || (rc_protocols & 0x200) != 0;
    if allow_sbus {
        profiles[profile_len] = RcProbeProfile::SbusInverted;
        profile_len += 1;
        profiles[profile_len] = RcProbeProfile::SbusNormal;
        profile_len += 1;
    }
    if allow_crsf {
        profiles[profile_len] = RcProbeProfile::Crsf;
        profile_len += 1;
    }
    if profile_len == 0 {
        profiles[0] = RcProbeProfile::SbusInverted;
        profiles[1] = RcProbeProfile::SbusNormal;
        profiles[2] = RcProbeProfile::Crsf;
        profile_len = 3;
    }

    let mut prof_idx: usize = 0;
    let mut active_prof = profiles[prof_idx];
    let _ = rx.set_config(&active_prof.uart_config());
    let mut locked = false;
    let mut probe_valid_streak: u8 = 0;
    let mut probe_started_at = Instant::now();
    let mut last_valid_at: Option<Instant> = None;

    let mut stick_handler = RcStickHandler::new();
    let mut crsf = CrsfParser::new();
    let mut sbus = SbusParser::new();
    let mut watchdog = RcFailsafeWatchdog::new(500_000);
    let mut buf = [0u8; 64];

    loop {
        match with_timeout(Duration::from_millis(100), rx.read(&mut buf)).await {
            Ok(Ok(n)) if n > 0 => {
                RC_RAW_BYTES.fetch_add(n as u32, Ordering::Relaxed);
                let now_inst = Instant::now();
                let now = TimestampUs(now_inst.as_micros());
                for &b in &buf[..n] {
                    let parsed = match active_prof {
                        RcProbeProfile::SbusInverted | RcProbeProfile::SbusNormal => {
                            sbus.feed_byte(b, now).map(|rc| (rc, sbus.channels_us()))
                        }
                        RcProbeProfile::Crsf => {
                            crsf.feed_byte(b, now).map(|rc| (rc, crsf.channels_us()))
                        }
                    };
                    if let Some((mut rc, ch_us)) = parsed {
                        if !locked {
                            probe_valid_streak = probe_valid_streak.saturating_add(1);
                            if probe_valid_streak >= 3 {
                                locked = true;
                            } else {
                                continue;
                            }
                        }
                        last_valid_at = Some(now_inst);
                        watchdog.feed(&rc);
                        let _ = watchdog.apply(&mut rc, now);
                        on_valid_rc_frame(
                            active_prof.mode_code(),
                            rc,
                            ch_us,
                            now_inst,
                            &mut stick_handler,
                        );
                    }
                }
            }
            _ => {}
        }

        let now_inst = Instant::now();
        check_shared_rc_failsafe(now_inst);

        // 未锁定时每 1200 ms 自动切换下一组极性/协议；已锁定但持续断联 > 10 s 后恢复扫描
        let should_rotate = if !locked {
            profile_len > 1
                && now_inst.saturating_duration_since(probe_started_at)
                    >= Duration::from_millis(1200)
        } else if let Some(last_ok) = last_valid_at {
            profile_len > 1
                && now_inst.saturating_duration_since(last_ok) >= Duration::from_secs(10)
        } else {
            false
        };

        if should_rotate {
            locked = false;
            probe_valid_streak = 0;
            if RC_LINK_MODE.load(Ordering::Relaxed) != 4 {
                RC_LINK_MODE.store(0, Ordering::Relaxed);
            }
            prof_idx = (prof_idx + 1) % profile_len;
            active_prof = profiles[prof_idx];
            sbus.reset();
            crsf.reset();
            let _ = rx.set_config(&active_prof.uart_config());
            let mut drain = [0u8; 64];
            let _ = with_timeout(Duration::from_millis(2), rx.read(&mut drain)).await;
            probe_started_at = Instant::now();
        }
    }
}

// ============================================================================
// 3. USART1 u-blox UBX GPS 任务（NAV-PVT / NAV-DOP -> ESKF & MAVLink）
// ============================================================================

/// IMU heater hysteresis on CUAV X7+ PA8. Invalid or over-temperature input
/// always forces the heater off.
#[embassy_executor::task]
pub async fn imu_heater_task(mut heater: Output<'static>) -> ! {
    heater.set_low();
    loop {
        let temp = rt_loop::read_snapshot().temp_c;
        if temp.is_finite() && temp <= 55.0 {
            if temp < 45.0 { heater.set_high(); }
            else if temp >= 45.5 { heater.set_low(); }
        } else {
            heater.set_low();
        }
        Timer::after(Duration::from_millis(100)).await;
    }
}

#[allow(dead_code)]
pub async fn gps_uart1_task(mut rx: BufferedUartRx<'static>) -> ! {
    let mut parser = UbxParser::new();
    let mut origin: Option<GeoOrigin> = None;
    let mut quality_fixes: u8 = 0;
    let mut buf = [0u8; 64];

    loop {
        match with_timeout(Duration::from_millis(250), rx.read(&mut buf)).await {
            Ok(Ok(n)) if n > 0 => {
                let now = TimestampUs(Instant::now().as_micros());
                for &b in &buf[..n] {
                    if let Some(UbxMessage::NavPvt(fix)) = parser.feed_byte(b, now) {
                        GPS_FRAMES_RX.fetch_add(1, Ordering::Relaxed);
                        let quality = fix.valid_fix && fix.fix_type >= 3 && fix.num_sv >= 6
                            && fix.h_acc_m > 0.0 && fix.h_acc_m <= 5.0 && fix.v_acc_m <= 10.0;
                        quality_fixes = if quality { quality_fixes.saturating_add(1) } else { 0 };
                        let local_ned = if quality && quality_fixes >= 5 {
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

/// 带发送端的 u-blox 配置任务。启动时下发 10 Hz NAV-PVT 配置，三秒无有效帧时重试。
#[embassy_executor::task]
pub async fn gps_uart1_task_with_tx(mut tx: BufferedUartTx<'static>, mut rx: BufferedUartRx<'static>) -> ! {
    let rate = encode_cfg_rate_10hz();
    let pvt = encode_cfg_msg_nav_pvt(1);
    let _ = tx.write_all(&rate).await;
    let _ = tx.write_all(&pvt).await;
    let mut parser = UbxParser::new();
    let mut buf = [0u8; 64];
    let mut last_valid = Instant::now();
    let mut last_config = Instant::now();
    let mut origin: Option<GeoOrigin> = None;
    let mut quality_fixes: u8 = 0;
    loop {
        match with_timeout(Duration::from_millis(250), rx.read(&mut buf)).await {
            Ok(Ok(n)) if n > 0 => {
                let now = TimestampUs(Instant::now().as_micros());
                for &b in &buf[..n] {
                    if let Some(UbxMessage::NavPvt(fix)) = parser.feed_byte(b, now) {
                        GPS_FRAMES_RX.fetch_add(1, Ordering::Relaxed);
                        let quality = fix.valid_fix && fix.fix_type >= 3 && fix.num_sv >= 6
                            && fix.h_acc_m > 0.0 && fix.h_acc_m <= 5.0 && fix.v_acc_m <= 10.0;
                        quality_fixes = if quality { quality_fixes.saturating_add(1) } else { 0 };
                        if quality { last_valid = Instant::now(); }
                        let local_ned = if quality && quality_fixes >= 5 {
                            let orig = *origin.get_or_insert(GeoOrigin::new(
                                fix.lat_deg_1e7, fix.lon_deg_1e7, fix.alt_msl_mm));
                            Some(orig.gnss_to_local_ned(&fix))
                        } else { None };
                        rt_loop::publish_gnss_fix(fix, local_ned);
                    }
                }
            }
            _ => {}
        }
        let now = Instant::now();
        if now.saturating_duration_since(last_valid) >= Duration::from_secs(3)
            && now.saturating_duration_since(last_config) >= Duration::from_secs(3)
        {
            let _ = tx.write_all(&rate).await;
            let _ = tx.write_all(&pvt).await;
            last_config = now;
        }
    }
}

#[embassy_executor::task]
pub async fn gps_ubx_task(rx: BufferedUartRx<'static>) -> ! {
    gps_uart1_task(rx).await;
}

// ============================================================================
// 4. FDCAN1 纯 no_std DroneCAN 节点任务（1 Mbps，1 Hz NodeStatus + 传感器监听）
// ============================================================================

#[embassy_executor::task]
pub async fn dronecan_task(can: Can<'static>) {
    let (mut tx, mut rx, _props) = can.split();
    let mut node = DroneCanNode::new(10);
    let mut origin: Option<GeoOrigin> = None;
    let mut quality_fixes: u8 = 0;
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
                if let Some(batt) = node.last_battery() {
                    if batt.rx_timestamp == now {
                        DRONECAN_BATTERY_VOLTAGE_MV.store((batt.voltage_v.max(0.0) * 1000.0) as u32, Ordering::Relaxed);
                        DRONECAN_BATTERY_CURRENT_MA.store((batt.current_a * 1000.0) as i32, Ordering::Relaxed);
                        DRONECAN_BATTERY_TIMESTAMP_US.store(now.as_u64() as u32, Ordering::Relaxed);
                        DRONECAN_BATTERY_HEALTH.store(batt.state_of_health_pct, Ordering::Relaxed);
                    }
                }

                // 若收到外部 DroneCAN 磁罗盘或 GNSS Fix2，实时馈入估计器
                if let Some(mag) = node.last_mag() {
                    if mag.rx_timestamp == now {
                        let ut = mag.magnetic_field_ut();
                        publish_ext_mag_priority(3,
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
                        quality_fixes = quality_fixes.saturating_add(1);
                        if quality_fixes < 5 { continue; }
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
        FlightMode::Circle => "CIRCLE",
        FlightMode::Drift => "DRIFT",
        FlightMode::Sport => "SPORT",
        FlightMode::AutoTune => "AUTOTUNE",
        FlightMode::PosHold => "POSHOLD",
        FlightMode::Brake => "BRAKE",
        FlightMode::Throw => "THROW",
        FlightMode::GuidedNoGps => "GUIDED_NOGPS",
        FlightMode::SmartRtl => "SMART_RTL",
        FlightMode::FlowHold => "FLOWHOLD",
        FlightMode::Follow => "FOLLOW",
        FlightMode::ZigZag => "ZIGZAG",
        FlightMode::SystemId => "SYSTEMID",
        FlightMode::Autorotate => "AUTOROTATE",
        FlightMode::Turtle => "TURTLE",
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
            voltage_v: if pwr.batt_healthy {
                pwr.batt_voltage_v
            } else {
                pwr.vdd_5v_v
            },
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
                att_b2n: rp_math::Quat::from_wxyz_normalized(
                    snap.attitude_wxyz[0],
                    snap.attitude_wxyz[1],
                    snap.attitude_wxyz[2],
                    snap.attitude_wxyz[3],
                ),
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
            wind_ne_mps: [0.0; 2],
            rangefinder_m: 0.0,
            adsb_threat_level: 0,
        };

        let mut out_cmd: Option<ScriptCommand> = None;
        let budget = params.scr_vm_i_count.clamp(100, 100_000);
        let outcome = vm.step(&read_snap, budget, &mut out_cmd);

        WASM_STEPS.store(vm.step_count(), Ordering::Relaxed);
        WASM_LAST_FUEL.store(vm.last_fuel_used(), Ordering::Relaxed);
        WASM_FAULTS.store(vm.fault_count(), Ordering::Relaxed);

        if let Some(cmd) = out_cmd {
            match cmd {
                ScriptCommand::SetAuxServo {
                    channel: _,
                    normalized,
                } => {
                    WASM_SERVO_MILLE.store((normalized * 1000.0) as i32, Ordering::Relaxed);
                }
                ScriptCommand::RequestModeSwitch(mode) => {
                    rt_loop::request_mode_switch(mode);
                }
                ScriptCommand::SendStatusText { .. } => {}
                ScriptCommand::SetNavTargetNed {
                    north_m,
                    east_m,
                    down_m,
                } => {
                    rt_loop::request_guided_target_ned([north_m, east_m, down_m]);
                    rt_loop::request_mode_switch(FlightMode::Guided);
                }
                ScriptCommand::SetAttitudeQuat { q_wxyz, thrust } => {
                    rt_loop::request_guided_attitude(rt_loop::GuidedAttitudeCommand {
                        target_att: rp_math::Quat::from_wxyz_normalized(
                            q_wxyz[0], q_wxyz[1], q_wxyz[2], q_wxyz[3],
                        ),
                        collective_thrust: thrust,
                        attitude_mode: rp_control::AttitudeControlMode::GeometricSo3,
                    });
                }
                ScriptCommand::SetGimbalQuat { .. } => {}
                ScriptCommand::CameraTrigger => {}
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


