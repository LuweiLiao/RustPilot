//! CUAV X7+ 硬实时 1 kHz 抢占式控制环（三冗余 IMU 投票 + 15 态 ESKF + MS5611 气压 + RM3100 罗盘 + 安全 PWM）。
//!
//! ## 中断优先级分层（STM32H743 4-bit NVIC: `P0` 最高 .. `P15` 最低）
//! - `P0` (`TIM2`): Embassy 微秒级单调时钟与 `Ticker` 唤醒源
//! - `P2` (`TIM7` `InterruptExecutor`): **1 kHz 硬实时采样、三冗余投票、ESKF 估计、PID/分配与 PWM 输出**
//! - `P6` (`OTG_FS`): USB 全速中断
//! - `P8` (`SDMMC1`): SD 卡 4-bit IDMA 中断
//! - Thread Mode (最低): USB MAVLink/MAVFTP、次级终端、UART7 日志、FRAM 参数持久化、SD/RAM 黑匣子落盘、RGB 灯语

use core::cell::Cell;
use core::fmt::Write as FmtWrite;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_executor::{InterruptExecutor, SendSpawner};
use embassy_futures::yield_now;
use embassy_stm32::gpio::Output;
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::mode::Blocking;
use embassy_stm32::spi::mode::Master;
use embassy_stm32::spi::Spi;
use embassy_stm32::usart::Uart;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker};
use heapless::String;

use rp_bus::{BatteryStatus, ImuSample, RcInput, TimestampUs};
use rp_control::{
    ActuatorFeedback, AllocationStatus, AttitudeRateSetpoint, CascadedPidController,
    ControlAllocator, InnerLoopController, QuadXAllocator,
};
use rp_drivers::ms5611::{
    self, Ms5611Prom, CMD_ADC_READ, CMD_CONVERT_D1_4096, CMD_CONVERT_D2_4096,
    STANDARD_SEA_LEVEL_PA,
};
use rp_drivers::{icm20689, icm42688p, rm3100, SensorRotation};
use rp_estimator::{EskfConfig, EskfCore, ImuFrontend, MultiImuVoter, StateEstimator, VoterConfig};
use rp_flight_core::{Armed, Disarmed, FailsafeAction, FailsafeArbiter, SafetyOutputStage};
use rp_math::{wrap_pi, BodyFrd, EulerRpy, Mps2, RadPerSec, Vec3};
use rp_params::CoreParams;

use crate::pwm::X7PwmOutputs;

// ============================================================================
// 硬实时调度参数与中断优先级表
// ============================================================================

pub const RT_PERIOD_US: u64 = 1_000;
pub const RT_FREQ_HZ: f32 = 1_000.0;
pub const RT_DT_S: f32 = 0.001;

pub const PRIO_TIME_DRIVER: Priority = Priority::P0;
pub const PRIO_RT_LOOP: Priority = Priority::P2;
pub const PRIO_USB_OTG: Priority = Priority::P6;
pub const PRIO_SDMMC: Priority = Priority::P8;

const MAX_TILT_RAD: f32 = 0.61;
const MAX_YAW_RATE_RAD_S: f32 = 2.1;

const BIPOLAR_SERVO_MASK: [bool; 16] = [
    false, false, false, false, true, true, true, true, false, false, false, false, false, false,
    false, false,
];

// ============================================================================
// P2 抢占式 InterruptExecutor（绑定空闲基本定时器中断 `TIM7`）
// ============================================================================

pub static RT_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
#[allow(non_snake_case)]
fn TIM7() {
    // Safety: 仅在 TIM7 中断向量中调用，且 `start_rt_executor()` 已完成优先级配置与初始化。
    unsafe {
        RT_EXECUTOR.on_interrupt();
    }
}

pub fn configure_irq_priorities() {
    interrupt::TIM2.set_priority(PRIO_TIME_DRIVER);
    interrupt::TIM7.set_priority(PRIO_RT_LOOP);
    interrupt::OTG_FS.set_priority(PRIO_USB_OTG);
    interrupt::SDMMC1.set_priority(PRIO_SDMMC);
}

pub fn start_rt_executor() -> SendSpawner {
    configure_irq_priorities();
    RT_EXECUTOR.start(interrupt::TIM7)
}

// ============================================================================
// 跨优先级无阻塞快照、控制输入、参数热更新与黑匣子采样通道
// ============================================================================

/// 传感器硬件集合（上电自检通过后移交 P2 硬实时 1 kHz 环独占）
pub struct RtSensors {
    pub spi4: Spi<'static, Blocking, Master>,
    pub cs_icm42688: Output<'static>,
    pub cs_ms5611_imu: Output<'static>,
    pub icm42688_ok: bool,
    pub baro_prom: Ms5611Prom,
    pub baro_ok: bool,

    pub spi1: Spi<'static, Blocking, Master>,
    pub cs_icm20689_1: Output<'static>,
    pub cs_rm3100: Output<'static>,
    pub icm20689_1_ok: bool,
    pub rm3100_ok: bool,

    pub spi6: Spi<'static, Blocking, Master>,
    pub cs_icm20689_2: Output<'static>,
    pub icm20689_2_ok: bool,
}

/// 硬实时控制环发布的最新遥测与性能快照（纯 `Copy`，跨优先级拷贝 < 0.3 μs）
#[derive(Copy, Clone, Debug, Default)]
pub struct RtSnapshot {
    pub timestamp_us: u64,
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub alt_m: f32,
    pub pressure_pa: f32,
    pub baro_temp_c: f32,
    pub gyro_rad_s: [f32; 3],
    pub accel_mps2: [f32; 3],
    pub mag_mgauss: [i16; 3],
    pub temp_c: f32,
    pub loop_count: u32,
    pub active_imu: u8,
    pub imu_healthy_mask: u8,
    pub baro_ok: bool,
    pub mag_ok: bool,
    pub imu_healthy: bool,
    pub armed: bool,
    pub max_jitter_us: u32,
    #[allow(dead_code)]
    pub last_exec_us: u32,
    pub max_exec_us: u32,
    pub pwm_us: [u16; 8],
}

/// 低优先级任务向 1 kHz 环注入的遥控与解锁/急停请求
#[derive(Copy, Clone, Debug)]
pub struct RtControlInput {
    pub rc: RcInput,
    pub battery: BatteryStatus,
    pub arm_request: bool,
    pub emergency_stop: bool,
}

impl Default for RtControlInput {
    fn default() -> Self {
        Self {
            rc: RcInput {
                timestamp: TimestampUs(0),
                roll: 0.0,
                pitch: 0.0,
                yaw: 0.0,
                throttle: 0.0,
                aux: [0.0; 12],
                failsafe: true,
                link_quality: 0,
            },
            battery: BatteryStatus {
                timestamp: TimestampUs(0),
                voltage_v: 0.0,
                current_a: 0.0,
                remaining_pct: 0,
                healthy: false,
            },
            arm_request: false,
            emergency_stop: false,
        }
    }
}

/// 1 kHz 控制环以 50 Hz 无阻塞推给低优先级黑匣子任务的原始记录
#[derive(Copy, Clone, Debug, Default)]
pub struct BlackboxSample {
    pub time_us: u64,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub alt_m: f32,
    pub pressure_pa: f32,
    pub baro_temp_cdeg: i16,
    pub mag_mgauss: [i16; 3],
    pub active_imu: u8,
    pub pwm_us: [u16; 16],
}

/// 1 Hz 非阻塞结构化串口诊断记录
#[derive(Copy, Clone, Debug, Default)]
#[allow(dead_code)]
pub struct DiagRecord {
    pub uptime_s: u32,
    pub loop_count: u32,
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub alt_m: f32,
    pub pressure_pa: f32,
    pub temp_c: f32,
    pub active_imu: u8,
    pub imu_healthy_mask: u8,
    pub max_jitter_us: u32,
    pub max_exec_us: u32,
    pub pwm_us: [u16; 8],
    pub armed: bool,
    pub usb_connected: bool,
    pub dropped_count: u32,
}

static RT_SNAPSHOT: CriticalSectionMutex<Cell<RtSnapshot>> = CriticalSectionMutex::new(Cell::new(
    RtSnapshot {
        timestamp_us: 0,
        roll_rad: 0.0,
        pitch_rad: 0.0,
        yaw_rad: 0.0,
        alt_m: 0.0,
        pressure_pa: 101_325.0,
        baro_temp_c: 25.0,
        gyro_rad_s: [0.0; 3],
        accel_mps2: [0.0; 3],
        mag_mgauss: [0; 3],
        temp_c: 0.0,
        loop_count: 0,
        active_imu: 0,
        imu_healthy_mask: 0,
        baro_ok: false,
        mag_ok: false,
        imu_healthy: false,
        armed: false,
        max_jitter_us: 0,
        last_exec_us: 0,
        max_exec_us: 0,
        pwm_us: [1000, 1000, 1000, 1000, 1500, 1500, 1500, 1500],
    },
));

static RT_CONTROL_INPUT: CriticalSectionMutex<Cell<RtControlInput>> =
    CriticalSectionMutex::new(Cell::new(RtControlInput {
        rc: RcInput {
            timestamp: TimestampUs(0),
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
            throttle: 0.0,
            aux: [0.0; 12],
            failsafe: true,
            link_quality: 0,
        },
        battery: BatteryStatus {
            timestamp: TimestampUs(0),
            voltage_v: 0.0,
            current_a: 0.0,
            remaining_pct: 0,
            healthy: false,
        },
        arm_request: false,
        emergency_stop: false,
    }));

static PARAM_UPDATE_SIGNAL: Signal<CriticalSectionRawMutex, CoreParams> = Signal::new();
static DIAG_CHANNEL: Channel<CriticalSectionRawMutex, DiagRecord, 4> = Channel::new();
static LOG_CHANNEL: Channel<CriticalSectionRawMutex, BlackboxSample, 16> = Channel::new();
static DIAG_DROPPED: AtomicU32 = AtomicU32::new(0);
static LOG_DROPPED: AtomicU32 = AtomicU32::new(0);
static USB_CONNECTED_HINT: AtomicBool = AtomicBool::new(false);

#[inline]
pub fn publish_snapshot(snap: RtSnapshot) {
    RT_SNAPSHOT.lock(|cell| cell.set(snap));
}

#[inline]
pub fn read_snapshot() -> RtSnapshot {
    RT_SNAPSHOT.lock(|cell| cell.get())
}

#[inline]
pub fn publish_control_input(input: RtControlInput) {
    RT_CONTROL_INPUT.lock(|cell| cell.set(input));
}

#[inline]
pub fn read_control_input() -> RtControlInput {
    RT_CONTROL_INPUT.lock(|cell| cell.get())
}

#[inline]
pub fn notify_param_update(params: CoreParams) {
    PARAM_UPDATE_SIGNAL.signal(params);
}

#[inline]
pub fn poll_param_update() -> Option<CoreParams> {
    PARAM_UPDATE_SIGNAL.try_take()
}

#[inline]
pub fn set_usb_connected_hint(connected: bool) {
    USB_CONNECTED_HINT.store(connected, Ordering::Relaxed);
}

#[inline]
pub fn is_usb_connected_hint() -> bool {
    USB_CONNECTED_HINT.load(Ordering::Relaxed)
}

#[inline]
pub fn try_push_diag(mut rec: DiagRecord) -> bool {
    rec.dropped_count = DIAG_DROPPED.load(Ordering::Relaxed);
    if DIAG_CHANNEL.try_send(rec).is_ok() {
        true
    } else {
        DIAG_DROPPED.fetch_add(1, Ordering::Relaxed);
        false
    }
}

pub async fn recv_diag() -> DiagRecord {
    DIAG_CHANNEL.receive().await
}

#[inline]
pub fn try_push_blackbox(sample: BlackboxSample) -> bool {
    if LOG_CHANNEL.try_send(sample).is_ok() {
        true
    } else {
        LOG_DROPPED.fetch_add(1, Ordering::Relaxed);
        false
    }
}

pub async fn recv_blackbox() -> BlackboxSample {
    LOG_CHANNEL.receive().await
}

pub fn format_diag_line(rec: &DiagRecord, out: &mut String<256>) {
    out.clear();
    let rad2deg = 180.0 / core::f32::consts::PI;
    let _ = writeln!(
        out,
        "[X7+ {}s] R={:+.2} P={:+.2} Y={:+.2}deg alt={:+.2}m P={:.1}hPa | imu={} mask={:03b} T={:.1}C | arm={} M1={} | jit={}us exec={}us\r",
        rec.uptime_s,
        rec.roll_rad * rad2deg,
        rec.pitch_rad * rad2deg,
        rec.yaw_rad * rad2deg,
        rec.alt_m,
        rec.pressure_pa * 0.01,
        rec.active_imu,
        rec.imu_healthy_mask,
        rec.temp_c,
        rec.armed as u8,
        rec.pwm_us[0],
        rec.max_jitter_us,
        rec.max_exec_us,
    );
}

#[embassy_executor::task]
pub async fn diag_uart_task(mut uart: Uart<'static, Blocking>) {
    let mut line: String<256> = String::new();
    loop {
        let rec = recv_diag().await;
        format_diag_line(&rec, &mut line);
        for chunk in line.as_bytes().chunks(16) {
            let _ = uart.blocking_write(chunk);
            yield_now().await;
        }
    }
}

// ============================================================================
// SPI 寄存器读写内联辅助（1 kHz 硬实时热路径）
// ============================================================================

#[inline(always)]
fn spi_read_burst(
    spi: &mut Spi<'_, Blocking, Master>,
    cs: &mut Output<'_>,
    start_reg: u8,
    buf: &mut [u8],
) {
    buf[0] = start_reg | 0x80;
    buf[1..].fill(0);
    cs.set_low();
    let _ = spi.blocking_transfer_in_place(buf);
    cs.set_high();
}

#[inline(always)]
fn spi_read_u8(spi: &mut Spi<'_, Blocking, Master>, cs: &mut Output<'_>, reg: u8) -> u8 {
    let mut buf = [reg | 0x80, 0x00];
    cs.set_low();
    let _ = spi.blocking_transfer_in_place(&mut buf);
    cs.set_high();
    buf[1]
}

#[inline(always)]
fn ms5611_cmd(spi: &mut Spi<'_, Blocking, Master>, cs: &mut Output<'_>, cmd: u8) {
    let buf = [cmd];
    cs.set_low();
    let _ = spi.blocking_write(&buf);
    cs.set_high();
}

#[inline(always)]
fn ms5611_read_adc24(spi: &mut Spi<'_, Blocking, Master>, cs: &mut Output<'_>) -> u32 {
    let mut buf = [CMD_ADC_READ, 0, 0, 0];
    cs.set_low();
    let _ = spi.blocking_transfer_in_place(&mut buf);
    cs.set_high();
    ((buf[1] as u32) << 16) | ((buf[2] as u32) << 8) | (buf[3] as u32)
}

enum ArmStage {
    Disarmed(SafetyOutputStage<Disarmed>),
    Armed(SafetyOutputStage<Armed>),
}

/// 1 kHz 硬实时主任务（运行在 P2 `TIM7` `InterruptExecutor` 上，硬件抢占 USB/UART/FRAM/SD）
#[embassy_executor::task]
pub async fn rt_control_loop_task(
    mut sensors: RtSensors,
    mut pwm: X7PwmOutputs<'static>,
    initial_params: CoreParams,
) {
    let mut params = initial_params;
    let mut voter = MultiImuVoter::new(VoterConfig::default());
    let mut imu_front = ImuFrontend::new(RT_FREQ_HZ, params.gyro_lpf_hz, 20.0);
    let mut eskf = EskfCore::new(EskfConfig::default());
    let mut pid = CascadedPidController::new();
    let mut allocator = QuadXAllocator;
    let mut failsafe = FailsafeArbiter::default();
    let mut arm_stage = ArmStage::Disarmed(SafetyOutputStage::new_disarmed());
    let mut prev_sat = AllocationStatus::default();
    let mut yaw_setpoint: f32 = 0.0;

    pwm.force_disarmed_safe();

    // MS5611 非阻塞 50 Hz 交替采样状态（D1 10ms + D2 10ms = 20ms）
    let mut baro_d1_adc: u32 = 0;
    let mut baro_pressure_pa: f32 = STANDARD_SEA_LEVEL_PA;
    let mut baro_temp_c: f32 = 25.0;
    let mut baro_alt_ref_m: Option<f32> = None;
    let mut mag_mgauss: [i16; 3] = [0; 3];

    if sensors.baro_ok {
        ms5611_cmd(&mut sensors.spi4, &mut sensors.cs_ms5611_imu, CMD_CONVERT_D1_4096);
    }

    let mut ticker = Ticker::every(Duration::from_micros(RT_PERIOD_US));
    let mut last_tick_us = Instant::now().as_micros();
    let mut window_max_jitter_us: u32 = 0;
    let mut window_max_exec_us: u32 = 0;
    let mut loop_count: u32 = 0;
    let mut raw15 = [0u8; 15];
    let mut mag10 = [0u8; 10];

    loop {
        ticker.next().await;
        let tick_start_us = Instant::now().as_micros();
        let dt_us = tick_start_us.saturating_sub(last_tick_us);
        last_tick_us = tick_start_us;

        let jitter_us = dt_us.abs_diff(RT_PERIOD_US) as u32;
        if loop_count > 20 && jitter_us > window_max_jitter_us {
            window_max_jitter_us = jitter_us;
        }
        loop_count = loop_count.wrapping_add(1);

        // 1. 零等待拉取参数热更新
        if let Some(new_params) = poll_param_update() {
            let lpf_diff = new_params.gyro_lpf_hz - params.gyro_lpf_hz;
            if lpf_diff > 0.1 || lpf_diff < -0.1 {
                imu_front = ImuFrontend::new(RT_FREQ_HZ, new_params.gyro_lpf_hz, 20.0);
            }
            params = new_params;
        }

        let now_ts = TimestampUs(tick_start_us);

        // 2. 三冗余 IMU 确定性采集（ICM-42688-P + ICM-20689 #1 + ICM-20689 #2）
        if sensors.icm42688_ok {
            spi_read_burst(
                &mut sensors.spi4,
                &mut sensors.cs_icm42688,
                icm42688p::REG_TEMP_DATA1,
                &mut raw15,
            );
            let raw14: &[u8; 14] = raw15[1..15].try_into().unwrap();
            let (temp_c, gyro, accel, clipped) =
                icm42688p::parse_burst_14(raw14, SensorRotation::Pitch180Yaw270);
            voter.push_sample(ImuSample {
                imu_id: 0,
                sample_time: now_ts,
                gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
                accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
                temp_c,
                accel_clipped: clipped,
            });
        }

        if sensors.icm20689_1_ok {
            spi_read_burst(
                &mut sensors.spi1,
                &mut sensors.cs_icm20689_1,
                icm20689::REG_ACCEL_XOUT_H,
                &mut raw15,
            );
            let raw14: &[u8; 14] = raw15[1..15].try_into().unwrap();
            // ArduPilot Invensense 驱动内置 (+Y, +X, -Z) 等价于 SensorRotation::Pitch180Yaw270
            let (temp_c, gyro, accel, clipped) =
                icm20689::parse_burst_14(raw14, SensorRotation::Pitch180Yaw270);
            voter.push_sample(ImuSample {
                imu_id: 1,
                sample_time: now_ts,
                gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
                accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
                temp_c,
                accel_clipped: clipped,
            });
        }

        if sensors.icm20689_2_ok {
            spi_read_burst(
                &mut sensors.spi6,
                &mut sensors.cs_icm20689_2,
                icm20689::REG_ACCEL_XOUT_H,
                &mut raw15,
            );
            let raw14: &[u8; 14] = raw15[1..15].try_into().unwrap();
            // 同理，板载第 2 颗 ICM-20689 亦对齐 (+Y, +X, -Z) = Pitch180Yaw270
            let (temp_c, gyro, accel, clipped) =
                icm20689::parse_burst_14(raw14, SensorRotation::Pitch180Yaw270);
            voter.push_sample(ImuSample {
                imu_id: 2,
                sample_time: now_ts,
                gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
                accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
                temp_c,
                accel_clipped: clipped,
            });
        }

        // 3. 三冗余投票 -> 前端低通滤波 -> 15 态 ESKF 预测
        let voted = voter.vote(now_ts);
        let filt = imu_front.process(&voted.sample, RT_DT_S);
        let mut state = eskf.update_imu(&filt, RT_DT_S);
        state.attitude_healthy = state.attitude_healthy && (voted.healthy_mask != 0);

        // 4. 50 Hz 非阻塞 MS5611 气压融合（10ms 读 D1 启 D2，20ms 读 D2 算二阶温补气压并启 D1）
        if sensors.baro_ok {
            match loop_count % 20 {
                10 => {
                    baro_d1_adc = ms5611_read_adc24(&mut sensors.spi4, &mut sensors.cs_ms5611_imu);
                    ms5611_cmd(&mut sensors.spi4, &mut sensors.cs_ms5611_imu, CMD_CONVERT_D2_4096);
                }
                0 => {
                    let d2_adc = ms5611_read_adc24(&mut sensors.spi4, &mut sensors.cs_ms5611_imu);
                    ms5611_cmd(&mut sensors.spi4, &mut sensors.cs_ms5611_imu, CMD_CONVERT_D1_4096);
                    if baro_d1_adc > 0 && d2_adc > 0 {
                        let r = sensors.baro_prom.compensate(baro_d1_adc, d2_adc);
                        if r.pressure_pa > 20_000.0 && r.pressure_pa < 130_000.0 {
                            baro_pressure_pa = r.pressure_pa;
                            baro_temp_c = r.temp_c;
                            let raw_alt_m =
                                ms5611::pressure_to_altitude_m(r.pressure_pa, STANDARD_SEA_LEVEL_PA);
                            let base = *baro_alt_ref_m.get_or_insert(raw_alt_m);
                            let rel_alt_m = raw_alt_m - base;
                            let _ = eskf.fuse_baro(rel_alt_m, 0.25);
                        }
                    }
                }
                _ => {}
            }
        }

        // 5. 50 Hz 轮询 RM3100 磁罗盘并融合航向（错峰在 % 20 == 5 拍）
        if sensors.rm3100_ok && (loop_count % 20 == 5) {
            let st = spi_read_u8(&mut sensors.spi1, &mut sensors.cs_rm3100, rm3100::REG_STATUS);
            if (st & rm3100::STATUS_DRDY_BIT) != 0 {
                spi_read_burst(
                    &mut sensors.spi1,
                    &mut sensors.cs_rm3100,
                    rm3100::REG_MX2,
                    &mut mag10,
                );
                let raw9: &[u8; 9] = mag10[1..10].try_into().unwrap();
                let mag_ut = rm3100::parse_raw_9_ut(
                    raw9,
                    rm3100::DEFAULT_CYCLE_COUNT,
                    SensorRotation::None,
                );
                let mg = rm3100::parse_raw_9_mgauss(
                    raw9,
                    rm3100::DEFAULT_CYCLE_COUNT,
                    SensorRotation::None,
                );
                mag_mgauss = [mg[0] as i16, mg[1] as i16, mg[2] as i16];
                let _ = eskf.fuse_mag(mag_ut, 0.0, 0.04);
            }
        }

        let EulerRpy { roll, pitch, yaw } = state.att_b2n.to_euler();
        let alt_m = eskf.altitude_m();

        // 6. 安全状态机（Type-State 解锁门禁 + Failsafe + 级联 PID + QuadX 分配）
        let ctrl_in = read_control_input();
        let fs_action = failsafe.evaluate(
            &state,
            &ctrl_in.battery,
            &ctrl_in.rc,
            &params,
            ctrl_in.emergency_stop,
        );

        let (next_stage, act_cmd) = match arm_stage {
            ArmStage::Disarmed(stage) => {
                yaw_setpoint = yaw;
                if ctrl_in.arm_request && !ctrl_in.emergency_stop {
                    match stage.try_arm(
                        &state,
                        &ctrl_in.battery,
                        &ctrl_in.rc,
                        &params,
                        ctrl_in.emergency_stop,
                    ) {
                        Ok(armed_stage) => {
                            pid.reset();
                            prev_sat = AllocationStatus::default();
                            let cmd = armed_stage.build_armed_frame(
                                now_ts,
                                &[0.0; 16],
                                &BIPOLAR_SERVO_MASK,
                            );
                            (ArmStage::Armed(armed_stage), cmd)
                        }
                        Err((still_disarmed, _flags)) => {
                            let cmd = still_disarmed.safe_disarmed_frame(now_ts);
                            (ArmStage::Disarmed(still_disarmed), cmd)
                        }
                    }
                } else {
                    let cmd = stage.safe_disarmed_frame(now_ts);
                    (ArmStage::Disarmed(stage), cmd)
                }
            }
            ArmStage::Armed(stage) => {
                if !ctrl_in.arm_request
                    || ctrl_in.emergency_stop
                    || matches!(fs_action, FailsafeAction::DisarmKill)
                {
                    let disarmed = stage.disarm();
                    pid.reset();
                    prev_sat = AllocationStatus::default();
                    let cmd = disarmed.safe_disarmed_frame(now_ts);
                    (ArmStage::Disarmed(disarmed), cmd)
                } else {
                    let yaw_rate_cmd = ctrl_in.rc.yaw * MAX_YAW_RATE_RAD_S;
                    yaw_setpoint = wrap_pi(yaw_setpoint + yaw_rate_cmd * RT_DT_S);
                    let sp = AttitudeRateSetpoint {
                        target_euler: EulerRpy {
                            roll: ctrl_in.rc.roll * MAX_TILT_RAD,
                            pitch: ctrl_in.rc.pitch * MAX_TILT_RAD,
                            yaw: yaw_setpoint,
                        },
                        target_rate_ff: [0.0, 0.0, yaw_rate_cmd],
                        collective_thrust: ctrl_in.rc.throttle,
                        forward_thrust: 0.0,
                        tilt_angle_rad: 0.0,
                    };
                    let wrench = pid.update(RT_DT_S, &sp, &state, &filt, &params, prev_sat);
                    let mut norm_out = [0.0f32; 16];
                    prev_sat =
                        allocator.allocate(&wrench, &ActuatorFeedback::default(), &mut norm_out);
                    let cmd = stage.build_armed_frame(now_ts, &norm_out, &BIPOLAR_SERVO_MASK);
                    (ArmStage::Armed(stage), cmd)
                }
            }
        };
        arm_stage = next_stage;

        // 7. 硬件 PWM 输出（未解锁时二次强制 1000/1500 us）
        pwm.apply_command(&act_cmd);
        let applied_pwm = pwm.last_applied_us();

        let exec_us = Instant::now().as_micros().saturating_sub(tick_start_us) as u32;
        if exec_us > window_max_exec_us {
            window_max_exec_us = exec_us;
        }

        // 8. 100 Hz 发布极短临界区快照供 MAVLink / Console 零等待读取
        if loop_count % 10 == 0 {
            publish_snapshot(RtSnapshot {
                timestamp_us: tick_start_us,
                roll_rad: roll,
                pitch_rad: pitch,
                yaw_rad: yaw,
                alt_m,
                pressure_pa: baro_pressure_pa,
                baro_temp_c,
                gyro_rad_s: state.gyro_body.raw,
                accel_mps2: filt.accel.raw,
                mag_mgauss,
                temp_c: voted.sample.temp_c,
                loop_count,
                active_imu: voted.active_imu,
                imu_healthy_mask: voted.healthy_mask,
                baro_ok: sensors.baro_ok,
                mag_ok: sensors.rm3100_ok,
                imu_healthy: state.attitude_healthy,
                armed: act_cmd.armed,
                max_jitter_us: window_max_jitter_us,
                last_exec_us: exec_us,
                max_exec_us: window_max_exec_us,
                pwm_us: applied_pwm,
            });
        }

        // 9. 50 Hz 无阻塞推给低优先级黑匣子任务写 DataFlash .bin
        if loop_count % 20 == 2 {
            let rad2deg = 180.0 / core::f32::consts::PI;
            let mut pwm16 = [1000u16; 16];
            pwm16[..8].copy_from_slice(&applied_pwm);
            let _ = try_push_blackbox(BlackboxSample {
                time_us: tick_start_us,
                roll_deg: roll * rad2deg,
                pitch_deg: pitch * rad2deg,
                yaw_deg: yaw * rad2deg,
                gyro: filt.gyro.raw,
                accel: filt.accel.raw,
                alt_m,
                pressure_pa: baro_pressure_pa,
                baro_temp_cdeg: (baro_temp_c * 100.0) as i16,
                mag_mgauss,
                active_imu: voted.active_imu,
                pwm_us: pwm16,
            });
        }

        // 10. 1 Hz 投递结构化诊断记录给低优先级 UART7 任务
        if loop_count % 1000 == 0 {
            let _ = try_push_diag(DiagRecord {
                uptime_s: loop_count / 1000,
                loop_count,
                roll_rad: roll,
                pitch_rad: pitch,
                yaw_rad: yaw,
                alt_m,
                pressure_pa: baro_pressure_pa,
                temp_c: voted.sample.temp_c,
                active_imu: voted.active_imu,
                imu_healthy_mask: voted.healthy_mask,
                max_jitter_us: window_max_jitter_us,
                max_exec_us: window_max_exec_us,
                pwm_us: applied_pwm,
                armed: act_cmd.armed,
                usb_connected: is_usb_connected_hint(),
                dropped_count: 0,
            });
            window_max_jitter_us = 0;
            window_max_exec_us = 0;
        }
    }
}
