//! 遥控接收：UART8 协议自适应（SBUS 反相/正相、CRSF）、摇杆逻辑、链路 Failsafe 与 PB4 RCIN。

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_stm32::usart::{BufferedUartRx, Config as UartConfig, DataBits, Parity, StopBits};
use embassy_stm32::{pac, peripherals, Peri};
use embassy_time::{with_timeout, Duration, Instant, Timer};
use embedded_io_async::Read as AsyncRead;
use rp_bus::{RcInput, TimestampUs};
use rp_hal_stm32::rcin_tim3_dma::{RcinTim3DmaCapture, PB4_BYTES_RX, PB4_SBUS_FRAMES};
use rp_protocols::rc::{CrsfParser, RcFailsafeWatchdog, SbusParser, SoftSerialSbusDecoder};
use rp_protocols::RcReceiverParser;
use rp_runtime::rc::{apply_rc_calibration, decode_rc_options, RcSwitchEvents};

use super::{RC_FAILSAFE_ACTIVE, RC_FRAMES_RX, RC_LINK_MODE, RC_RAW_BYTES};
use crate::rt_loop;

/// 最近一次任意入口（PB4 RCIN 或 UART8）收到非 Failsafe 合法 RC 帧的启动毫秒数（0 表示尚未收到）
static RC_LAST_VALID_MS: AtomicU32 = AtomicU32::new(0);

pub fn rc_link_mode_str() -> &'static str {
    match RC_LINK_MODE.load(Ordering::Relaxed) {
        1 => "SBUS_INV",
        2 => "SBUS_NORM",
        3 => "CRSF",
        4 => "PB4_SBUS",
        _ => "WAIT",
    }
}

pub fn mark_rc_valid_now() {
    RC_LAST_VALID_MS.store(
        (Instant::now().as_millis() as u32).max(1),
        Ordering::Release,
    );
    RC_FAILSAFE_ACTIVE.store(false, Ordering::Release);
}

pub struct RcStickHandler {
    machine: rp_runtime::rc::RcStickStateMachine,
}

impl RcStickHandler {
    pub const fn new() -> Self {
        Self {
            machine: rp_runtime::rc::RcStickStateMachine::new(),
        }
    }

    #[allow(dead_code)]
    pub fn switch_events(&self) -> RcSwitchEvents {
        let input = rt_loop::read_control_input();
        decode_rc_options(
            &[41, 31, 32, 0, 0, 0, 0, 0],
            &input.rc_channels_us,
            input.rc.failsafe,
        )
    }

    pub fn update(&mut self, rc: &rp_bus::RcInput, ch_us: &[u16; 16], now_inst: Instant) {
        let params = rt_loop::read_current_params();
        let snap = rt_loop::read_snapshot();
        let actions = self.machine.update(
            rc,
            ch_us,
            &params,
            snap.vehicle_class,
            snap.safety_engaged,
            now_inst.as_micros(),
        );
        if let Some(active) = actions.emergency_stop {
            rt_loop::set_emergency_stop(active);
        }
        if let Some(arm) = actions.arm_request {
            rt_loop::set_arm_request(arm);
        }
        if let Some(mode) = actions.mode_switch {
            rt_loop::request_mode_switch(mode);
        }
    }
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

/// PB4 解出一帧后的处理：计数、过看门狗，再走与 UART8 相同的入口。
fn on_pb4_frame(
    mut rc: RcInput,
    ch_us: [u16; 16],
    now_inst: Instant,
    watchdog: &mut RcFailsafeWatchdog,
    stick_handler: &mut RcStickHandler,
) {
    PB4_SBUS_FRAMES.fetch_add(1, Ordering::Relaxed);
    watchdog.feed(&rc);
    let _ = watchdog.apply(&mut rc, TimestampUs(now_inst.as_micros()));
    on_valid_rc_frame(4, rc, ch_us, now_inst, stick_handler);
}

/// `PB4 RCIN`（TIM3 双边沿捕获 + DMA2 环形缓冲，零中断）软件串口 SBUS 解码，每 2 ms 批处理。
/// [`SoftSerialSbusDecoder`] 自行识别正相/反相并内含 `SbusParser`。
#[embassy_executor::task]
pub async fn rcin_pb4_sbus_task(
    pb4: Peri<'static, peripherals::PB4>,
    tim3: Peri<'static, peripherals::TIM3>,
    dma: Peri<'static, peripherals::DMA2_CH0>,
) -> ! {
    let mut capture = RcinTim3DmaCapture::init(pb4, tim3, dma);
    let mut decoder = SoftSerialSbusDecoder::new();
    let mut watchdog = RcFailsafeWatchdog::new(500_000);
    let mut stick_handler = RcStickHandler::new();
    let mut prev_cap: Option<u16> = None;
    let mut idle_flushed = true;

    loop {
        Timer::after_millis(2).await;
        let now_inst = Instant::now();
        let now = TimestampUs(now_inst.as_micros());
        let mut got_edges = false;

        // `idle_before` 由硬件时间戳间隔（>= 3 ms）或缓冲溢出给出，不受 Thread-Mode 调度影响。
        capture.poll_edges(|cap, idle_before| {
            got_edges = true;
            let dt_us = prev_cap.map_or(0, |prev| u32::from(cap.wrapping_sub(prev)));
            prev_cap = Some(cap);
            if let Some(rc) = decoder.feed_pulse_us(dt_us, idle_before, now) {
                let ch_us = decoder.channels_us();
                on_pb4_frame(rc, ch_us, now_inst, &mut watchdog, &mut stick_handler);
            }
        });

        if got_edges {
            idle_flushed = false;
            PB4_BYTES_RX.store(decoder.bytes_decoded(), Ordering::Relaxed);
        } else if let Some(prev) = prev_cap.filter(|_| !idle_flushed) {
            // 帧尾最后一个字节之后没有边沿：按 TIM3 自身的 1 MHz 计数判定静默后冲刷。
            if pac::TIM3.cnt().read().cnt().wrapping_sub(prev) >= 2000 {
                idle_flushed = true;
                if let Some(rc) = decoder.flush_idle(now) {
                    let ch_us = decoder.channels_us();
                    on_pb4_frame(rc, ch_us, now_inst, &mut watchdog, &mut stick_handler);
                }
                PB4_BYTES_RX.store(decoder.bytes_decoded(), Ordering::Relaxed);
            }
        }

        check_shared_rc_failsafe(now_inst);
    }
}
