#![no_std]
#![no_main]

//! RustPilot CUAV X7+ (STM32H743 Rev V @ 480MHz) 全栈实机固件 v0.2
//!
//! 集成架构（RFC-0001）：
//! - **Bootloader 保留**：App 链接于 `0x08020000`，保留原厂 128KB ArduPilot Bootloader；
//!   裸汇编 `__pre_init` 切回 `MSP` 单栈并恢复 `RCC_*LPENR`、复位遗留 PLL，启用 480MHz `PLL1` + 48MHz 晶振锁相 `PLL3_Q`
//! - **P2 抢占式硬实时 1 kHz 环（`TIM7` `InterruptExecutor`）**：
//!   三冗余 IMU（ICM-42688-P + ICM-20689×2）→ `MultiImuVoter` → `ImuFrontend` → 15 态 `EskfCore`
//!   + 50Hz 非阻塞 MS5611 气压融合 + 50Hz RM3100 磁罗盘融合 + 安全门禁 PID/QuadX + 8 路硬件 PWM (`TIM5`/`TIM4`)
//! - **低优先级异步服务（Thread Mode）**：
//!   * ArduPilot `AP_Notify` 风格 RGB LED (`PI5/PI6/PI7`)
//!   * 非阻塞 `UART7` 诊断日志任务（彻底移出 1 kHz 环，压低抖动至 < 25 μs）
//!   * 32KB SPI2 FRAM (`FM25V02A`) 掉电安全 A/B 双槽 CRC32 参数持久化
//!   * SDMMC1 4-bit / 片上 RAM 双模式 DataFlash `.bin` 黑匣子 + 纯 `no_std` MAVFTP 服务端
//!   * ArduPilot 风格双 USB CDC ACM (`1209:5740`)：MAVLink v2 全套遥测/参数/命令/MAVFTP + 次级诊断终端

#[allow(dead_code)]
mod fram;
#[allow(dead_code)]
mod pwm;
mod rt_loop;
mod sdlog;

use core::fmt::Write as FmtWrite;
use core::panic::PanicInfo;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::{select, Either};
use embassy_stm32::gpio::{Level, Output, OutputOpenDrain, Speed};
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllDiv, PllMul, PllPreDiv, PllSource, Sysclk,
    VoltageScale,
};
use embassy_stm32::spi::{Config as SpiConfig, Mode as SpiMode, Phase, Polarity, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{Config as UartConfig, Uart};
use embassy_stm32::usb::{Config as UsbDriverConfig, Driver as UsbDriver};
use embassy_stm32::{bind_interrupts, peripherals, sdmmc, usb};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Sender as CdcSender, State as CdcState};
use embassy_usb::{Builder as UsbBuilder, Config as UsbConfig};
use heapless::String;
use static_cell::StaticCell;

use rp_ap_compat::mavftp::MavFtpServer;
use rp_ap_compat::mavlink_ext::{
    decode_mavlink_v2_frame, encode_command_ack_targeted, encode_scaled_imu,
    encode_scaled_pressure, encode_servo_output_raw, encode_statustext, encode_sys_status,
    InboundMavFrame, ParsedCommandLong, RebootAction, ScaledImu, SysStatus, MAV_RESULT_ACCEPTED,
    MAV_RESULT_DENIED, MAV_RESULT_UNSUPPORTED, MAV_SEVERITY_INFO,
    MAV_SYS_STATUS_SENSOR_3D_ACCEL, MAV_SYS_STATUS_SENSOR_3D_GYRO, MAV_SYS_STATUS_SENSOR_3D_MAG,
    MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION,
    MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS,
};
use rp_ap_compat::{encode_attitude, encode_heartbeat, encode_param_value};
use rp_drivers::ms5611::Ms5611Prom;
use rp_drivers::{icm20689, icm42688p, rm3100};
use rp_logger::BlackboxStore;
use rp_params::CoreParams;
use rp_vehicles::{FlightMode, VehicleClass};

bind_interrupts!(struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
    SDMMC1 => sdmmc::InterruptHandler<peripherals::SDMMC1>;
});

// ============================================================================
// 纯裸汇编 `__pre_init`（零栈访问）：清理原厂 ChibiOS Bootloader 遗留 PSP 状态
// ============================================================================

core::arch::global_asm!(
    ".global __pre_init",
    ".type __pre_init, %function",
    ".thumb_func",
    "__pre_init:",
    "  cpsid i",
    "  movs r0, #0",
    "  msr basepri, r0",
    "  msr control, r0",
    "  isb",
    "  bx lr",
);

// ============================================================================
// 全局共享低优先级状态（严禁在 1 kHz 硬实时环中加锁！）
// ============================================================================

#[allow(dead_code)]
#[repr(u8)]
#[derive(Copy, Clone, PartialEq, Eq)]
enum NotifyLedState {
    Initializing = 0,
    PreArmWarn = 1,
    DisarmedReadyNoGps = 2,
    Armed = 3,
    Fault = 4,
}

static LED_STATE: AtomicU8 = AtomicU8::new(NotifyLedState::Initializing as u8);
static FRAM_SAVE_SEQ: AtomicU32 = AtomicU32::new(0);
static SD_MODE_CARD: AtomicBool = AtomicBool::new(false);
static PENDING_PARAM_DUMP: AtomicBool = AtomicBool::new(false);
static PENDING_PARAM_IDX: AtomicU8 = AtomicU8::new(0xFF);
static PENDING_REBOOT_MODE: AtomicU8 = AtomicU8::new(0); // 1=reboot app, 3=bootloader
static USB_RX_BYTES: AtomicU32 = AtomicU32::new(0);
static USB_RX_FRAMES: AtomicU32 = AtomicU32::new(0);

static SHARED_PARAMS: Mutex<CriticalSectionRawMutex, CoreParams> =
    Mutex::new(CoreParams {
        roll_rate_kp: 0.135,
        roll_rate_ki: 0.135,
        roll_rate_kd: 0.0036,
        pitch_rate_kp: 0.135,
        pitch_rate_ki: 0.135,
        pitch_rate_kd: 0.0036,
        yaw_rate_kp: 0.180,
        roll_angle_kp: 4.5,
        pitch_angle_kp: 4.5,
        wpnav_speed_mps: 5.0,
        wpnav_radius_m: 2.0,
        gyro_lpf_hz: 40.0,
        harmonic_notch_enable: true,
        frame_class: 1,
        alloc_mode: 0,
        scr_enable: true,
        scr_heap_size: 262_144,
        scr_vm_i_count: 10_000,
        batt_low_volt: 21.6,
        batt_crt_volt: 20.4,
    });

static FRAM_SAVE_SIGNAL: Signal<CriticalSectionRawMutex, CoreParams> = Signal::new();
static BOOT_REPORT: Mutex<CriticalSectionRawMutex, String<640>> = Mutex::new(String::new());
static BLACKBOX: Mutex<CriticalSectionRawMutex, BlackboxStore<32768>> =
    Mutex::new(BlackboxStore::new());
static MAVFTP: Mutex<CriticalSectionRawMutex, MavFtpServer<4>> = Mutex::new(MavFtpServer::new());

/// USB MAVLink RX -> TX 异步回复帧队列（用于 COMMAND_ACK 与 MAVFTP 回复）
#[derive(Copy, Clone)]
struct MavReplyFrame {
    buf: [u8; 280],
    len: usize,
}

static MAV_REPLY_CH: Channel<CriticalSectionRawMutex, MavReplyFrame, 6> = Channel::new();

// ============================================================================
// Panic 处理：点亮板载红灯（PI5 LOW）并停机
// ============================================================================

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    let gpioi = embassy_stm32::pac::GPIOI;
    gpioi.bsrr().write(|w| {
        w.set_br(5, true);
        w.set_bs(6, true);
        w.set_bs(7, true);
    });
    loop {
        cortex_m::asm::nop();
    }
}

// ============================================================================
// 启动期 SPI 辅助（仅在 1 kHz 环启动前的初始化阶段调用）
// ============================================================================

fn spi_read_reg(
    spi: &mut Spi<'_, embassy_stm32::mode::Blocking, embassy_stm32::spi::mode::Master>,
    cs: &mut Output<'_>,
    reg: u8,
) -> u8 {
    let mut buf = [reg | 0x80, 0x00];
    cs.set_low();
    let _ = spi.blocking_transfer_in_place(&mut buf);
    cs.set_high();
    buf[1]
}

fn spi_write_reg(
    spi: &mut Spi<'_, embassy_stm32::mode::Blocking, embassy_stm32::spi::mode::Master>,
    cs: &mut Output<'_>,
    reg: u8,
    val: u8,
) {
    let buf = [reg & 0x7F, val];
    cs.set_low();
    let _ = spi.blocking_write(&buf);
    cs.set_high();
}

fn probe_ms5611_prom(
    spi: &mut Spi<'_, embassy_stm32::mode::Blocking, embassy_stm32::spi::mode::Master>,
    cs: &mut Output<'_>,
) -> [u16; 8] {
    cs.set_low();
    let _ = spi.blocking_write(&[0x1Eu8]);
    cs.set_high();
    cortex_m::asm::delay(480_000 * 5);

    let mut prom = [0u16; 8];
    for (i, slot) in prom.iter_mut().enumerate() {
        let mut buf = [0xA0 + ((i as u8) << 1), 0, 0];
        cs.set_low();
        let _ = spi.blocking_transfer_in_place(&mut buf);
        cs.set_high();
        *slot = u16::from_be_bytes([buf[1], buf[2]]);
    }
    prom
}

fn format_stm32_uid(out: &mut String<32>) {
    for b in embassy_stm32::uid::uid() {
        let _ = write!(out, "{b:02X}");
    }
}

fn uart_print(uart: &mut Uart<'_, embassy_stm32::mode::Blocking>, s: &str) {
    let _ = uart.blocking_write(s.as_bytes());
}

/// 将任意长度 MAVLink 帧按 USB FS 64 字节最大包长分片写出
async fn write_usb_frame(
    tx: &mut CdcSender<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
    data: &[u8],
) -> Result<(), embassy_usb::driver::EndpointError> {
    for chunk in data.chunks(64) {
        tx.write_packet(chunk).await?;
    }
    if !data.is_empty() && (data.len() % 64 == 0) {
        tx.write_packet(&[]).await?;
    }
    Ok(())
}

// ============================================================================
// 低优先级异步任务群（Thread Mode，全部可被 P2 1 kHz 环硬件抢占）
// ============================================================================

#[embassy_executor::task]
async fn rgb_notify_task(
    mut red: OutputOpenDrain<'static>,
    mut green: OutputOpenDrain<'static>,
    mut blue: OutputOpenDrain<'static>,
) {
    let set_rgb = |r: &mut OutputOpenDrain<'static>,
                   g: &mut OutputOpenDrain<'static>,
                   b: &mut OutputOpenDrain<'static>,
                   on_r: bool,
                   on_g: bool,
                   on_b: bool| {
        r.set_level(if on_r { Level::Low } else { Level::High });
        g.set_level(if on_g { Level::Low } else { Level::High });
        b.set_level(if on_b { Level::Low } else { Level::High });
    };

    let mut phase: u8 = 0;
    loop {
        let snap = rt_loop::read_snapshot();
        let st = if snap.armed {
            NotifyLedState::Armed as u8
        } else {
            LED_STATE.load(Ordering::Relaxed)
        };
        match st {
            x if x == NotifyLedState::Initializing as u8 => {
                if phase % 2 == 0 {
                    set_rgb(&mut red, &mut green, &mut blue, true, false, false);
                } else {
                    set_rgb(&mut red, &mut green, &mut blue, false, false, true);
                }
                Timer::after_millis(100).await;
            }
            x if x == NotifyLedState::PreArmWarn as u8 => {
                let on = matches!(phase % 6, 0 | 2);
                set_rgb(&mut red, &mut green, &mut blue, on, on, false);
                Timer::after_millis(150).await;
            }
            x if x == NotifyLedState::DisarmedReadyNoGps as u8 => {
                let on = (phase % 2) == 0;
                set_rgb(&mut red, &mut green, &mut blue, false, false, on);
                Timer::after_millis(500).await;
            }
            x if x == NotifyLedState::Armed as u8 => {
                set_rgb(&mut red, &mut green, &mut blue, false, false, true);
                Timer::after_millis(200).await;
            }
            _ => {
                let on = (phase % 2) == 0;
                set_rgb(&mut red, &mut green, &mut blue, on, false, false);
                Timer::after_millis(80).await;
            }
        }
        phase = phase.wrapping_add(1);
    }
}

/// 异步 32KB FRAM A/B 双槽参数持久化任务（绝不阻塞 1 kHz 硬实时环）
#[embassy_executor::task]
async fn fram_save_task(mut fram: fram::Fram32k<'static>) {
    loop {
        let params = FRAM_SAVE_SIGNAL.wait().await;
        if let Ok(rep) = fram.save_params(&params) {
            FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
        }
    }
}

/// 异步黑匣子采样聚合 + SDMMC1 4-bit 扇区落盘任务（无卡时优雅降级为片上 RAM 模式供 MAVFTP 下载）
#[embassy_executor::task]
async fn blackbox_sd_task(
    sdmmc1: embassy_stm32::Peri<'static, peripherals::SDMMC1>,
    pc12: embassy_stm32::Peri<'static, peripherals::PC12>,
    pd2: embassy_stm32::Peri<'static, peripherals::PD2>,
    pc8: embassy_stm32::Peri<'static, peripherals::PC8>,
    pc9: embassy_stm32::Peri<'static, peripherals::PC9>,
    pc10: embassy_stm32::Peri<'static, peripherals::PC10>,
    pc11: embassy_stm32::Peri<'static, peripherals::PC11>,
) {
    let mut sdmmc = sdlog::create_sdmmc1(sdmmc1, Irqs, pc12, pd2, pc8, pc9, pc10, pc11);
    let mut session = sdlog::SdLogSession::init_default(&mut sdmmc).await;
    SD_MODE_CARD.store(session.is_sd_ready(), Ordering::Relaxed);

    let mut sample_count: u32 = 0;
    loop {
        let s = rt_loop::recv_blackbox().await;
        sample_count = sample_count.wrapping_add(1);

        let mut pending_sector: Option<[u8; 512]> = None;
        {
            let mut bb = BLACKBOX.lock().await;
            bb.log_att(s.time_us, 0.0, s.roll_deg, 0.0, s.pitch_deg, 0.0, s.yaw_deg);
            bb.log_imu(s.time_us, s.gyro, s.accel, u32::from(s.active_imu));
            if sample_count.is_multiple_of(2) {
                bb.log_baro(s.time_us, s.alt_m, s.pressure_pa, s.baro_temp_cdeg);
                bb.log_mag(s.time_us, s.mag_mgauss);
                bb.log_rcou(s.time_us, &s.pwm_us);
            }
            if session.is_sd_ready() {
                let mut sec = [0u8; 512];
                if bb.drain_block_512(&mut sec) {
                    pending_sector = Some(sec);
                }
            }
        }
        // 在锁外执行 SDMMC 写盘，绝不阻塞 MAVFTP 或实时环
        if let Some(sec) = pending_sector {
            let _ = session.write_sector_512(&sec).await;
            SD_MODE_CARD.store(session.is_sd_ready(), Ordering::Relaxed);
        }
    }
}

#[embassy_executor::task]
async fn usb_device_task(
    mut usb: embassy_usb::UsbDevice<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) -> ! {
    usb.run().await
}

#[embassy_executor::task]
async fn usb_mavlink_task(
    class: CdcAcmClass<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) {
    let (mut tx, mut rx) = class.split();
    let mut seq: u8 = 0;

    loop {
        // 同时等待 IN 与 OUT 端点就绪，防止 OUT 尚未使能时 rx_fut 提前返回 Disabled 退出
        join(tx.wait_connection(), rx.wait_connection()).await;
        rt_loop::set_usb_connected_hint(true);

        // 首次连接发送一条 ArduPilot 风格 STATUSTEXT 欢迎信息
        {
            let mut pkt = [0u8; 96];
            if let Some(n) = encode_statustext(
                1,
                1,
                seq,
                MAV_SEVERITY_INFO,
                "RustPilot X7+ v0.2 Ready (1kHz ESKF+FRAM+MAVFTP)",
                &mut pkt,
            ) {
                seq = seq.wrapping_add(1);
                let _ = write_usb_frame(&mut tx, &pkt[..n]).await;
            }
        }

        let tx_fut = async {
            let mut next_tick = Instant::now() + Duration::from_millis(50); // 20 Hz 基准（无积压追赶）
            let mut tick_idx: u32 = 0;
            let mut pkt = [0u8; 280];
            loop {
                // 优先排空全部 COMMAND_ACK 与 MAVFTP 回复帧（保证 MAVFTP 下载高速低延迟）
                while let Ok(reply) = MAV_REPLY_CH.try_receive() {
                    if write_usb_frame(&mut tx, &reply.buf[..reply.len]).await.is_err() {
                        return;
                    }
                }

                // 若收到软重启命令，确认 ACK 已发出后执行系统复位
                let reboot_mode = PENDING_REBOOT_MODE.swap(0, Ordering::Relaxed);
                if reboot_mode == 1 || reboot_mode == 3 {
                    Timer::after_millis(120).await;
                    cortex_m::peripheral::SCB::sys_reset();
                }

                // 优先零延迟响应 MAVFTP / COMMAND_ACK；否则按 20Hz 节拍下发遥测
                match select(MAV_REPLY_CH.receive(), Timer::at(next_tick)).await {
                    Either::First(reply) => {
                        if write_usb_frame(&mut tx, &reply.buf[..reply.len]).await.is_err() {
                            return;
                        }
                        continue;
                    }
                    Either::Second(()) => {
                        let now = Instant::now();
                        next_tick += Duration::from_millis(50);
                        // 若主机长时间未读取导致阻塞，放弃过期节拍，防止重连瞬间爆发历史积压包
                        if next_tick <= now {
                            next_tick = now + Duration::from_millis(50);
                        }
                    }
                }

                let snap = rt_loop::read_snapshot();
                let boot_ms = (Instant::now().as_micros() / 1000) as u32;

                // 1 Hz HEARTBEAT + SYS_STATUS
                if tick_idx % 20 == 0 {
                    if let Some(n) = encode_heartbeat(
                        1,
                        1,
                        seq,
                        VehicleClass::QuadCopter,
                        FlightMode::Stabilize,
                        snap.armed,
                        &mut pkt,
                    ) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    let mut health = MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
                    if snap.imu_healthy {
                        health |= MAV_SYS_STATUS_SENSOR_3D_GYRO
                            | MAV_SYS_STATUS_SENSOR_3D_ACCEL
                            | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION;
                    }
                    if snap.baro_ok {
                        health |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
                    }
                    if snap.mag_ok {
                        health |= MAV_SYS_STATUS_SENSOR_3D_MAG;
                    }
                    let sys_status = SysStatus {
                        sensors_present: health,
                        sensors_enabled: health,
                        sensors_health: health,
                        load_dpercent: (snap.max_exec_us.min(1000)) as u16,
                        voltage_battery_mv: 5000, // USB 5.0V
                        current_battery_ca: -1,
                        battery_remaining_pct: -1,
                        drop_rate_comm: 0,
                        errors_comm: 0,
                        errors_count: [0; 4],
                    };
                    if let Some(n) = encode_sys_status(1, 1, seq, &sys_status, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // 20 Hz ATTITUDE
                if let Some(n) = encode_attitude(
                    1,
                    1,
                    seq,
                    boot_ms,
                    snap.roll_rad,
                    snap.pitch_rad,
                    snap.yaw_rad,
                    snap.gyro_rad_s[0],
                    snap.gyro_rad_s[1],
                    snap.gyro_rad_s[2],
                    &mut pkt,
                ) {
                    seq = seq.wrapping_add(1);
                    if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                        break;
                    }
                }

                // 10 Hz SCALED_IMU
                if tick_idx % 2 == 0 {
                    let g_to_mg = 1000.0 / 9.80665;
                    let scaled_imu = ScaledImu {
                        time_boot_ms: boot_ms,
                        acc_mg: [
                            (snap.accel_mps2[0] * g_to_mg) as i16,
                            (snap.accel_mps2[1] * g_to_mg) as i16,
                            (snap.accel_mps2[2] * g_to_mg) as i16,
                        ],
                        gyro_mrad_s: [
                            (snap.gyro_rad_s[0] * 1000.0) as i16,
                            (snap.gyro_rad_s[1] * 1000.0) as i16,
                            (snap.gyro_rad_s[2] * 1000.0) as i16,
                        ],
                        mag_mgauss: snap.mag_mgauss,
                        temperature_cdegc: (snap.temp_c * 100.0) as i16,
                    };
                    if let Some(n) = encode_scaled_imu(1, 1, seq, &scaled_imu, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // 5 Hz SCALED_PRESSURE + SERVO_OUTPUT_RAW
                if tick_idx % 4 == 0 {
                    if let Some(n) = encode_scaled_pressure(
                        1,
                        1,
                        seq,
                        boot_ms,
                        snap.pressure_pa * 0.01,
                        0.0,
                        (snap.baro_temp_c * 100.0) as i16,
                        &mut pkt,
                    ) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    if let Some(n) = encode_servo_output_raw(
                        1,
                        1,
                        seq,
                        snap.timestamp_us as u32,
                        0,
                        &snap.pwm_us,
                        &mut pkt,
                    ) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // PARAM_REQUEST_LIST 全表下发
                if PENDING_PARAM_DUMP.swap(false, Ordering::Relaxed) {
                    let params = *SHARED_PARAMS.lock().await;
                    for idx in 0..CoreParams::param_count() {
                        if let Some(n) = encode_param_value(1, 1, seq, &params, idx, &mut pkt) {
                            seq = seq.wrapping_add(1);
                            if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                                return;
                            }
                        }
                    }
                }

                // 单条 PARAM_SET 确认回包
                let single_idx = PENDING_PARAM_IDX.swap(0xFF, Ordering::Relaxed);
                if single_idx != 0xFF {
                    let params = *SHARED_PARAMS.lock().await;
                    if let Some(n) =
                        encode_param_value(1, 1, seq, &params, single_idx as usize, &mut pkt)
                    {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                tick_idx = tick_idx.wrapping_add(1);
            }
        };

        let rx_fut = async {
            let mut rx_buf = [0u8; 64];
            let mut acc = [0u8; 280];
            let mut acc_len: usize = 0;
            let mut last_rx = Instant::now();
            let mut reply_seq: u8 = 128;

            // 辅助函数：将 acc 左移跳过前 skip 字节并重新对齐下一个 MAVLINK_V2_STX (0xFD)
            let resync_next_stx = |buf: &mut [u8; 280], len: &mut usize, skip: usize| {
                let start = skip.min(*len);
                if let Some(rel) = buf[start..*len]
                    .iter()
                    .position(|&x| x == rp_ap_compat::MAVLINK_V2_STX)
                {
                    let pos = start + rel;
                    let rem = *len - pos;
                    buf.copy_within(pos..*len, 0);
                    *len = rem;
                } else {
                    *len = 0;
                }
            };

            loop {
                match rx.read_packet(&mut rx_buf).await {
                    Ok(0) => continue,
                    Ok(n) => {
                        let now = Instant::now();
                        // 超过 150ms 无字节自动清空残留半帧（彻底免疫 Linux tty 初始 ECHO 噪声）
                        if now.saturating_duration_since(last_rx) > Duration::from_millis(150) {
                            acc_len = 0;
                        }
                        last_rx = now;
                        USB_RX_BYTES.fetch_add(n as u32, Ordering::Relaxed);

                        for &b in &rx_buf[..n] {
                            if acc_len == 0 && b != rp_ap_compat::MAVLINK_V2_STX {
                                continue;
                            }
                            if acc_len < acc.len() {
                                acc[acc_len] = b;
                                acc_len += 1;
                            } else {
                                resync_next_stx(&mut acc, &mut acc_len, 1);
                                if acc_len < acc.len() {
                                    acc[acc_len] = b;
                                    acc_len += 1;
                                }
                            }

                            // 尝试连续提取完整帧（支持单包粘包与伪 0xFD 滑动重同步）
                            loop {
                                if acc_len < 3 {
                                    break;
                                }
                                // MAVLink v2 incompat_flags 仅允许 bit0 (SIGNED)
                                if (acc[2] & !0x01) != 0 {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                    continue;
                                }
                                let sig_len = if (acc[2] & 0x01) != 0 { 13 } else { 0 };
                                let expect = 12 + (acc[1] as usize) + sig_len;
                                if expect > acc.len() {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                    continue;
                                }
                                if acc_len < expect {
                                    break;
                                }
                                let mut frame_copy = [0u8; 280];
                                frame_copy[..expect].copy_from_slice(&acc[..expect]);
                                if let Some(parsed) = decode_mavlink_v2_frame(&frame_copy[..expect]) {
                                    USB_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                    handle_mavlink_frame(parsed, &frame_copy[..expect], &mut reply_seq)
                                        .await;
                                    resync_next_stx(&mut acc, &mut acc_len, expect);
                                } else {
                                    // CRC 不匹配或非关注消息：滑动至下一个 0xFD 绝不卡死
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                }
                            }
                        }
                    }
                    Err(_) => break,
                }
            }
        };

        // 任一方向断连即取消另一方向并重新 wait_connection，防止 rx_fut 静默退出
        select(tx_fut, rx_fut).await;
        rt_loop::set_usb_connected_hint(false);
    }
}

async fn handle_mavlink_frame(frame: InboundMavFrame, raw_frame: &[u8], reply_seq: &mut u8) {
    match frame {
        InboundMavFrame::ParamRequestList { .. } => {
            PENDING_PARAM_DUMP.store(true, Ordering::Relaxed);
        }
        InboundMavFrame::ParamSet {
            name_buf,
            name_len,
            value,
            ..
        } => {
            if let Ok(name) = core::str::from_utf8(&name_buf[..name_len]) {
                let updated = {
                    let mut params = SHARED_PARAMS.lock().await;
                    params.set_ap_by_name(name, value).ok().map(|idx| (idx, *params))
                };
                if let Some((idx, new_params)) = updated {
                    // 1. 零等待热更新 1 kHz 硬实时控制环参数
                    rt_loop::notify_param_update(new_params);
                    // 2. 异步触发 32KB FRAM A/B 双槽 CRC32 落盘（掉电不丢！）
                    FRAM_SAVE_SIGNAL.signal(new_params);
                    PENDING_PARAM_IDX.store(idx as u8, Ordering::Relaxed);
                }
            }
        }
        InboundMavFrame::CommandLong(cmd) => {
            let result = match cmd.parse() {
                ParsedCommandLong::ArmDisarm { arm, .. } => {
                    let mut ci = rt_loop::read_control_input();
                    ci.arm_request = arm;
                    rt_loop::publish_control_input(ci);
                    if arm {
                        // 室内未接遥控时安全门禁会拒绝解锁，此处先诚实上报
                        if ci.rc.failsafe {
                            MAV_RESULT_DENIED
                        } else {
                            MAV_RESULT_ACCEPTED
                        }
                    } else {
                        MAV_RESULT_ACCEPTED
                    }
                }
                ParsedCommandLong::PreflightRebootShutdown { autopilot, .. } => match autopilot {
                    RebootAction::RebootAutopilot => {
                        PENDING_REBOOT_MODE.store(1, Ordering::Relaxed);
                        MAV_RESULT_ACCEPTED
                    }
                    RebootAction::RebootToBootloader => {
                        PENDING_REBOOT_MODE.store(3, Ordering::Relaxed);
                        MAV_RESULT_ACCEPTED
                    }
                    _ => MAV_RESULT_UNSUPPORTED,
                },
                ParsedCommandLong::RequestMessage { .. } => MAV_RESULT_ACCEPTED,
                ParsedCommandLong::Other { .. } => MAV_RESULT_UNSUPPORTED,
            };

            let mut reply = MavReplyFrame {
                buf: [0u8; 280],
                len: 0,
            };
            if let Some(n) = encode_command_ack_targeted(
                1,
                1,
                *reply_seq,
                cmd.command,
                result,
                cmd.src_sys_id,
                cmd.src_comp_id,
                &mut reply.buf,
            ) {
                *reply_seq = reply_seq.wrapping_add(1);
                reply.len = n;
                let _ = MAV_REPLY_CH.try_send(reply);
            }
        }
        InboundMavFrame::FileTransferProtocol { .. } => {
            let mut reply = MavReplyFrame {
                buf: [0u8; 280],
                len: 0,
            };
            let n_opt = {
                let bb = BLACKBOX.lock().await;
                let mut ftp = MAVFTP.lock().await;
                ftp.handle_mavlink_frame(&*bb, 1, 1, *reply_seq, raw_frame, &mut reply.buf)
            };
            if let Some(n) = n_opt {
                *reply_seq = reply_seq.wrapping_add(1);
                reply.len = n;
                let _ = MAV_REPLY_CH.try_send(reply);
            }
        }
    }
}

#[embassy_executor::task]
async fn usb_secondary_console_task(
    mut class: CdcAcmClass<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) {
    let mut line: String<224> = String::new();
    loop {
        class.wait_connection().await;
        {
            let report = BOOT_REPORT.lock().await;
            for chunk in report.as_bytes().chunks(60) {
                if class.write_packet(chunk).await.is_err() {
                    break;
                }
            }
        }
        loop {
            Timer::after_secs(1).await;
            let snap = rt_loop::read_snapshot();
            let rad2deg = 180.0 / core::f32::consts::PI;
            let fram_seq = FRAM_SAVE_SEQ.load(Ordering::Relaxed);
            let sd_str = if SD_MODE_CARD.load(Ordering::Relaxed) {
                "SD"
            } else {
                "RAM"
            };
            line.clear();
            let _ = writeln!(
                line,
                "[X7+ USB2] loops={} imu={}({:03b}) rpy=({:+.2},{:+.2},{:+.2})deg alt={:+.2}m P={:.1}hPa T={:.1}C jit={}us exec={}us fram#{} rx={}/{} log={}\r",
                snap.loop_count,
                snap.active_imu,
                snap.imu_healthy_mask,
                snap.roll_rad * rad2deg,
                snap.pitch_rad * rad2deg,
                snap.yaw_rad * rad2deg,
                snap.alt_m,
                snap.pressure_pa * 0.01,
                snap.temp_c,
                snap.max_jitter_us,
                snap.max_exec_us,
                fram_seq,
                USB_RX_BYTES.load(Ordering::Relaxed),
                USB_RX_FRAMES.load(Ordering::Relaxed),
                sd_str
            );
            let mut failed = false;
            for chunk in line.as_bytes().chunks(60) {
                if class.write_packet(chunk).await.is_err() {
                    failed = true;
                    break;
                }
            }
            if failed {
                break;
            }
        }
    }
}

// ============================================================================
// 主入口（保留原厂 128KB Bootloader，App 位于 0x08020000）
// ============================================================================

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // 1. 清理 Bootloader 遗留态：清 NVIC、恢复 RCC_*LPENR、安全切回 HSI 并关闭遗留 PLL
    unsafe {
        cortex_m::interrupt::disable();
        let nvic = &*cortex_m::peripheral::NVIC::PTR;
        for i in 0..8 {
            nvic.icer[i].write(0xFFFF_FFFF);
            nvic.icpr[i].write(0xFFFF_FFFF);
        }
        const RCC_BASE: usize = 0x5802_4400;
        for off in [0x0FCusize, 0x100, 0x104, 0x108, 0x10C, 0x110, 0x114, 0x118, 0x11C] {
            core::ptr::write_volatile((RCC_BASE + off) as *mut u32, 0xFFFF_FFFF);
        }
        let rcc_cr = RCC_BASE as *mut u32;
        let rcc_cfgr = (RCC_BASE + 0x10) as *mut u32;
        core::ptr::write_volatile(rcc_cr, core::ptr::read_volatile(rcc_cr) | 0x1);
        while (core::ptr::read_volatile(rcc_cr) & (1 << 2)) == 0 {}
        core::ptr::write_volatile(rcc_cfgr, core::ptr::read_volatile(rcc_cfgr) & !0x7);
        while ((core::ptr::read_volatile(rcc_cfgr) >> 3) & 0x7) != 0 {}
        core::ptr::write_volatile(
            rcc_cr,
            core::ptr::read_volatile(rcc_cr) & !((1 << 24) | (1 << 26) | (1 << 28)),
        );
        while (core::ptr::read_volatile(rcc_cr) & ((1 << 25) | (1 << 27) | (1 << 29))) != 0 {}

        cortex_m::register::basepri::write(0);
        let scb = &*cortex_m::peripheral::SCB::PTR;
        scb.vtor.write(0x0802_0000);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        // 开启 Cortex-M7 L1 指令缓存（只读指令流，对 USB/SDMMC DMA 零一致性风险，480MHz 提速 ~4-6x）
        let mut cp = cortex_m::Peripherals::steal();
        cp.SCB.enable_icache();
        cortex_m::interrupt::enable();
    }

    // 2. 配置 STM32H743 Rev V 时钟树：480 MHz PLL1 + 48.000 MHz 晶振锁相 PLL3_Q (USB)
    let mut config = embassy_stm32::Config::default();
    config.rcc.voltage_scale = VoltageScale::Scale0;
    config.rcc.hse = Some(Hse {
        freq: Hertz(16_000_000),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV2,  // 8 MHz
        mul: PllMul::MUL120,      // 960 MHz VCO
        divp: Some(PllDiv::DIV2), // 480 MHz SYSCLK
        divq: Some(PllDiv::DIV20),// 48 MHz SPI1/2/3 & SDMMC1 & FDCAN
        divr: Some(PllDiv::DIV2),
        fracn: None,
    });
    config.rcc.pll3 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV4,  // 4 MHz
        mul: PllMul::MUL72,       // 288 MHz VCO
        divp: None,
        divq: Some(PllDiv::DIV6), // 48.000 MHz USB_OTG_FS
        divr: None,
        fracn: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2;  // 240 MHz
    config.rcc.apb1_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.apb2_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.apb3_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.apb4_pre = APBPrescaler::DIV2; // 120 MHz
    config.rcc.mux.usbsel = embassy_stm32::rcc::mux::Usbsel::PLL3_Q;

    let p = embassy_stm32::init(config);

    // 3. 立即启动 ArduPilot 风格板载 RGB LED 状态机
    let led_r = OutputOpenDrain::new(p.PI5, Level::High, Speed::Low);
    let led_g = OutputOpenDrain::new(p.PI6, Level::High, Speed::Low);
    let led_b = OutputOpenDrain::new(p.PI7, Level::High, Speed::Low);
    spawner.spawn(rgb_notify_task(led_r, led_g, led_b).unwrap());

    // 4. 全部 SPI 片选先拉高，随后使能各路供电轨
    let mut cs_icm42688 = Output::new(p.PA15, Level::High, Speed::VeryHigh);
    let mut cs_ms5611_imu = Output::new(p.PG10, Level::High, Speed::High);
    let _cs_bmi088_a = Output::new(p.PF3, Level::High, Speed::Low);
    let _cs_bmi088_g = Output::new(p.PF4, Level::High, Speed::Low);

    let mut cs_icm20689_1 = Output::new(p.PG6, Level::High, Speed::VeryHigh);
    let _cs_adis = Output::new(p.PF10, Level::High, Speed::Low);
    let mut cs_rm3100 = Output::new(p.PF2, Level::High, Speed::High);

    let mut cs_icm20689_board = Output::new(p.PE15, Level::High, Speed::VeryHigh);
    let mut cs_ms5611_board = Output::new(p.PI8, Level::High, Speed::High);
    let _cs_icm20649 = Output::new(p.PI12, Level::High, Speed::Low);

    let cs_fram = Output::new(p.PF5, Level::High, Speed::High);

    let _vdd_3v3_sensors_en = Output::new(p.PE3, Level::Low, Speed::Low);
    let _vdd_3v3_sd_en = Output::new(p.PG7, Level::High, Speed::Low);
    let _vdd_5v_hipower_en = Output::new(p.PD11, Level::High, Speed::Low);
    let _vdd_5v_periph_en = Output::new(p.PG4, Level::High, Speed::Low);
    let _vdd_5v_rc_en = Output::new(p.PG5, Level::High, Speed::Low);
    let _usb_fs_sel = Output::new(p.PH15, Level::High, Speed::Low);
    let _imu_heater = Output::new(p.PA8, Level::Low, Speed::Low);

    // 5. 初始化 8 路硬件 PWM（安全预装载 M1..M4=1000us, M5..M8=1500us）
    let pwm_out = pwm::X7PwmOutputs::new(
        p.TIM5, p.PH10, p.PH11, p.PH12, p.PI0, p.TIM4, p.PD12, p.PD13, p.PD14, p.PD15,
    );

    // 6. 启动期 UART7 打印横幅，之后移交 Thread-mode 异步诊断任务（彻底离开 1 kHz 环！）
    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = 115_200;
    let mut dbg_uart = Uart::new_blocking(p.UART7, p.PF6, p.PE8, uart_cfg).unwrap();

    let mut uid_str: String<32> = String::new();
    format_stm32_uid(&mut uid_str);
    uart_print(&mut dbg_uart, "\r\n=== RustPilot v0.2 | CUAV X7+ (1kHz Hard-RT + ESKF + FRAM + MAVFTP) ===\r\n");

    Timer::after_millis(80).await;

    // 7. 初始化 4 条 SPI 总线（SPI1 先 1MHz 探测 RM3100，若无 RM3100 则升至 8MHz；SPI4/6/2 均为 8MHz）
    let spi_mode3 = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    let mut spi1_cfg = SpiConfig::default();
    spi1_cfg.mode = spi_mode3;
    spi1_cfg.frequency = Hertz(1_000_000);
    let mut spi46_cfg = SpiConfig::default();
    spi46_cfg.mode = spi_mode3;
    spi46_cfg.frequency = Hertz(8_000_000);
    let mut spi2_cfg = SpiConfig::default();
    spi2_cfg.mode = spi_mode3;
    spi2_cfg.frequency = Hertz(8_000_000);

    let mut spi4 = Spi::new_blocking(p.SPI4, p.PE2, p.PE6, p.PE13, spi46_cfg);
    let mut spi1 = Spi::new_blocking(p.SPI1, p.PG11, p.PD7, p.PA6, spi1_cfg);
    let mut spi6 = Spi::new_blocking(p.SPI6, p.PG13, p.PA7, p.PG12, spi46_cfg);
    let spi2 = Spi::new_blocking(p.SPI2, p.PI1, p.PI3, p.PI2, spi2_cfg);

    // 8. 32KB SPI2 FRAM 自检 + 恢复掉电保存参数（A/B 双槽 CRC32）
    let mut fram_dev = fram::Fram32k::new(spi2, cs_fram);
    let fram_rdid = fram_dev.read_id().unwrap_or([0u8; 9]);
    let fram_ok = fram::Fram32k::is_fm25v02_id(&fram_rdid);
    let mut boot_params = CoreParams::default();
    let fram_load_tag = match fram_dev.load_params(&mut boot_params) {
        Ok(rep) => {
            FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
            "LOADED"
        }
        Err(_) => "DEFAULTS",
    };
    *SHARED_PARAMS.lock().await = boot_params;

    // 9. 三冗余 IMU + 双 MS5611 气压 + RM3100 磁罗盘自检与官方序列初始化
    let icm42688_id = spi_read_reg(&mut spi4, &mut cs_icm42688, icm42688p::REG_WHO_AM_I);
    let icm42688_ok = icm42688_id == icm42688p::WHO_AM_I_EXPECTED;
    if icm42688_ok {
        for cmd in icm42688p::INIT_SEQ_1KHZ {
            spi_write_reg(&mut spi4, &mut cs_icm42688, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }

    let icm20689_1_id = spi_read_reg(&mut spi1, &mut cs_icm20689_1, icm20689::REG_WHO_AM_I);
    let icm20689_1_ok = icm20689_1_id == icm20689::WHO_AM_I_EXPECTED;
    if icm20689_1_ok {
        for cmd in icm20689::INIT_SEQ_1KHZ {
            spi_write_reg(&mut spi1, &mut cs_icm20689_1, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }

    let icm20689_2_id = spi_read_reg(&mut spi6, &mut cs_icm20689_board, icm20689::REG_WHO_AM_I);
    let icm20689_2_ok = icm20689_2_id == icm20689::WHO_AM_I_EXPECTED;
    if icm20689_2_ok {
        for cmd in icm20689::INIT_SEQ_1KHZ {
            spi_write_reg(&mut spi6, &mut cs_icm20689_board, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    }

    let ms5611_imu_raw = probe_ms5611_prom(&mut spi4, &mut cs_ms5611_imu);
    let baro_prom = Ms5611Prom::from_raw(ms5611_imu_raw);
    let baro_ok = baro_prom.verify_crc4();
    let ms5611_brd_raw = probe_ms5611_prom(&mut spi6, &mut cs_ms5611_board);

    let rm3100_rev = spi_read_reg(&mut spi1, &mut cs_rm3100, rm3100::REG_REVID);
    let rm3100_ok = rm3100_rev == rm3100::REVID_EXPECTED;
    if rm3100_ok {
        for cmd in rm3100::INIT_SEQ_CC200_75HZ {
            spi_write_reg(&mut spi1, &mut cs_rm3100, cmd.reg, cmd.val);
            if cmd.delay_ms > 0 {
                Timer::after_millis(cmd.delay_ms as u64).await;
            }
        }
    } else {
        // 本硬件版本 RM3100 不在 SPI1 上，将 SPI1 提升至 8 MHz 加速 ICM-20689 #1 采样
        let _ = spi1.set_config(&spi46_cfg);
    }

    // 生成完整启动报告（同时写入 UART7、USB2 欢迎页与 MAVFTP /SYS/BOARD.TXT）
    let mut rep_str: String<640> = String::new();
    let _ = writeln!(
        rep_str,
        "\r\n=== RustPilot v0.2 | CUAV X7+ (STM32H743 RevV @ 480MHz) ===\r\n\
         UID={} | FRAM={} ({}, seq={}, WPNAV_SPEED={:.0}cm/s)\r\n\
         [IMU0] SPI4 ICM-42688-P  0x{:02X} ({}) | [IMU1] SPI1 ICM-20689 0x{:02X} ({}) | [IMU2] SPI6 ICM-20689 0x{:02X} ({})\r\n\
         [BARO] SPI4 MS5611 C1={} crc4={} | SPI6 MS5611 C1={}\r\n\
         [MAG ] SPI1 RM3100 rev=0x{:02X} ({})\r\n\
         [PWM ] TIM5 M1..M4 @ 400Hz (1000us safe) | TIM4 M5..M8 @ 50Hz (1500us safe)\r",
        uid_str,
        if fram_ok { "FM25V02A" } else { "OTHER" },
        fram_load_tag,
        FRAM_SAVE_SEQ.load(Ordering::Relaxed),
        boot_params.wpnav_speed_mps * 100.0,
        icm42688_id,
        if icm42688_ok { "OK" } else { "FAIL" },
        icm20689_1_id,
        if icm20689_1_ok { "OK" } else { "FAIL" },
        icm20689_2_id,
        if icm20689_2_ok { "OK" } else { "FAIL" },
        ms5611_imu_raw[1],
        baro_ok as u8,
        ms5611_brd_raw[1],
        rm3100_rev,
        if rm3100_ok { "OK" } else { "NO" },
    );
    uart_print(&mut dbg_uart, &rep_str);
    {
        let mut br = BOOT_REPORT.lock().await;
        br.clear();
        let _ = br.push_str(&rep_str);
    }
    {
        let mut bb = BLACKBOX.lock().await;
        bb.set_board_info(&rep_str);
        bb.write_boot_header(&boot_params, "RustPilot X7+ v0.2 Hard-RT+ESKF+FRAM+MAVFTP");
    }

    if icm42688_ok || icm20689_1_ok || icm20689_2_ok {
        LED_STATE.store(NotifyLedState::DisarmedReadyNoGps as u8, Ordering::Relaxed);
    } else {
        LED_STATE.store(NotifyLedState::PreArmWarn as u8, Ordering::Relaxed);
    }

    // 10. 启动 ArduPilot 风格双 USB CDC ACM（1209:5740）
    static EP_OUT_BUF: StaticCell<[u8; 512]> = StaticCell::new();
    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    static CDC0_STATE: StaticCell<CdcState> = StaticCell::new();
    static CDC1_STATE: StaticCell<CdcState> = StaticCell::new();
    static USB_SERIAL_STR: StaticCell<String<32>> = StaticCell::new();

    let serial_static = USB_SERIAL_STR.init(uid_str);
    let mut drv_cfg = UsbDriverConfig::default();
    drv_cfg.vbus_detection = false;

    let driver = UsbDriver::new_fs(
        p.USB_OTG_FS,
        Irqs,
        p.PA12,
        p.PA11,
        EP_OUT_BUF.init([0u8; 512]),
        drv_cfg,
    );

    let mut usb_cfg = UsbConfig::new(0x1209, 0x5740);
    usb_cfg.manufacturer = Some("RustPilot");
    usb_cfg.product = Some("CUAV-X7Plus");
    usb_cfg.serial_number = Some(serial_static.as_str());
    usb_cfg.max_power = 250;
    usb_cfg.max_packet_size_0 = 64;
    usb_cfg.device_class = 0xEF;
    usb_cfg.device_sub_class = 0x02;
    usb_cfg.device_protocol = 0x01;
    usb_cfg.composite_with_iads = true;

    let mut builder = UsbBuilder::new(
        driver,
        usb_cfg,
        CONFIG_DESC.init([0u8; 256]),
        BOS_DESC.init([0u8; 256]),
        &mut [],
        CONTROL_BUF.init([0u8; 128]),
    );
    let cdc_mavlink = CdcAcmClass::new(&mut builder, CDC0_STATE.init(CdcState::new()), 64);
    let cdc_console = CdcAcmClass::new(&mut builder, CDC1_STATE.init(CdcState::new()), 64);
    let usb_dev = builder.build();

    // 11. 启动全部低优先级 Thread-mode 服务任务
    spawner.spawn(usb_device_task(usb_dev).unwrap());
    spawner.spawn(usb_mavlink_task(cdc_mavlink).unwrap());
    spawner.spawn(usb_secondary_console_task(cdc_console).unwrap());
    spawner.spawn(rt_loop::diag_uart_task(dbg_uart).unwrap());
    spawner.spawn(fram_save_task(fram_dev).unwrap());
    spawner.spawn(
        blackbox_sd_task(p.SDMMC1, p.PC12, p.PD2, p.PC8, p.PC9, p.PC10, p.PC11).unwrap(),
    );

    // 12. 配置中断优先级分层 (TIM2=P0 > TIM7=P2 > OTG_FS=P6 > SDMMC1=P8) 并启动 1 kHz 硬实时控制环！
    let rt_sensors = rt_loop::RtSensors {
        spi4,
        cs_icm42688,
        cs_ms5611_imu,
        icm42688_ok,
        baro_prom,
        baro_ok,
        spi1,
        cs_icm20689_1,
        cs_rm3100,
        icm20689_1_ok,
        rm3100_ok,
        spi6,
        cs_icm20689_2: cs_icm20689_board,
        icm20689_2_ok,
    };
    let rt_spawner = rt_loop::start_rt_executor();
    rt_spawner.spawn(rt_loop::rt_control_loop_task(rt_sensors, pwm_out, boot_params).unwrap());

    // Thread-mode 主任务让出 CPU，全权由中断优先级与异步任务调度
    core::future::pending::<()>().await;
}
