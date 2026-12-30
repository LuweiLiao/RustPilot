#![no_std]
#![no_main]

//! RustPilot CUAV X7+ (STM32H743 Rev V @ 480 MHz) 全栈实机固件 v0.3
//!
//! 集成全套 ArduPilot 兼容飞控功能（纯 Rust 零 C 代码、零动态堆分配）：
//! - **Bootloader 保留**：App 链接于 `0x08020000`，保留原厂 128 KB ArduPilot Bootloader；
//!   裸汇编 `__pre_init` 切回 `MSP` 单栈、开启 Cortex-M7 L1 I-Cache、480 MHz `PLL1` + 48 MHz 晶振锁相 `PLL3_Q`
//! - **P2 抢占式 1 kHz 硬实时环（`TIM7` `InterruptExecutor`）**：
//!   三冗余 IMU（ICM-42688-P + 2× ICM-20689）→ `MultiImuVoter` → 64 点 FFT 动态谐波陷波
//!   → 1 kHz 捷联推演 + 250 Hz 15 态 Joseph `EskfCore` + 50 Hz MS5611 气压 + 磁罗盘/GNSS 融合
//!   → `FlightModeManager`（全模式/航点任务/电子围栏/RTL/L1/TECS/VTOL）→ 11 机型 `DynamicAllocator` → 8 路硬件 PWM
//! - **全栈外设与地面站服务（Thread Mode）**：
//!   * `I2C3` (`PH7/PH8`) 板载 IST8310 / QMC5883L 50 Hz 磁罗盘
//!   * `UART8` (`PE0/PE1`) CRSF/ELRS & SBUS 遥控接收 + 500 ms Failsafe 看门狗
//!   * `USART1` (`PB7/PB6`) u-blox UBX GPS `NAV-PVT` 解析
//!   * `FDCAN1` (`PI9/PH13`, 1 Mbps) 纯 `no_std` DroneCAN 节点
//!   * `USART6` (`PG9/PG14`) MSP DisplayPort OSD 10 Hz HUD 输出
//!   * 零堆分配纯 Rust WebAssembly 1.0 燃料计费脚本沙箱（`RustPilotWasmVm<2048>`）
//!   * 32 KB SPI2 FRAM (`FM25V02A`) 掉电安全 A/B 双槽 CRC32 持久化（64 项 ArduPilot 标准参数）
//!   * SDMMC1 4-bit / `.bss` RAM 双模 13 类 DataFlash 黑匣子 + 纯 `no_std` MAVFTP
//!   * 双 USB CDC ACM (`1209:5740`)：完整 QGC/Mission Planner 协议（`AUTOPILOT_VERSION`/`MISSION_*`/`SET_MODE`/全量遥测/MAVFTP）

#[allow(dead_code)]
mod fram;
mod periph;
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
use embassy_stm32::can::{self, CanConfigurator};
use embassy_stm32::gpio::{Level, Output, OutputOpenDrain, Speed};
use embassy_stm32::i2c::{Config as I2cConfig, I2c};
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllDiv, PllMul, PllPreDiv, PllSource, Sysclk,
    VoltageScale,
};
use embassy_stm32::spi::{Config as SpiConfig, Mode as SpiMode, Phase, Polarity, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{self, BufferedUart, Config as UartConfig, Uart};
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
    encode_command_ack_targeted, encode_scaled_imu, encode_scaled_pressure,
    encode_servo_output_raw, encode_statustext, encode_sys_status, ParsedCommandLong,
    RebootAction, ScaledImu, SysStatus, MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED,
    MAV_RESULT_UNSUPPORTED, MAV_SEVERITY_INFO, MAV_SYS_STATUS_SENSOR_3D_ACCEL,
    MAV_SYS_STATUS_SENSOR_3D_GYRO, MAV_SYS_STATUS_SENSOR_3D_MAG,
    MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION,
    MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS,
};
use rp_ap_compat::mavlink_gcs::{
    decode_gcs_mavlink_v2, encode_autopilot_version, encode_ekf_status_report,
    encode_global_position_int, encode_gps_raw_int, encode_mission_ack, encode_mission_count,
    encode_mission_current, encode_mission_item_int, encode_mission_request_int,
    encode_rc_channels, encode_vfr_hud, AutopilotVersion, EkfStatusReport, GcsInboundFrame,
    GlobalPositionInt, GpsRawInt, MissionItemInt, RcChannels, VfrHud, EKF_ATTITUDE,
    EKF_POS_HORIZ_ABS, EKF_POS_VERT_ABS, EKF_VELOCITY_HORIZ, EKF_VELOCITY_VERT,
    MAV_MISSION_ACCEPTED, MAV_MISSION_INVALID_SEQUENCE, MAV_MISSION_NO_SPACE,
    MAV_MISSION_TYPE_MISSION,
};
use rp_ap_compat::{encode_attitude, encode_heartbeat, encode_param_value};
use rp_drivers::ms5611::Ms5611Prom;
use rp_drivers::{icm20689, icm42688p, rm3100};
use rp_flight_core::{MissionItem, MissionStore};
use rp_logger::BlackboxStore;
use rp_params::CoreParams;
use rp_vehicles::{from_ardupilot_custom_mode, to_ardupilot_custom_mode};

bind_interrupts!(struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
    SDMMC1 => sdmmc::InterruptHandler<peripherals::SDMMC1>;
    FDCAN1_IT0 => can::IT0InterruptHandler<peripherals::FDCAN1>;
    FDCAN1_IT1 => can::IT1InterruptHandler<peripherals::FDCAN1>;
    USART1 => usart::BufferedInterruptHandler<peripherals::USART1>;
    UART8 => usart::BufferedInterruptHandler<peripherals::UART8>;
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
// 全局共享低优先级状态（BLACKBOX 全零初值落入 .bss，零 Flash 占用！）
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

const MAV_CMD_DO_SET_MODE: u16 = 176;
const MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES: u16 = 520;
const MSG_ID_AUTOPILOT_VERSION_U32: u32 = 148;

static LED_STATE: AtomicU8 = AtomicU8::new(NotifyLedState::Initializing as u8);
static FRAM_SAVE_SEQ: AtomicU32 = AtomicU32::new(0);
static SD_MODE_CARD: AtomicBool = AtomicBool::new(false);
static PENDING_PARAM_DUMP: AtomicBool = AtomicBool::new(false);
static PENDING_PARAM_IDX: AtomicU8 = AtomicU8::new(0xFF);
static PENDING_REBOOT_MODE: AtomicU8 = AtomicU8::new(0);
static USB_RX_BYTES: AtomicU32 = AtomicU32::new(0);
static USB_RX_FRAMES: AtomicU32 = AtomicU32::new(0);

static SHARED_PARAMS: Mutex<CriticalSectionRawMutex, CoreParams> =
    Mutex::new(CoreParams::const_default());
static FRAM_SAVE_SIGNAL: Signal<CriticalSectionRawMutex, CoreParams> = Signal::new();
static BOOT_REPORT: Mutex<CriticalSectionRawMutex, String<768>> = Mutex::new(String::new());
static BLACKBOX: Mutex<CriticalSectionRawMutex, BlackboxStore<32768>> =
    Mutex::new(BlackboxStore::new());
static MAVFTP: Mutex<CriticalSectionRawMutex, MavFtpServer<4>> =
    Mutex::new(MavFtpServer::new());

/// GCS 侧航点镜像与上传事务状态（支持完整 MISSION_COUNT / REQUEST_INT / ITEM_INT 握手）
struct GcsMissionState {
    store: MissionStore<64>,
    upload_active: bool,
    upload_expected: u16,
    upload_next_seq: u16,
}

static GCS_MISSION: Mutex<CriticalSectionRawMutex, Option<GcsMissionState>> = Mutex::new(None);

#[derive(Copy, Clone)]
struct MavReplyFrame {
    buf: [u8; 280],
    len: usize,
}

static MAV_REPLY_CH: Channel<CriticalSectionRawMutex, MavReplyFrame, 8> = Channel::new();

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    loop {
        cortex_m::asm::nop();
    }
}

// ============================================================================
// 基础硬件辅助函数（启动自检期）
// ============================================================================

fn uart_print(uart: &mut Uart<'_, embassy_stm32::mode::Blocking>, s: &str) {
    let _ = uart.blocking_write(s.as_bytes());
}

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
    let _ = spi.blocking_write(&[rp_drivers::ms5611::CMD_RESET]);
    cs.set_high();
    cortex_m::asm::delay(2_400_000);
    let mut prom = [0u16; 8];
    for (idx, slot) in prom.iter_mut().enumerate() {
        let mut buf = [rp_drivers::ms5611::CMD_PROM_BASE + (idx as u8) * 2, 0, 0];
        cs.set_low();
        let _ = spi.blocking_transfer_in_place(&mut buf);
        cs.set_high();
        *slot = u16::from_be_bytes([buf[1], buf[2]]);
    }
    prom
}

fn read_stm32_uid_words() -> (u32, u32, u32) {
    const UID_BASE: usize = 0x1FF1_E800;
    unsafe {
        (
            core::ptr::read_volatile(UID_BASE as *const u32),
            core::ptr::read_volatile((UID_BASE + 4) as *const u32),
            core::ptr::read_volatile((UID_BASE + 8) as *const u32),
        )
    }
}

fn format_stm32_uid(out: &mut String<32>) {
    let (w0, w1, w2) = read_stm32_uid_words();
    let _ = write!(out, "{:08X}{:08X}{:08X}", w0, w1, w2);
}

fn stm32_uid_u64() -> u64 {
    let (w0, w1, _) = read_stm32_uid_words();
    ((w1 as u64) << 32) | (w0 as u64)
}

async fn write_usb_frame(
    tx: &mut CdcSender<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
    data: &[u8],
) -> Result<(), embassy_usb::driver::EndpointError> {
    for chunk in data.chunks(64) {
        tx.write_packet(chunk).await?;
    }
    if !data.is_empty() && data.len().is_multiple_of(64) {
        tx.write_packet(&[]).await?;
    }
    Ok(())
}

// ============================================================================
// 低优先级异步任务（RGB / FRAM / SD 黑匣子 / 双 USB CDC）
// ============================================================================

#[embassy_executor::task]
async fn rgb_notify_task(
    mut r: OutputOpenDrain<'static>,
    mut g: OutputOpenDrain<'static>,
    mut b: OutputOpenDrain<'static>,
) -> ! {
    let set_rgb = |r: &mut OutputOpenDrain<'static>,
                   g: &mut OutputOpenDrain<'static>,
                   b: &mut OutputOpenDrain<'static>,
                   on_r: bool,
                   on_g: bool,
                   on_b: bool| {
        if on_r { r.set_low(); } else { r.set_high(); }
        if on_g { g.set_low(); } else { g.set_high(); }
        if on_b { b.set_low(); } else { b.set_high(); }
    };

    let mut phase: u8 = 0;
    loop {
        let st = LED_STATE.load(Ordering::Relaxed);
        match st {
            0 => {
                match phase % 3 {
                    0 => set_rgb(&mut r, &mut g, &mut b, true, false, false),
                    1 => set_rgb(&mut r, &mut g, &mut b, false, false, true),
                    _ => set_rgb(&mut r, &mut g, &mut b, false, true, false),
                }
                Timer::after_millis(120).await;
            }
            1 => {
                let on = (phase % 2) == 0;
                set_rgb(&mut r, &mut g, &mut b, on, on, false);
                Timer::after_millis(150).await;
            }
            2 => {
                let on = (phase % 2) == 0;
                set_rgb(&mut r, &mut g, &mut b, false, false, on);
                Timer::after_millis(500).await;
            }
            3 => {
                set_rgb(&mut r, &mut g, &mut b, false, true, false);
                Timer::after_millis(250).await;
            }
            _ => {
                let on = (phase % 2) == 0;
                set_rgb(&mut r, &mut g, &mut b, on, false, false);
                Timer::after_millis(120).await;
            }
        }
        phase = phase.wrapping_add(1);
    }
}

#[embassy_executor::task]
async fn fram_save_task(mut fram_dev: fram::Fram32k<'static>) -> ! {
    loop {
        let new_params = FRAM_SAVE_SIGNAL.wait().await;
        if let Ok(rep) = fram_dev.save_params(&new_params) {
            FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
        }
    }
}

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
            if sample_count.is_multiple_of(5) {
                bb.log_xkf1(
                    s.time_us,
                    [s.roll_deg, s.pitch_deg, s.yaw_deg],
                    s.vel_ned,
                );
                bb.log_vibe(s.time_us, s.vibe_mps2, s.clip_count);
            }
            if session.is_sd_ready() {
                let mut sec = [0u8; 512];
                if bb.drain_block_512(&mut sec) {
                    pending_sector = Some(sec);
                }
            }
        }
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
        join(tx.wait_connection(), rx.wait_connection()).await;
        rt_loop::set_usb_connected_hint(true);

        {
            let mut pkt = [0u8; 96];
            if let Some(n) = encode_statustext(
                1,
                1,
                seq,
                MAV_SEVERITY_INFO,
                "RustPilot X7+ v0.3 Full-Stack Ready",
                &mut pkt,
            ) {
                seq = seq.wrapping_add(1);
                let _ = write_usb_frame(&mut tx, &pkt[..n]).await;
            }
        }

        let tx_fut = async {
            let mut next_tick = Instant::now() + Duration::from_millis(50); // 20 Hz 基准
            let mut tick_idx: u32 = 0;
            let mut pkt = [0u8; 280];
            loop {
                // 优先零延迟排空全部 COMMAND_ACK / AUTOPILOT_VERSION / MISSION / MAVFTP 回复帧
                while let Ok(reply) = MAV_REPLY_CH.try_receive() {
                    if write_usb_frame(&mut tx, &reply.buf[..reply.len]).await.is_err() {
                        return;
                    }
                }

                let reboot_mode = PENDING_REBOOT_MODE.swap(0, Ordering::Relaxed);
                if reboot_mode == 1 || reboot_mode == 3 {
                    Timer::after_millis(120).await;
                    cortex_m::peripheral::SCB::sys_reset();
                }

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
                        if next_tick <= now {
                            next_tick = now + Duration::from_millis(50);
                        }
                    }
                }

                let snap = rt_loop::read_snapshot();
                let boot_ms = (Instant::now().as_micros() / 1000) as u32;

                // 1 Hz: HEARTBEAT + SYS_STATUS + EKF_STATUS_REPORT + MISSION_CURRENT
                if tick_idx % 20 == 0 {
                    if let Some(n) = encode_heartbeat(
                        1,
                        1,
                        seq,
                        snap.vehicle_class,
                        snap.mode,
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
                        voltage_battery_mv: 5000,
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

                    let mut ekf_flags = 0u16;
                    if snap.imu_healthy {
                        ekf_flags |= EKF_ATTITUDE;
                    }
                    if snap.baro_ok {
                        ekf_flags |= EKF_POS_VERT_ABS | EKF_VELOCITY_VERT;
                    }
                    if snap.gps_fix_type >= 3 {
                        ekf_flags |= EKF_POS_HORIZ_ABS | EKF_VELOCITY_HORIZ;
                    }
                    let ekf_rep = EkfStatusReport {
                        velocity_variance: 0.02,
                        pos_horiz_variance: if snap.gps_fix_type >= 3 { 0.05 } else { 1.0 },
                        pos_vert_variance: 0.03,
                        compass_variance: if snap.mag_ok { 0.04 } else { 1.0 },
                        terrain_alt_variance: 0.0,
                        flags: ekf_flags,
                    };
                    if let Some(n) = encode_ekf_status_report(1, 1, seq, &ekf_rep, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }

                    if let Some(n) = encode_mission_current(1, 1, seq, snap.mission_seq, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // 2 Hz: GPS_RAW_INT
                if tick_idx % 10 == 3 {
                    let gps_msg = GpsRawInt {
                        time_usec: snap.timestamp_us,
                        lat: snap.gps_lat_e7,
                        lon: snap.gps_lon_e7,
                        alt: snap.gps_alt_mm,
                        eph: (snap.gps_pdop * 100.0).min(65535.0) as u16,
                        epv: u16::MAX,
                        vel: (snap.gps_groundspeed_mps * 100.0).min(65535.0) as u16,
                        cog: u16::MAX,
                        fix_type: snap.gps_fix_type,
                        satellites_visible: snap.gps_sats,
                    };
                    if let Some(n) = encode_gps_raw_int(1, 1, seq, &gps_msg, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // 20 Hz: ATTITUDE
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

                // 10 Hz: SCALED_IMU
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

                // 5 Hz: SCALED_PRESSURE + SERVO_OUTPUT_RAW + GLOBAL_POSITION_INT + VFR_HUD + RC_CHANNELS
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
                    let mut hdg_deg = snap.yaw_rad * (180.0 / core::f32::consts::PI);
                    if hdg_deg < 0.0 {
                        hdg_deg += 360.0;
                    }
                    let gpos = GlobalPositionInt {
                        time_boot_ms: boot_ms,
                        lat: snap.gps_lat_e7,
                        lon: snap.gps_lon_e7,
                        alt: snap.gps_alt_mm,
                        relative_alt: (snap.alt_m * 1000.0) as i32,
                        vx: (snap.vel_ned[0] * 100.0) as i16,
                        vy: (snap.vel_ned[1] * 100.0) as i16,
                        vz: (snap.vel_ned[2] * 100.0) as i16,
                        hdg: ((hdg_deg * 100.0) as u16).min(35999),
                    };
                    if let Some(n) = encode_global_position_int(1, 1, seq, &gpos, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    let hud = VfrHud {
                        airspeed: 0.0,
                        groundspeed: snap.gps_groundspeed_mps,
                        alt: snap.alt_m,
                        climb: -snap.vel_ned[2],
                        heading: (hdg_deg as i16).clamp(0, 360),
                        throttle: if snap.armed {
                            ((snap.pwm_us[0].saturating_sub(1000)) / 10).min(100)
                        } else {
                            0
                        },
                    };
                    if let Some(n) = encode_vfr_hud(1, 1, seq, &hud, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                    let mut chan18 = [u16::MAX; 18];
                    chan18[..16].copy_from_slice(&snap.rc_channels_us);
                    let rc_msg = RcChannels {
                        time_boot_ms: boot_ms,
                        chan_raw: chan18,
                        chancount: 16,
                        rssi: snap.rc_rssi,
                    };
                    if let Some(n) = encode_rc_channels(1, 1, seq, &rc_msg, &mut pkt) {
                        seq = seq.wrapping_add(1);
                        if write_usb_frame(&mut tx, &pkt[..n]).await.is_err() {
                            break;
                        }
                    }
                }

                // PARAM_REQUEST_LIST 全表下发（64 项 ArduPilot 标准参数）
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

                // 单条 PARAM_SET / PARAM_REQUEST_READ 回包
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

                            loop {
                                if acc_len < 3 {
                                    break;
                                }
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
                                if let Some(parsed) = decode_gcs_mavlink_v2(&frame_copy[..expect]) {
                                    USB_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                    handle_gcs_frame(parsed, &frame_copy[..expect], &mut reply_seq)
                                        .await;
                                    resync_next_stx(&mut acc, &mut acc_len, expect);
                                } else {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                }
                            }
                        }
                    }
                    Err(_) => break,
                }
            }
        };

        select(tx_fut, rx_fut).await;
        rt_loop::set_usb_connected_hint(false);
    }
}

fn push_reply(buf: [u8; 280], len: usize) {
    let _ = MAV_REPLY_CH.try_send(MavReplyFrame { buf, len });
}

async fn handle_gcs_frame(frame: GcsInboundFrame, raw_frame: &[u8], reply_seq: &mut u8) {
    match frame {
        GcsInboundFrame::ParamRequestList { .. } => {
            PENDING_PARAM_DUMP.store(true, Ordering::Relaxed);
        }
        GcsInboundFrame::ParamRequestRead(req) => {
            let idx_opt = if req.param_index >= 0 {
                let i = req.param_index as usize;
                if i < CoreParams::param_count() {
                    Some(i)
                } else {
                    None
                }
            } else {
                core::str::from_utf8(&req.param_id[..req.param_id_len])
                    .ok()
                    .and_then(CoreParams::find_index)
            };
            if let Some(idx) = idx_opt {
                let params = *SHARED_PARAMS.lock().await;
                let mut buf = [0u8; 280];
                if let Some(n) = encode_param_value(1, 1, *reply_seq, &params, idx, &mut buf) {
                    *reply_seq = reply_seq.wrapping_add(1);
                    push_reply(buf, n);
                }
            }
        }
        GcsInboundFrame::ParamSet {
            name_buf,
            name_len,
            value,
            ..
        } => {
            if let Ok(name) = core::str::from_utf8(&name_buf[..name_len]) {
                let updated = {
                    let mut params = SHARED_PARAMS.lock().await;
                    params
                        .set_ap_by_name(name, value)
                        .ok()
                        .map(|idx| (idx, *params))
                };
                if let Some((idx, new_params)) = updated {
                    rt_loop::notify_param_update(new_params);
                    FRAM_SAVE_SIGNAL.signal(new_params);
                    PENDING_PARAM_IDX.store(idx as u8, Ordering::Relaxed);
                }
            }
        }
        GcsInboundFrame::SetMode(sm) => {
            let snap = rt_loop::read_snapshot();
            if let Some(new_mode) = from_ardupilot_custom_mode(snap.vehicle_class, sm.custom_mode) {
                rt_loop::request_mode_switch(new_mode);
                let mut bb = BLACKBOX.lock().await;
                bb.log_mode(
                    Instant::now().as_micros(),
                    to_ardupilot_custom_mode(snap.vehicle_class, new_mode) as u8,
                    1,
                );
            }
        }
        GcsInboundFrame::CommandLong(cmd) => {
            let result = match cmd.parse() {
                ParsedCommandLong::ArmDisarm { arm, .. } => {
                    let mut ci = rt_loop::read_control_input();
                    ci.arm_request = arm;
                    rt_loop::publish_control_input(ci);
                    if arm && ci.rc.failsafe {
                        MAV_RESULT_DENIED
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
                ParsedCommandLong::RequestMessage { message_id, .. } => {
                    if message_id == MSG_ID_AUTOPILOT_VERSION_U32 {
                        let ver = AutopilotVersion::rustpilot(
                            0,
                            3,
                            0,
                            0x1209,
                            0x5740,
                            stm32_uid_u64(),
                        );
                        let mut buf = [0u8; 280];
                        if let Some(n) =
                            encode_autopilot_version(1, 1, *reply_seq, &ver, &mut buf)
                        {
                            *reply_seq = reply_seq.wrapping_add(1);
                            push_reply(buf, n);
                        }
                    }
                    MAV_RESULT_ACCEPTED
                }
                ParsedCommandLong::Other { command, params } => {
                    if command == MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES {
                        let ver = AutopilotVersion::rustpilot(
                            0,
                            3,
                            0,
                            0x1209,
                            0x5740,
                            stm32_uid_u64(),
                        );
                        let mut buf = [0u8; 280];
                        if let Some(n) =
                            encode_autopilot_version(1, 1, *reply_seq, &ver, &mut buf)
                        {
                            *reply_seq = reply_seq.wrapping_add(1);
                            push_reply(buf, n);
                        }
                        MAV_RESULT_ACCEPTED
                    } else if command == MAV_CMD_DO_SET_MODE {
                        let snap = rt_loop::read_snapshot();
                        let custom = params[1].max(0.0) as u32;
                        if let Some(new_mode) =
                            from_ardupilot_custom_mode(snap.vehicle_class, custom)
                        {
                            rt_loop::request_mode_switch(new_mode);
                            let mut bb = BLACKBOX.lock().await;
                            bb.log_mode(Instant::now().as_micros(), custom as u8, 2);
                            MAV_RESULT_ACCEPTED
                        } else {
                            MAV_RESULT_DENIED
                        }
                    } else {
                        MAV_RESULT_UNSUPPORTED
                    }
                }
            };

            let mut buf = [0u8; 280];
            if let Some(n) = encode_command_ack_targeted(
                1,
                1,
                *reply_seq,
                cmd.command,
                result,
                cmd.src_sys_id,
                cmd.src_comp_id,
                &mut buf,
            ) {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply(buf, n);
            }
        }
        GcsInboundFrame::MissionRequestList(req) => {
            let count = {
                let mut guard = GCS_MISSION.lock().await;
                let st = guard.get_or_insert_with(|| GcsMissionState {
                    store: MissionStore::new(),
                    upload_active: false,
                    upload_expected: 0,
                    upload_next_seq: 0,
                });
                st.store.len() as u16
            };
            let mut buf = [0u8; 280];
            if let Some(n) = encode_mission_count(
                1,
                1,
                *reply_seq,
                count,
                req.src_sys_id,
                req.src_comp_id,
                MAV_MISSION_TYPE_MISSION,
                &mut buf,
            ) {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply(buf, n);
            }
        }
        GcsInboundFrame::MissionRequestInt(req) => {
            let item_opt = {
                let mut guard = GCS_MISSION.lock().await;
                let st = guard.get_or_insert_with(|| GcsMissionState {
                    store: MissionStore::new(),
                    upload_active: false,
                    upload_expected: 0,
                    upload_next_seq: 0,
                });
                st.store.get_item(req.seq as usize).copied()
            };
            if let Some(it) = item_opt {
                let wire = MissionItemInt {
                    src_sys_id: 1,
                    src_comp_id: 1,
                    param1: it.params[0],
                    param2: it.params[1],
                    param3: it.params[2],
                    param4: it.params[3],
                    x: it.x_lat_1e7,
                    y: it.y_lon_1e7,
                    z: it.z_alt_m,
                    seq: it.seq,
                    command: it.command,
                    target_system: req.src_sys_id,
                    target_component: req.src_comp_id,
                    frame: it.frame,
                    current: it.current as u8,
                    autocontinue: it.autocontinue as u8,
                    mission_type: MAV_MISSION_TYPE_MISSION,
                };
                let mut buf = [0u8; 280];
                if let Some(n) = encode_mission_item_int(1, 1, *reply_seq, &wire, &mut buf) {
                    *reply_seq = reply_seq.wrapping_add(1);
                    push_reply(buf, n);
                }
            }
        }
        GcsInboundFrame::MissionCount(mc) => {
            let mut buf = [0u8; 280];
            if mc.count > 64 {
                if let Some(n) = encode_mission_ack(
                    1,
                    1,
                    *reply_seq,
                    mc.src_sys_id,
                    mc.src_comp_id,
                    MAV_MISSION_NO_SPACE,
                    mc.mission_type,
                    &mut buf,
                ) {
                    *reply_seq = reply_seq.wrapping_add(1);
                    push_reply(buf, n);
                }
                return;
            }
            {
                let mut guard = GCS_MISSION.lock().await;
                let st = guard.get_or_insert_with(|| GcsMissionState {
                    store: MissionStore::new(),
                    upload_active: false,
                    upload_expected: 0,
                    upload_next_seq: 0,
                });
                st.store.clear();
                st.store.set_expected_count(mc.count);
                st.upload_expected = mc.count;
                st.upload_next_seq = 0;
                st.upload_active = mc.count > 0;
            }
            rt_loop::push_mission_sync(rt_loop::MissionSyncCmd::Clear);

            if mc.count == 0 {
                if let Some(n) = encode_mission_ack(
                    1,
                    1,
                    *reply_seq,
                    mc.src_sys_id,
                    mc.src_comp_id,
                    MAV_MISSION_ACCEPTED,
                    mc.mission_type,
                    &mut buf,
                ) {
                    *reply_seq = reply_seq.wrapping_add(1);
                    push_reply(buf, n);
                }
            } else if let Some(n) = encode_mission_request_int(
                1,
                1,
                *reply_seq,
                0,
                mc.src_sys_id,
                mc.src_comp_id,
                mc.mission_type,
                &mut buf,
            ) {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply(buf, n);
            }
        }
        GcsInboundFrame::MissionItemInt(item) => {
            let mut buf = [0u8; 280];
            let next_action = {
                let mut guard = GCS_MISSION.lock().await;
                let st = guard.get_or_insert_with(|| GcsMissionState {
                    store: MissionStore::new(),
                    upload_active: false,
                    upload_expected: 0,
                    upload_next_seq: 0,
                });
                if !st.upload_active || item.seq != st.upload_next_seq {
                    Err(MAV_MISSION_INVALID_SEQUENCE)
                } else {
                    let mi = MissionItem {
                        seq: item.seq,
                        frame: item.frame,
                        command: item.command,
                        current: item.current != 0,
                        autocontinue: item.autocontinue != 0,
                        params: [item.param1, item.param2, item.param3, item.param4],
                        x_lat_1e7: item.x,
                        y_lon_1e7: item.y,
                        z_alt_m: item.z,
                    };
                    let _ = st.store.set_item(mi);
                    rt_loop::push_mission_sync(rt_loop::MissionSyncCmd::SetItem(mi));
                    st.upload_next_seq += 1;
                    if st.upload_next_seq >= st.upload_expected {
                        st.upload_active = false;
                        Ok(None) // 全部接收完成 -> ACK
                    } else {
                        Ok(Some(st.upload_next_seq))
                    }
                }
            };

            match next_action {
                Ok(Some(next_seq)) => {
                    if let Some(n) = encode_mission_request_int(
                        1,
                        1,
                        *reply_seq,
                        next_seq,
                        item.src_sys_id,
                        item.src_comp_id,
                        item.mission_type,
                        &mut buf,
                    ) {
                        *reply_seq = reply_seq.wrapping_add(1);
                        push_reply(buf, n);
                    }
                }
                Ok(None) => {
                    if let Some(n) = encode_mission_ack(
                        1,
                        1,
                        *reply_seq,
                        item.src_sys_id,
                        item.src_comp_id,
                        MAV_MISSION_ACCEPTED,
                        item.mission_type,
                        &mut buf,
                    ) {
                        *reply_seq = reply_seq.wrapping_add(1);
                        push_reply(buf, n);
                    }
                }
                Err(code) => {
                    if let Some(n) = encode_mission_ack(
                        1,
                        1,
                        *reply_seq,
                        item.src_sys_id,
                        item.src_comp_id,
                        code,
                        item.mission_type,
                        &mut buf,
                    ) {
                        *reply_seq = reply_seq.wrapping_add(1);
                        push_reply(buf, n);
                    }
                }
            }
        }
        GcsInboundFrame::MissionClearAll(clr) => {
            {
                let mut guard = GCS_MISSION.lock().await;
                if let Some(st) = guard.as_mut() {
                    st.store.clear();
                    st.upload_active = false;
                }
            }
            rt_loop::push_mission_sync(rt_loop::MissionSyncCmd::Clear);
            let mut buf = [0u8; 280];
            if let Some(n) = encode_mission_ack(
                1,
                1,
                *reply_seq,
                clr.src_sys_id,
                clr.src_comp_id,
                MAV_MISSION_ACCEPTED,
                clr.mission_type,
                &mut buf,
            ) {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply(buf, n);
            }
        }
        GcsInboundFrame::FileTransferProtocol { .. } => {
            let mut buf = [0u8; 280];
            let n_opt = {
                let bb = BLACKBOX.lock().await;
                let mut ftp = MAVFTP.lock().await;
                ftp.handle_mavlink_frame(&*bb, 1, 1, *reply_seq, raw_frame, &mut buf)
            };
            if let Some(n) = n_opt {
                *reply_seq = reply_seq.wrapping_add(1);
                push_reply(buf, n);
            }
        }
    }
}

#[embassy_executor::task]
async fn usb_secondary_console_task(
    mut class: CdcAcmClass<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) {
    let mut line: String<256> = String::new();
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
                "[X7+ v0.3] loops={} imu={}({:03b}) rpy=({:+.2},{:+.2},{:+.2}) alt={:+.2}m P={:.1}hPa jit={}us exec={}us fft={:.0}Hz wasm={}/{}f can={}/{} wp={} fram#{} rx={}/{} log={}\r",
                snap.loop_count,
                snap.active_imu,
                snap.imu_healthy_mask,
                snap.roll_rad * rad2deg,
                snap.pitch_rad * rad2deg,
                snap.yaw_rad * rad2deg,
                snap.alt_m,
                snap.pressure_pa * 0.01,
                snap.max_jitter_us,
                snap.max_exec_us,
                snap.fft_peak_hz,
                periph::WASM_STEPS.load(Ordering::Relaxed),
                periph::WASM_LAST_FUEL.load(Ordering::Relaxed),
                periph::CAN_TX_FRAMES.load(Ordering::Relaxed),
                periph::CAN_RX_FRAMES.load(Ordering::Relaxed),
                snap.mission_count,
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
// 主入口（保留原厂 128 KB Bootloader，App 位于 0x08020000）
// ============================================================================

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // 1. 清理 Bootloader 遗留态 + 开启 Cortex-M7 L1 I-Cache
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
        let mut cp = cortex_m::Peripherals::steal();
        cp.SCB.enable_icache();
        cortex_m::interrupt::enable();
    }

    // 2. 配置 STM32H743 Rev V 时钟树：480 MHz PLL1 + 48.000 MHz PLL3_Q (USB) + 48 MHz PLL1_Q (SPI/FDCAN/SDMMC)
    let mut config = embassy_stm32::Config::default();
    config.rcc.voltage_scale = VoltageScale::Scale0;
    config.rcc.hse = Some(Hse {
        freq: Hertz(16_000_000),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV2,   // 8 MHz
        mul: PllMul::MUL120,       // 960 MHz VCO
        divp: Some(PllDiv::DIV2),  // 480 MHz SYSCLK
        divq: Some(PllDiv::DIV20), // 48 MHz SPI1/2/3 & SDMMC1 & FDCAN1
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
    config.rcc.mux.fdcansel = embassy_stm32::rcc::mux::Fdcansel::PLL1_Q;

    let p = embassy_stm32::init(config);

    // 3. 启动 ArduPilot 风格板载 RGB LED 状态机
    let led_r = OutputOpenDrain::new(p.PI5, Level::High, Speed::Low);
    let led_g = OutputOpenDrain::new(p.PI6, Level::High, Speed::Low);
    let led_b = OutputOpenDrain::new(p.PI7, Level::High, Speed::Low);
    spawner.spawn(rgb_notify_task(led_r, led_g, led_b).unwrap());

    // 4. 全部片选拉高 + 使能传感器/外设/CAN 供电轨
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
    let _can1_silent = Output::new(p.PH2, Level::Low, Speed::Low); // LOW = CAN1 收发器使能

    // 5. 初始化 8 路硬件 PWM（M1..M4=1000us, M5..M8=1500us 安全预装载）
    let pwm_out = pwm::X7PwmOutputs::new(
        p.TIM5, p.PH10, p.PH11, p.PH12, p.PI0, p.TIM4, p.PD12, p.PD13, p.PD14, p.PD15,
    );

    // 6. UART7 诊断口初始化
    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = 115_200;
    let mut dbg_uart = Uart::new_blocking(p.UART7, p.PF6, p.PE8, uart_cfg).unwrap();

    let mut uid_str: String<32> = String::new();
    format_stm32_uid(&mut uid_str);
    uart_print(
        &mut dbg_uart,
        "\r\n=== RustPilot v0.3 | CUAV X7+ Full-Stack (64 Params + Wasm + DroneCAN + UBX + CRSF + OSD) ===\r\n",
    );

    Timer::after_millis(80).await;

    // 7. 初始化 4 条 SPI 总线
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

    // 8. 32 KB SPI2 FRAM 自检 + 恢复 64 项 ArduPilot 标准参数
    let mut fram_dev = fram::Fram32k::new(spi2, cs_fram);
    let fram_rdid = fram_dev.read_id().unwrap_or([0u8; 9]);
    let fram_ok = fram::Fram32k::is_fm25v02_id(&fram_rdid);
    let mut boot_params = CoreParams::const_default();
    let fram_load_tag = match fram_dev.load_params(&mut boot_params) {
        Ok(rep) => {
            FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
            "LOADED"
        }
        Err(_) => "DEFAULTS",
    };
    *SHARED_PARAMS.lock().await = boot_params;

    // 9. 三冗余 IMU + 双 MS5611 气压 + RM3100 + I2C3 板载罗盘自检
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
        let _ = spi1.set_config(&spi46_cfg);
    }

    // 探测板载 I2C3 (PH7/PH8) 磁罗盘（IST8310 / QMC5883L）
    let mut i2c3_cfg = I2cConfig::default();
    i2c3_cfg.frequency = Hertz(400_000);
    let mut i2c3 = I2c::new_blocking(p.I2C3, p.PH7, p.PH8, i2c3_cfg);
    let i2c_mag_kind = periph::probe_i2c_compass(&mut i2c3);

    // 10. 启动外设总线：UART8 RC(CRSF/SBUS) + USART1 GPS(UBX) + FDCAN1 DroneCAN + USART6 OSD
    static RC_TX_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static RC_RX_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    let use_sbus = (boot_params.rc_protocols & 0x01) != 0 && (boot_params.rc_protocols & 0x200) == 0;
    let mut rc_cfg = UartConfig::default();
    rc_cfg.baudrate = if use_sbus { 100_000 } else { 420_000 };
    let rc_uart = BufferedUart::new(
        p.UART8,
        p.PE0,
        p.PE1,
        RC_TX_BUF.init([0u8; 64]),
        RC_RX_BUF.init([0u8; 128]),
        Irqs,
        rc_cfg,
    )
    .unwrap();
    let (_rc_tx, rc_rx) = rc_uart.split();

    static GPS_TX_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static GPS_RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let mut gps_cfg = UartConfig::default();
    gps_cfg.baudrate = 115_200;
    let gps_uart = BufferedUart::new(
        p.USART1,
        p.PB7,
        p.PB6,
        GPS_TX_BUF.init([0u8; 64]),
        GPS_RX_BUF.init([0u8; 256]),
        Irqs,
        gps_cfg,
    )
    .unwrap();
    let (_gps_tx, gps_rx) = gps_uart.split();

    let mut can_cfg = CanConfigurator::new(p.FDCAN1, p.PI9, p.PH13, Irqs);
    can_cfg.set_bitrate(1_000_000);
    let can1 = can_cfg.into_normal_mode();

    let mut osd_cfg = UartConfig::default();
    osd_cfg.baudrate = 115_200;
    let osd_uart = Uart::new_blocking(p.USART6, p.PG9, p.PG14, osd_cfg).unwrap();

    // 生成完整启动报告（同时写入 UART7、USB2 与 MAVFTP /SYS/BOARD.TXT）
    let mut rep_str: String<768> = String::new();
    let _ = writeln!(
        rep_str,
        "\r\n=== RustPilot v0.3 | CUAV X7+ (STM32H743 RevV @ 480MHz) ===\r\n\
         UID={} | FRAM={} ({}, seq={}, PARAMS={}, WPNAV_SPEED={:.0}cm/s)\r\n\
         [IMU ] ICM42688P=0x{:02X}({}) | ICM20689#1=0x{:02X}({}) | ICM20689#2=0x{:02X}({})\r\n\
         [BARO] MS5611_IMU C1={} crc4={} | MS5611_BRD C1={}\r\n\
         [MAG ] SPI1_RM3100=0x{:02X}({}) | I2C3={}\r\n\
         [BUS ] UART8={} | USART1=UBX_115k | FDCAN1=DroneCAN_1M | USART6=MSP_OSD | WASM=2KB_ZeroHeap\r\n\
         [PWM ] TIM5 M1..M4 @ 400Hz (1000us) | TIM4 M5..M8 @ 50Hz (1500us)\r",
        uid_str,
        if fram_ok { "FM25V02A" } else { "SPI2_FRAM" },
        fram_load_tag,
        FRAM_SAVE_SEQ.load(Ordering::Relaxed),
        CoreParams::param_count(),
        boot_params.wpnav_speed_mps * 100.0,
        icm42688_id,
        if icm42688_ok { "OK" } else { "NO" },
        icm20689_1_id,
        if icm20689_1_ok { "OK" } else { "NO" },
        icm20689_2_id,
        if icm20689_2_ok { "OK" } else { "NO" },
        ms5611_imu_raw[1],
        baro_ok as u8,
        ms5611_brd_raw[1],
        rm3100_rev,
        if rm3100_ok { "OK" } else { "NO" },
        i2c_mag_kind.as_str(),
        if use_sbus { "SBUS_100k" } else { "CRSF_420k" },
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
        bb.write_boot_header(&boot_params, "RustPilot X7+ v0.3 Full-Stack");
    }

    if icm42688_ok || icm20689_1_ok || icm20689_2_ok {
        LED_STATE.store(NotifyLedState::DisarmedReadyNoGps as u8, Ordering::Relaxed);
    } else {
        LED_STATE.store(NotifyLedState::PreArmWarn as u8, Ordering::Relaxed);
    }

    // 11. 启动双 USB CDC ACM（1209:5740）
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

    // 12. 启动全部低优先级 Thread-mode 服务任务
    spawner.spawn(usb_device_task(usb_dev).unwrap());
    spawner.spawn(usb_mavlink_task(cdc_mavlink).unwrap());
    spawner.spawn(usb_secondary_console_task(cdc_console).unwrap());
    spawner.spawn(rt_loop::diag_uart_task(dbg_uart).unwrap());
    spawner.spawn(fram_save_task(fram_dev).unwrap());
    spawner.spawn(
        blackbox_sd_task(p.SDMMC1, p.PC12, p.PD2, p.PC8, p.PC9, p.PC10, p.PC11).unwrap(),
    );
    spawner.spawn(periph::i2c3_compass_task(i2c3, i2c_mag_kind).unwrap());
    spawner.spawn(periph::rc_uart8_task(rc_rx, use_sbus).unwrap());
    spawner.spawn(periph::gps_ubx_task(gps_rx).unwrap());
    spawner.spawn(periph::dronecan_task(can1).unwrap());
    spawner.spawn(periph::osd_displayport_task(osd_uart).unwrap());
    spawner.spawn(periph::script_sandbox_task().unwrap());

    // 13. 启动 P2 抢占式 1 kHz 硬实时控制主环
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

    core::future::pending::<()>().await;
}
