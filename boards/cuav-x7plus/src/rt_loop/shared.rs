//! P1 / P2 / 外设任务共享的静态资源：通道、信号、锁，以及 DTCM / AXI / SRAM4 专用槽位。

use core::cell::Cell;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use rp_bus::{BatteryStatus, RcInput, TimestampUs};
use rp_flight_core::{LandingTargetObservation, TrafficTarget};
use rp_params::CoreParams;
use rp_protocols::ubx::GnssFix;
use rp_runtime::state::{
    Am32DirectionRequest, BlackboxSample, CalCommand, CalEvent, DiagRecord, EskfToP1Anchor,
    ExtMagSample, GnssSnapshot, GuidedAttitudeCommand, ImuDecimPacket, MissionSyncCmd,
    MotorTestCmd, RtControlInput,
};
use rp_vehicles::FlightMode;

pub fn to_runtime_power(
    p: rp_hal_stm32::power_adc::PowerReadings,
) -> rp_runtime::state::PowerReadings {
    rp_runtime::state::PowerReadings {
        batt_voltage_v: p.batt_voltage_v,
        batt_current_a: p.batt_current_a,
        vdd_5v_v: p.vdd_5v_v,
        vdd_3v3_v: p.vdd_3v3_v,
        vservo_v: p.vservo_v,
        batt_healthy: p.batt_healthy,
        timestamp_us: p.timestamp_us,
    }
}
pub fn to_hal_tone(t: rp_runtime::state::TonePattern) -> rp_hal_stm32::safety_buzzer::TonePattern {
    match t {
        rp_runtime::state::TonePattern::Startup => {
            rp_hal_stm32::safety_buzzer::TonePattern::Startup
        }
        rp_runtime::state::TonePattern::Arming => rp_hal_stm32::safety_buzzer::TonePattern::Arming,
        rp_runtime::state::TonePattern::Disarm => rp_hal_stm32::safety_buzzer::TonePattern::Disarm,
        rp_runtime::state::TonePattern::CalSuccess => {
            rp_hal_stm32::safety_buzzer::TonePattern::CalSuccess
        }
        rp_runtime::state::TonePattern::CalFail => {
            rp_hal_stm32::safety_buzzer::TonePattern::CalFail
        }
        rp_runtime::state::TonePattern::SafetyToggle => {
            rp_hal_stm32::safety_buzzer::TonePattern::SafetyToggle
        }
        rp_runtime::state::TonePattern::FailsafeWarn => {
            rp_hal_stm32::safety_buzzer::TonePattern::FailsafeWarn
        }
    }
}

pub(super) struct P1DtcmState {
    pub(super) kernel: rp_runtime::flight_kernel::FastLoopKernel,
}

pub(super) struct P2DtcmState {
    pub(super) slow: rp_runtime::flight_kernel::SlowLoopKernel,
}

#[repr(C, align(4))]
pub(super) struct AxiSpiDmaBuf {
    pub(super) spi4_tx: [u8; 16],
    pub(super) spi4_rx: [u8; 16],
    pub(super) spi4_baro_tx: [u8; 4],
    pub(super) spi4_baro_rx: [u8; 4],
    pub(super) spi1_tx: [u8; 16],
    pub(super) spi1_rx: [u8; 16],
    pub(super) spi1_mag_tx: [u8; 12],
    pub(super) spi1_mag_rx: [u8; 12],
}

#[repr(C, align(4))]
pub(super) struct Sram4Spi6BdmaBuf {
    pub(super) tx: [u8; 16],
    pub(super) rx: [u8; 16],
}

#[link_section = ".dtcm"]
static mut P1_DTCM_SLOT: MaybeUninit<P1DtcmState> = MaybeUninit::uninit();

#[link_section = ".dtcm"]
static mut P2_DTCM_SLOT: MaybeUninit<P2DtcmState> = MaybeUninit::uninit();

#[link_section = ".sram4"]
static mut SPI6_SRAM4_SLOT: MaybeUninit<Sram4Spi6BdmaBuf> = MaybeUninit::uninit();

static mut AXI_SPI_DMA_SLOT: MaybeUninit<AxiSpiDmaBuf> = MaybeUninit::uninit();

static P1_DTCM_TAKEN: AtomicBool = AtomicBool::new(false);
static P2_DTCM_TAKEN: AtomicBool = AtomicBool::new(false);

/// CUAV Bootloader 跳转应用时不会清空 DTCM。每次应用入口都显式重置单例门禁，
/// 防止上一次看门狗或调试复位留下的标志触发硬件启动断言。
pub fn reset_runtime_slots() {
    P1_DTCM_TAKEN.store(false, Ordering::Release);
    P2_DTCM_TAKEN.store(false, Ordering::Release);
}

pub(super) fn init_p1_dtcm(initial: P1DtcmState) -> &'static mut P1DtcmState {
    assert!(!P1_DTCM_TAKEN.swap(true, Ordering::AcqRel));
    // Safety: 仅由单例 P1 任务执行一次，且此前无任何引用指向 P1_DTCM_SLOT。
    unsafe {
        let ptr = core::ptr::addr_of_mut!(P1_DTCM_SLOT);
        (*ptr).write(initial)
    }
}

pub(super) fn init_p2_dtcm(initial: P2DtcmState) -> &'static mut P2DtcmState {
    assert!(!P2_DTCM_TAKEN.swap(true, Ordering::AcqRel));
    // Safety: 仅由单例 P2 任务执行一次，且此前无任何引用指向 P2_DTCM_SLOT。
    unsafe {
        let ptr = core::ptr::addr_of_mut!(P2_DTCM_SLOT);
        (*ptr).write(initial)
    }
}

pub(super) fn init_spi_dma_buffers() -> (&'static mut AxiSpiDmaBuf, &'static mut Sram4Spi6BdmaBuf) {
    // Safety: 仅由单例 P1 任务在启动时调用一次，严格隔离 DMA1(AXI) 与 BDMA(SRAM4) 内存域。
    unsafe {
        let axi = (*core::ptr::addr_of_mut!(AXI_SPI_DMA_SLOT)).write(AxiSpiDmaBuf {
            spi4_tx: [0; 16],
            spi4_rx: [0; 16],
            spi4_baro_tx: [0; 4],
            spi4_baro_rx: [0; 4],
            spi1_tx: [0; 16],
            spi1_rx: [0; 16],
            spi1_mag_tx: [0; 12],
            spi1_mag_rx: [0; 12],
        });
        let sram4 = (*core::ptr::addr_of_mut!(SPI6_SRAM4_SLOT)).write(Sram4Spi6BdmaBuf {
            tx: [0; 16],
            rx: [0; 16],
        });
        (axi, sram4)
    }
}

pub(super) static RT_CTRL_IN: CriticalSectionMutex<Cell<RtControlInput>> =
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
        rc_channels_us: [
            1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500,
            1500, 1500,
        ],
        battery: BatteryStatus {
            timestamp: TimestampUs(0),
            voltage_v: 24.0,
            current_a: 0.0,
            remaining_pct: 100,
            healthy: false,
        },
        arm_request: false,
        emergency_stop: false,
    }));

pub(super) static ESKF_TO_P1: CriticalSectionMutex<Cell<EskfToP1Anchor>> =
    CriticalSectionMutex::new(Cell::new(EskfToP1Anchor::initial()));
pub(super) static ESKF_IMU_SIGNAL: Signal<CriticalSectionRawMutex, ImuDecimPacket> = Signal::new();

pub(super) static RT_PARAMS_CACHE: CriticalSectionMutex<Cell<CoreParams>> =
    CriticalSectionMutex::new(Cell::new(CoreParams::const_default()));
pub(super) static EXT_MAG_STATE: CriticalSectionMutex<Cell<ExtMagSample>> =
    CriticalSectionMutex::new(Cell::new(ExtMagSample {
        mag_ut: [0.0; 3],
        mag_mgauss: [0; 3],
        timestamp_us: 0,
    }));
pub(super) static RAW_MAG_CAL_SAMPLE: CriticalSectionMutex<Cell<([f32; 3], u64)>> =
    CriticalSectionMutex::new(Cell::new(([0.0; 3], 0)));
pub(super) static GNSS_STATE: CriticalSectionMutex<Cell<GnssSnapshot>> =
    CriticalSectionMutex::new(Cell::new(GnssSnapshot {
        fix: GnssFix {
            timestamp: TimestampUs(0),
            i_tow_ms: 0,
            fix_type: 0,
            num_sv: 0,
            lat_deg_1e7: 0,
            lon_deg_1e7: 0,
            alt_msl_mm: 0,
            alt_ellipsoid_mm: 0,
            vel_ned_mps: [0.0; 3],
            ground_speed_mps: 0.0,
            heading_deg: 0.0,
            h_acc_m: 99.0,
            v_acc_m: 99.0,
            s_acc_mps: 99.0,
            pdop: 99.99,
            valid_fix: false,
        },
        local_ned: None,
    }));

pub(super) static P1_PARAM_SIGNAL: Signal<CriticalSectionRawMutex, CoreParams> = Signal::new();
pub(super) static P2_PARAM_SIGNAL: Signal<CriticalSectionRawMutex, CoreParams> = Signal::new();
pub(super) static BARO_ZERO_REQ: AtomicBool = AtomicBool::new(false);
pub(super) static MODE_CMD_SIGNAL: Signal<CriticalSectionRawMutex, FlightMode> = Signal::new();
pub(super) static HOME_CMD_SIGNAL: Signal<CriticalSectionRawMutex, (i32, i32, f32)> = Signal::new();
pub(super) static GUIDED_TARGET_SIGNAL: Signal<CriticalSectionRawMutex, [f32; 3]> = Signal::new();

pub(super) static GUIDED_ATTITUDE_SIGNAL: Signal<CriticalSectionRawMutex, GuidedAttitudeCommand> =
    Signal::new();
pub(super) static OBSTACLE_SECTOR_SIGNAL: Signal<CriticalSectionRawMutex, (usize, f32)> =
    Signal::new();
pub(super) static LANDING_TARGET_SIGNAL: Signal<CriticalSectionRawMutex, LandingTargetObservation> =
    Signal::new();
pub(super) static ADSB_SIGNAL: Signal<CriticalSectionRawMutex, TrafficTarget> = Signal::new();
pub(super) static CAL_CMD_SIGNAL: Signal<CriticalSectionRawMutex, CalCommand> = Signal::new();
pub(super) static MOTOR_TEST_SIGNAL: Signal<CriticalSectionRawMutex, MotorTestCmd> = Signal::new();
pub(super) static AM32_DIRECTION_SIGNAL: Signal<CriticalSectionRawMutex, Am32DirectionRequest> =
    Signal::new();
pub(super) static ESC_PASSTHROUGH_REQ: AtomicBool = AtomicBool::new(false);
pub(super) static ESC_PASSTHROUGH_ACK: AtomicBool = AtomicBool::new(false);
pub(super) static CAL_EVENT_CH: Channel<CriticalSectionRawMutex, CalEvent, 8> = Channel::new();
pub(super) static STATUS_EVENT_CH: Channel<CriticalSectionRawMutex, (u8, &'static str), 12> =
    Channel::new();
pub(super) static MISSION_CMD_CH: Channel<CriticalSectionRawMutex, MissionSyncCmd, 16> =
    Channel::new();
pub(super) static DIAG_CHANNEL: Channel<CriticalSectionRawMutex, DiagRecord, 4> = Channel::new();
pub(super) static LOG_CHANNEL: Channel<CriticalSectionRawMutex, BlackboxSample, 8> = Channel::new();
pub(super) static USB_CONNECTED_HINT: AtomicBool = AtomicBool::new(false);
#[allow(dead_code)]
pub(super) static DIAG_DROPPED: AtomicU32 = AtomicU32::new(0);
pub(super) static AUX_SERVO_OVERRIDE: CriticalSectionMutex<Cell<[u16; 4]>> =
    CriticalSectionMutex::new(Cell::new([0; 4]));
