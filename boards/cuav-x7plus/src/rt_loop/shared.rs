//! P1 / P2 / 外设任务共享的静态资源：通道、信号、锁，以及 DTCM / AXI / SRAM4 专用槽位。

use core::cell::Cell;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use rp_bus::{BatteryStatus, RcInput, TimestampUs};
use rp_flight_core::{AuthoritySource, LandingTargetObservation, TrafficTarget};
use rp_params::{CoreParams, ParamGenerations};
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

/// DTCM 单例槽位的占用标志。
struct SlotGates {
    p1: AtomicBool,
    p2: AtomicBool,
}
static SLOT_TAKEN: SlotGates = SlotGates {
    p1: AtomicBool::new(false),
    p2: AtomicBool::new(false),
};

/// CUAV Bootloader 跳转应用时不会清空 DTCM。每次应用入口都显式重置单例门禁，
/// 防止上一次看门狗或调试复位留下的标志触发硬件启动断言。
pub fn reset_runtime_slots() {
    SLOT_TAKEN.p1.store(false, Ordering::Release);
    SLOT_TAKEN.p2.store(false, Ordering::Release);
}

pub(super) fn init_p1_dtcm(initial: P1DtcmState) -> &'static mut P1DtcmState {
    assert!(!SLOT_TAKEN.p1.swap(true, Ordering::AcqRel));
    // Safety: 仅由单例 P1 任务执行一次，且此前无任何引用指向 P1_DTCM_SLOT。
    unsafe {
        let ptr = core::ptr::addr_of_mut!(P1_DTCM_SLOT);
        (*ptr).write(initial)
    }
}

pub(super) fn init_p2_dtcm(initial: P2DtcmState) -> &'static mut P2DtcmState {
    assert!(!SLOT_TAKEN.p2.swap(true, Ordering::AcqRel));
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

/// 最新值单元：写方覆盖，读方按值拷贝。
pub(super) struct RtCells {
    /// 板上参数分组代号，随 `notify_param_update*` 递增。
    pub(super) param_gens: CriticalSectionMutex<Cell<ParamGenerations>>,
    pub(super) ctrl_in: CriticalSectionMutex<Cell<RtControlInput>>,
    pub(super) params: CriticalSectionMutex<Cell<CoreParams>>,
    pub(super) ext_mag: CriticalSectionMutex<Cell<ExtMagSample>>,
    pub(super) raw_mag_cal: CriticalSectionMutex<Cell<([f32; 3], u64)>>,
    pub(super) gnss: CriticalSectionMutex<Cell<GnssSnapshot>>,
    pub(super) aux_servo: CriticalSectionMutex<Cell<[u16; 4]>>,
}
pub(super) static CELLS: RtCells = RtCells {
    param_gens: CriticalSectionMutex::new(Cell::new(ParamGenerations::new())),
    ctrl_in: CriticalSectionMutex::new(Cell::new(RtControlInput {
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
    })),
    params: CriticalSectionMutex::new(Cell::new(CoreParams::const_default())),
    ext_mag: CriticalSectionMutex::new(Cell::new(ExtMagSample {
        mag_ut: [0.0; 3],
        mag_mgauss: [0; 3],
        timestamp_us: 0,
    })),
    raw_mag_cal: CriticalSectionMutex::new(Cell::new(([0.0; 3], 0))),
    gnss: CriticalSectionMutex::new(Cell::new(GnssSnapshot {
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
    })),
    aux_servo: CriticalSectionMutex::new(Cell::new([0; 4])),
};

/// P1 与 P2 两个环之间的数据通路。
pub(super) struct LoopLink {
    pub(super) eskf_to_p1: CriticalSectionMutex<Cell<EskfToP1Anchor>>,
    pub(super) imu_to_p2: Signal<CriticalSectionRawMutex, ImuDecimPacket>,
}
pub(super) static LINK: LoopLink = LoopLink {
    eskf_to_p1: CriticalSectionMutex::new(Cell::new(EskfToP1Anchor::initial())),
    imu_to_p2: Signal::new(),
};

type Cmd<T> = Signal<CriticalSectionRawMutex, T>;

/// 发给实时环的命令，每项只保留最新一条。
pub(super) struct RtCommands {
    /// 参数与各分组的代号（generation），P1 / P2 只重建代号变化的分组。
    pub(super) p1_params: Cmd<(CoreParams, ParamGenerations)>,
    pub(super) p2_params: Cmd<(CoreParams, ParamGenerations)>,
    pub(super) baro_zero: AtomicBool,
    /// 遥控模式开关单独一路，避免同一拍里被地面站或脚本请求覆盖。
    pub(super) pilot_mode: Cmd<FlightMode>,
    /// 非飞手来源的模式请求，带来源交给控制权仲裁。
    pub(super) mode: Cmd<(AuthoritySource, FlightMode)>,
    pub(super) home: Cmd<(i32, i32, f32)>,
    pub(super) guided_target: Cmd<(AuthoritySource, [f32; 3])>,
    pub(super) guided_attitude: Cmd<(AuthoritySource, GuidedAttitudeCommand)>,
    pub(super) obstacle_sector: Cmd<(usize, f32)>,
    pub(super) landing_target: Cmd<LandingTargetObservation>,
    pub(super) adsb: Cmd<TrafficTarget>,
    pub(super) calibration: Cmd<CalCommand>,
    pub(super) motor_test: Cmd<MotorTestCmd>,
    pub(super) am32_direction: Cmd<Am32DirectionRequest>,
    pub(super) passthrough_req: AtomicBool,
    pub(super) passthrough_ack: AtomicBool,
}
pub(super) static CMD: RtCommands = RtCommands {
    p1_params: Signal::new(),
    p2_params: Signal::new(),
    baro_zero: AtomicBool::new(false),
    pilot_mode: Signal::new(),
    mode: Signal::new(),
    home: Signal::new(),
    guided_target: Signal::new(),
    guided_attitude: Signal::new(),
    obstacle_sector: Signal::new(),
    landing_target: Signal::new(),
    adsb: Signal::new(),
    calibration: Signal::new(),
    motor_test: Signal::new(),
    am32_direction: Signal::new(),
    passthrough_req: AtomicBool::new(false),
    passthrough_ack: AtomicBool::new(false),
};

type Queue<T, const N: usize> = Channel<CriticalSectionRawMutex, T, N>;

/// 实时环发出的事件队列与链路状态。
pub(super) struct RtQueues {
    pub(super) cal_events: Queue<CalEvent, 8>,
    pub(super) status_events: Queue<(u8, &'static str), 12>,
    pub(super) mission: Queue<MissionSyncCmd, 16>,
    pub(super) diag: Queue<DiagRecord, 4>,
    pub(super) blackbox: Queue<BlackboxSample, 8>,
    pub(super) usb_connected: AtomicBool,
    pub(super) diag_dropped: AtomicU32,
}
pub(super) static QUEUES: RtQueues = RtQueues {
    cal_events: Channel::new(),
    status_events: Channel::new(),
    mission: Channel::new(),
    diag: Channel::new(),
    blackbox: Channel::new(),
    usb_connected: AtomicBool::new(false),
    diag_dropped: AtomicU32::new(0),
};
