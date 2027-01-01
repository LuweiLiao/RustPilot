//! Thread Mode 任务之间共享的标志、计数器与队列，按用途归组。

use core::cell::Cell;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU8};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use rp_params::{CoreParams, ExtendedParams};
use rp_runtime::gcs::MavLinkSink;
use rp_runtime::state::{BoardHwSummary, LogDownloadJob};

#[cfg(not(feature = "renode-sim"))]
use crate::{am32_esc, esc_4way_task};

/// 单条 MAVLink 链路的下行请求与上行计数。
pub(crate) struct LinkState {
    pub(crate) param_dump: AtomicBool,
    /// 待回显的参数序号，`u16::MAX` 表示没有。
    pub(crate) param_idx: AtomicU16,
    pub(crate) banner_sent: AtomicBool,
    pub(crate) rx_frames: AtomicU32,
}

impl LinkState {
    const fn new() -> Self {
        Self {
            param_dump: AtomicBool::new(false),
            param_idx: AtomicU16::new(u16::MAX),
            banner_sent: AtomicBool::new(false),
            rx_frames: AtomicU32::new(0),
        }
    }
}

pub(crate) struct TelemetryFlags {
    pub(crate) usb: LinkState,
    pub(crate) telem1: LinkState,
    pub(crate) usb_rx_bytes: AtomicU32,
    /// 异步回复帧（STATUSTEXT 等）的 MAVLink 序号。
    pub(crate) reply_seq: AtomicU8,
}

impl TelemetryFlags {
    pub(crate) fn link(&self, sink: MavLinkSink) -> &LinkState {
        match sink {
            MavLinkSink::Usb => &self.usb,
            MavLinkSink::Telem1 => &self.telem1,
        }
    }
}

pub(crate) static TELEMETRY: TelemetryFlags = TelemetryFlags {
    usb: LinkState::new(),
    telem1: LinkState::new(),
    usb_rx_bytes: AtomicU32::new(0),
    reply_seq: AtomicU8::new(192),
};

/// Thread-Mode 3D 磁罗盘标定指令（将 96 点 `MagCalibrator` 与 `f64` LM 求解完全隔离于 1 kHz 实时环之外）
#[derive(Copy, Clone)]
pub(crate) enum MagCalCmd {
    Start { autosave: bool },
    Accept,
    Cancel,
}

pub(crate) struct CalState {
    pub(crate) mag_active: AtomicBool,
    pub(crate) pending_accel_face: AtomicU8,
    pub(crate) mag_cmd: Signal<CriticalSectionRawMutex, MagCalCmd>,
}

pub(crate) static CAL: CalState = CalState {
    mag_active: AtomicBool::new(false),
    pending_accel_face: AtomicU8::new(0),
    mag_cmd: Signal::new(),
};

pub(crate) struct StorageFlags {
    pub(crate) fram_save: Signal<CriticalSectionRawMutex, CoreParams>,
    pub(crate) fram_save_seq: AtomicU32,
    pub(crate) sd_mode_card: AtomicBool,
    pub(crate) log_dl_job: CriticalSectionMutex<Cell<LogDownloadJob>>,
}

pub(crate) static STORAGE: StorageFlags = StorageFlags {
    fram_save: Signal::new(),
    fram_save_seq: AtomicU32::new(0),
    sd_mode_card: AtomicBool::new(false),
    log_dl_job: CriticalSectionMutex::new(Cell::new(LogDownloadJob {
        active: false,
        id: 1,
        next_ofs: 0,
        end_ofs: 0,
    })),
};

/// `rgb_notify_task` 按数值匹配全部状态；`Armed` / `Fault` 目前没有写入方。
#[allow(dead_code)]
#[repr(u8)]
#[derive(Copy, Clone, PartialEq, Eq)]
pub(crate) enum NotifyLedState {
    Initializing = 0,
    PreArmWarn = 1,
    DisarmedReadyNoGps = 2,
    Armed = 3,
    Fault = 4,
}

pub(crate) struct BoardStatus {
    pub(crate) led_state: AtomicU8,
    pub(crate) reboot_mode: AtomicU8,
    pub(crate) camera_trigger_seq: AtomicU32,
    /// 启动探测到的板载硬件摘要（供 ArduPilot 标准 `STATUSTEXT` 横幅与 `SCALED_PRESSURE2` 使用）
    pub(crate) hw_summary: CriticalSectionMutex<Cell<BoardHwSummary>>,
}

pub(crate) static STATUS: BoardStatus = BoardStatus {
    led_state: AtomicU8::new(NotifyLedState::Initializing as u8),
    reboot_mode: AtomicU8::new(0),
    camera_trigger_seq: AtomicU32::new(0),
    hw_summary: CriticalSectionMutex::new(Cell::new(BoardHwSummary {
        uid_words: (0, 0, 0),
        icm42688_ok: false,
        icm20689_1_ok: false,
        icm20689_2_ok: false,
        baro1_ok: false,
        baro2_ok: false,
        rm3100_spi1_ok: false,
        rm3100_spi2_ok: false,
        i2c_mag_kind: 0,
        fram_ok: false,
    })),
};

pub(crate) struct ParamStore {
    pub(crate) core: Mutex<CriticalSectionRawMutex, CoreParams>,
    pub(crate) ext: Mutex<CriticalSectionRawMutex, ExtendedParams>,
}

pub(crate) static PARAMS: ParamStore = ParamStore {
    core: Mutex::new(CoreParams::const_default()),
    ext: Mutex::new(ExtendedParams::const_default()),
};

#[derive(Copy, Clone)]
pub(crate) struct MavReplyFrame {
    pub(crate) buf: [u8; 280],
    pub(crate) len: usize,
}

pub(crate) struct ReplyQueues {
    pub(crate) usb: Channel<CriticalSectionRawMutex, MavReplyFrame, 32>,
    pub(crate) telem1: Channel<CriticalSectionRawMutex, MavReplyFrame, 16>,
}

pub(crate) static REPLY: ReplyQueues = ReplyQueues {
    usb: Channel::new(),
    telem1: Channel::new(),
};

/// AM32 参数任务与 USB BLHeli 4-Way 直通会话。
#[cfg(not(feature = "renode-sim"))]
pub(crate) struct Esc4WayLink {
    pub(crate) param_job: Signal<CriticalSectionRawMutex, am32_esc::Am32ParamJob>,
    pub(crate) param_busy: AtomicBool,
    pub(crate) mute_mavlink: AtomicBool,
    pub(crate) session: Mutex<CriticalSectionRawMutex, esc_4way_task::X7Esc4WaySession>,
}

#[cfg(not(feature = "renode-sim"))]
pub(crate) static ESC4WAY: Esc4WayLink = Esc4WayLink {
    param_job: Signal::new(),
    param_busy: AtomicBool::new(false),
    mute_mavlink: AtomicBool::new(false),
    session: Mutex::new(esc_4way_task::X7Esc4WaySession::new()),
};
