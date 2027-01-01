//! CUAV X7+ 外设异步任务与纯 Rust Wasm 脚本沙箱（全部运行于 Thread Mode，零阻塞硬实时环）。
//!
//! - [`compass`]: 板载 `I2C3` (`PH7/PH8`) IST8310 / QMC5883L 50 Hz 磁罗盘采集
//! - [`rc`]: `UART8` (`PE0/PE1`) CRSF / SBUS 遥控接收、`PB4` RCIN 与 500ms Failsafe 看门狗
//! - [`gps`]: `USART1` (`PB7/PB6`, 115.2 kbps) u-blox UBX `NAV-PVT` 配置与解析
//! - [`dronecan`]: `FDCAN1` (`PI9/PH13`, 1 Mbps) 纯 `no_std` DroneCAN 节点
//! - [`osd`]: `USART6` (`PG9/PG14`, 115.2 kbps) MSP DisplayPort OSD 10 Hz HUD 输出
//! - [`script`]: 零堆分配纯 Rust WebAssembly 1.0 燃料计费解释器
//! - [`heater`]: `PA8` IMU 恒温加热

use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU8};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;

mod compass;
mod dronecan;
mod gps;
mod heater;
mod osd;
mod rc;
mod script;

#[cfg(not(feature = "renode-sim"))]
pub use compass::{i2c3_compass_task, probe_i2c_compass, I2cCompassKind};
#[cfg(not(feature = "renode-sim"))]
pub use dronecan::dronecan_task;
pub use gps::gps_ubx_task;
#[cfg(not(feature = "renode-sim"))]
pub use heater::imu_heater_task;
#[cfg(not(feature = "renode-sim"))]
pub use osd::osd_displayport_task;
pub use rc::{mark_rc_valid_now, rc_link_mode_str};
#[cfg(not(feature = "renode-sim"))]
pub use rc::{rc_uart8_task, rcin_pb4_sbus_task};
pub use script::notify_wasm_hot_reload;
#[cfg(not(feature = "renode-sim"))]
pub use script::script_sandbox_task;

// ============================================================================
// 外设与脚本沙箱运行状态（供控制台与 MAVLink 零锁读取）
// ============================================================================

/// 总线收发帧计数。
pub struct BusStats {
    pub can_tx: AtomicU32,
    pub can_rx: AtomicU32,
    pub gps_rx: AtomicU32,
    pub osd_tx: AtomicU32,
}
pub static BUS: BusStats = BusStats {
    can_tx: AtomicU32::new(0),
    can_rx: AtomicU32::new(0),
    gps_rx: AtomicU32::new(0),
    osd_tx: AtomicU32::new(0),
};

pub struct RcStats {
    pub frames_rx: AtomicU32,
    pub raw_bytes: AtomicU32,
    /// 0=WAIT, 1=U8_SBUS_INV, 2=U8_SBUS_NORM, 3=U8_CRSF, 4=PB4_SBUS
    pub link_mode: AtomicU8,
    pub failsafe_active: AtomicBool,
    /// 任意入口最近一帧非 Failsafe RC 帧的启动毫秒数（0 表示尚未收到）。
    pub last_valid_ms: AtomicU32,
}
pub static RC: RcStats = RcStats {
    frames_rx: AtomicU32::new(0),
    raw_bytes: AtomicU32::new(0),
    link_mode: AtomicU8::new(0),
    failsafe_active: AtomicBool::new(true),
    last_valid_ms: AtomicU32::new(0),
};

/// 板载 I2C3 罗盘型号与外部磁数据的来源仲裁状态。
pub struct CompassState {
    /// 0=None, 1=IST8310, 2=QMC5883L
    pub i2c_kind: AtomicU8,
    pub source: AtomicU8,
    pub timestamp_us: AtomicU32,
}
pub static COMPASS: CompassState = CompassState {
    i2c_kind: AtomicU8::new(0),
    source: AtomicU8::new(0),
    timestamp_us: AtomicU32::new(0),
};

pub struct CanBattery {
    pub voltage_mv: AtomicU32,
    pub current_ma: AtomicI32,
    pub timestamp_us: AtomicU32,
    pub health: AtomicU8,
}
pub static CAN_BATTERY: CanBattery = CanBattery {
    voltage_mv: AtomicU32::new(0),
    current_ma: AtomicI32::new(0),
    timestamp_us: AtomicU32::new(0),
    health: AtomicU8::new(0),
};

pub struct WasmStats {
    pub steps: AtomicU32,
    pub last_fuel: AtomicU32,
    pub faults: AtomicU32,
    pub servo_mille: AtomicI32,
    pub active_rev: AtomicU32,
    pub active_bytes: AtomicU32,
    /// MAVFTP 上传新脚本后的热加载请求（脚本版本号）。
    pub reload: Signal<CriticalSectionRawMutex, u32>,
}
pub static WASM: WasmStats = WasmStats {
    steps: AtomicU32::new(0),
    last_fuel: AtomicU32::new(0),
    faults: AtomicU32::new(0),
    servo_mille: AtomicI32::new(0),
    active_rev: AtomicU32::new(0),
    active_bytes: AtomicU32::new(0),
    reload: Signal::new(),
};
