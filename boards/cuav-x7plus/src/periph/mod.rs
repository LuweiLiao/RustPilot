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
// 外设与脚本沙箱运行遥测原子指标（供控制台与 MAVLink 零锁读取）
// ============================================================================

pub static CAN_TX_FRAMES: AtomicU32 = AtomicU32::new(0);
pub static CAN_RX_FRAMES: AtomicU32 = AtomicU32::new(0);
pub static RC_FRAMES_RX: AtomicU32 = AtomicU32::new(0);
pub static RC_RAW_BYTES: AtomicU32 = AtomicU32::new(0);
/// 0=WAIT, 1=U8_SBUS_INV, 2=U8_SBUS_NORM, 3=U8_CRSF, 4=PB4_SBUS
pub static RC_LINK_MODE: AtomicU8 = AtomicU8::new(0);
pub static RC_FAILSAFE_ACTIVE: AtomicBool = AtomicBool::new(true);

pub static GPS_FRAMES_RX: AtomicU32 = AtomicU32::new(0);
pub static OSD_FRAMES_TX: AtomicU32 = AtomicU32::new(0);
pub static COMPASS_I2C_KIND: AtomicU8 = AtomicU8::new(0); // 0=None, 1=IST8310, 2=QMC5883L

pub static DRONECAN_BATTERY_VOLTAGE_MV: AtomicU32 = AtomicU32::new(0);
pub static DRONECAN_BATTERY_CURRENT_MA: AtomicI32 = AtomicI32::new(0);
pub static DRONECAN_BATTERY_TIMESTAMP_US: AtomicU32 = AtomicU32::new(0);
pub static DRONECAN_BATTERY_HEALTH: AtomicU8 = AtomicU8::new(0);

pub static WASM_STEPS: AtomicU32 = AtomicU32::new(0);
pub static WASM_LAST_FUEL: AtomicU32 = AtomicU32::new(0);
pub static WASM_FAULTS: AtomicU32 = AtomicU32::new(0);
pub static WASM_SERVO_MILLE: AtomicI32 = AtomicI32::new(0);
pub static WASM_ACTIVE_REV: AtomicU32 = AtomicU32::new(0);
pub static WASM_ACTIVE_BYTES: AtomicU32 = AtomicU32::new(0);
