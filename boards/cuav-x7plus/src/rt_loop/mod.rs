//! CUAV X7+ 双速率硬抢占实时控制与估计引擎（v0.5 High-Rate Dual-Loop）：
//!
//! ## ARM Cortex-M7 NVIC 硬件分级抢占表（STM32H743 4-bit: `P0` 最高 .. `P15` 最低）
//! - **`P0`**:
//!   * `TIM2`：Embassy 1 MHz 单调时钟与 `Ticker` 唤醒源
//!   * `DMA1_STREAM0..4` / `BDMA_CHANNEL0..1`：硬件 DMA 完成短中断（`TIM5` DShot600 + `SPI4`/`SPI1`/`SPI6` 三总线并行 IMU）
//! - **`P1` (`TIM7` `P1_FAST_EXECUTOR`) — 4 kHz (`250 μs`) 硬实时姿态与角速率内环**：
//!   * 三路硬件 SPI DMA 并行采集（`SPI4` ICM-42688-P @ 15 MHz + `SPI1` ICM-20689#1 @ 6 MHz + `SPI6` ICM-20689#2 @ 7.5 MHz BDMA/`SRAM4`）
//!   * 全部热路径状态驻留 **480 MHz 零等待 `DTCM (0x2000_0000)`**（投票、前向标定、4 kHz 谐波陷波、4 kHz LPF、捷联外推、4 kHz 级联 PID、11 机型分配、`DO_MOTOR_TEST`）
//!   * 硬件输出：`TIM5 + DMA1_CH0` 4 路同步 **DShot600 (`30 μs`)** / DShot300 / DShot150 或 400 Hz PWM
//!   * 每 8 拍累积惯导增量（`4000 / 8 = 500 Hz`）无锁推给 `P2`
//! - **`P2` (`TIM6_DAC` `P2_ESKF_EXECUTOR`) — 500 Hz (`2000 μs`) EKF3 24 态 Joseph ESKF + 导航环**：
//!   * 驻留 **`DTCM (0x2000_0000)`**，可被 `P1` 在 12 周期（25 ns）内硬抢占，绝不向 4 kHz 内环传导任何抖动
//!   * 运行 `Eskf3Core` 的 24 状态扩展（风速、地磁地球场、机体磁场、地形高度）+ 50 Hz MS5611 气压 + 50 Hz 磁罗盘 + 10 Hz GNSS + 500 Hz 64 点 FFT 陷波追踪 + `FlightModeManager` / `FailsafeArbiter`
//! - **`P6` (`OTG_FS`)** / **`P8` (`SDMMC1` / `FDCAN1` / `USART1` / `UART8`)** / **Thread Mode (最低)**：地面站与外设任务

mod control;
mod diag;
mod executors;
mod imu_frame;
mod output;
mod p1_task;
mod p2_task;
#[cfg(feature = "renode-sim")]
mod renode;
mod requests;
#[cfg(not(feature = "renode-sim"))]
mod sensors_spi;
mod shared;
mod snapshot;

pub use rp_runtime::state::*;

#[cfg(feature = "renode-sim")]
pub use control::publish_control_input;
pub use control::{
    ekf_mag_aligned, mark_rc_failsafe, modify_control_input, notify_param_update,
    notify_param_update_group, p1_cpu_load_permille, publish_ext_mag, publish_gnss_fix,
    publish_rc_input, read_control_input, read_current_params, read_raw_mag_for_cal,
    set_arm_request, set_aux_servo_override, set_emergency_stop,
};
pub use diag::diag_uart_task;
pub use executors::start_rt_executors;
pub use output::X7OutputStage;
pub use p1_task::p1_fast_control_task;
pub use p2_task::p2_eskf_fusion_task;
#[cfg(feature = "renode-sim")]
pub use renode::RtSensors;
#[cfg(not(feature = "renode-sim"))]
pub use requests::{is_esc_passthrough_active, set_esc_passthrough_request};
pub use requests::{
    push_mission_sync, push_status_event, recv_blackbox, recv_cal_event, request_adsb_target,
    request_am32_direction, request_calibration, request_guided_attitude_from,
    request_guided_target_ned_from, request_landing_target, request_mode_switch_from,
    request_obstacle_sector, request_set_home, set_usb_connected_hint, try_recv_status_event,
    validate_and_start_motor_test,
};
#[cfg(not(feature = "renode-sim"))]
pub use sensors_spi::RtSensors;
pub use shared::{reset_runtime_slots, to_hal_tone, to_runtime_power};
pub use snapshot::{read_snapshot, RtSnapshot};
