//! 地面站链路与 Thread Mode 后台任务；本文件放两条 MAVLink 链路共用的收尾动作。

mod announce;
mod cal;
mod console;
mod framing;
mod log_download;
mod storage_led;
mod telem1;
mod tx_batch;
mod usb;

use core::sync::atomic::{AtomicU16, Ordering};

use embassy_time::Timer;
use rp_ap_compat::telemetry;

use crate::board_state::{
    push_reply_slice, MavLinkSink, PENDING_REBOOT_MODE, SHARED_EXT_PARAMS, SHARED_PARAMS,
};

#[cfg(not(feature = "renode-sim"))]
pub(crate) use cal::cal_commit_task;
#[cfg(not(feature = "renode-sim"))]
pub(crate) use console::usb_secondary_console_task;
#[cfg(not(feature = "renode-sim"))]
pub(crate) use storage_led::am32_esc_param_task;
pub(crate) use storage_led::rgb_notify_task;
#[cfg(not(feature = "renode-sim"))]
pub(crate) use storage_led::{blackbox_sd_task, fram_and_spi2_mag_task};
pub(crate) use telem1::telem1_mavlink_task;
#[cfg(not(feature = "renode-sim"))]
pub(crate) use usb::{usb_device_task, usb_mavlink_task};

/// GCS 请求重启（模式 1 / 3）时，留 120 ms 发完 ACK 后复位。
async fn reboot_if_requested() {
    let reboot_mode = PENDING_REBOOT_MODE.swap(0, Ordering::Relaxed);
    if reboot_mode == 1 || reboot_mode == 3 {
        Timer::after_millis(120).await;
        cortex_m::peripheral::SCB::sys_reset();
    }
}

/// 回显 `slot` 里排队的单个参数（`u16::MAX` 表示没有）。
async fn echo_pending_param(slot: &AtomicU16, sink: MavLinkSink, sys_id: u8, seq: &mut u8) {
    let single_idx = slot.swap(u16::MAX, Ordering::Relaxed);
    if single_idx != u16::MAX {
        let core = *SHARED_PARAMS.lock().await;
        let ext = *SHARED_EXT_PARAMS.lock().await;
        let _ = telemetry::emit_param_by_combined_index(
            sys_id,
            seq,
            &core,
            &ext,
            single_idx as usize,
            |f| push_reply_slice(sink, f),
        );
    }
}
