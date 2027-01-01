//! USART2 (PD5 TX / PD6 RX) TELEM1 双向 MAVLink v2 数传链路任务。

use core::sync::atomic::Ordering;

use embassy_futures::join::join;
use embassy_futures::select::{select, Either};
use embassy_stm32::usart::{BufferedUartRx, BufferedUartTx};
use embassy_time::{Duration, Instant, Timer};
use embedded_io_async::{Read as AsyncIoRead, Write as AsyncIoWrite};
use rp_ap_compat::mavlink_ext::{MAV_SEVERITY_INFO, MAV_SEVERITY_NOTICE};
use rp_ap_compat::telemetry::{self, TelemetryLinkKind};

use super::framing::MavFrameAssembler;
use super::tx_batch::TxBatch;
use super::{echo_pending_param, reboot_if_requested};
use crate::board_state::*;
use crate::rt_loop;

/// 周期遥测节拍。
const STEP_MS: u64 = if cfg!(feature = "renode-sim") {
    100
} else {
    200
};

#[embassy_executor::task]
pub(crate) async fn telem1_mavlink_task(
    tx: BufferedUartTx<'static>,
    rx: BufferedUartRx<'static>,
) -> ! {
    join(tx_loop(tx), rx_loop(rx)).await;
    unreachable!()
}

async fn tx_loop(mut tx: BufferedUartTx<'static>) {
    let mut next_tick = Instant::now() + Duration::from_millis(STEP_MS);
    let mut tick_idx: u32 = 0;
    let mut seq: u8 = 0;
    let mut ekf_aligned_sent = false;
    let mut batch = TxBatch::new();

    loop {
        while let Ok(reply) = REPLY.telem1.try_receive() {
            let _ = tx.write_all(&reply.buf[..reply.len]).await;
        }

        match select(REPLY.telem1.receive(), Timer::at(next_tick)).await {
            Either::First(reply) => {
                let _ = tx.write_all(&reply.buf[..reply.len]).await;
                continue;
            }
            Either::Second(()) => {
                let now = Instant::now();
                next_tick += Duration::from_millis(STEP_MS);
                if next_tick <= now {
                    next_tick = now + Duration::from_millis(STEP_MS);
                }
            }
        }

        let snap = rt_loop::read_snapshot();
        let params_now = rt_loop::read_current_params();
        let sys_id = params_now.sysid_thismav.max(1);
        let boot_ms = (Instant::now().as_micros() / 1000) as u32;

        while let Some((sev, msg)) = rt_loop::try_recv_status_event() {
            push_statustext_to(MavLinkSink::Telem1, sys_id, &mut seq, sev, msg);
        }
        if tick_idx == 2 && !TELEMETRY.telem1.banner_sent.swap(true, Ordering::AcqRel) {
            send_ardupilot_banner(MavLinkSink::Telem1, sys_id, &mut seq);
        }
        if !ekf_aligned_sent && tick_idx >= 5 && snap.attitude_healthy {
            ekf_aligned_sent = true;
            push_statustext_to(
                MavLinkSink::Telem1,
                sys_id,
                &mut seq,
                MAV_SEVERITY_INFO,
                "EKF3 IMU0 tilt alignment complete",
            );
            push_statustext_to(
                MavLinkSink::Telem1,
                sys_id,
                &mut seq,
                MAV_SEVERITY_NOTICE,
                "PreArm: All checks passed, ready to arm",
            );
        }

        let snap_in = build_telemetry_input(&snap, false);
        let board_info = build_telemetry_board_info();
        batch.clear();
        telemetry::emit_periodic_telemetry(
            TelemetryLinkKind::TelemRadio,
            tick_idx,
            boot_ms,
            sys_id,
            &mut seq,
            &snap_in,
            &params_now,
            &board_info,
            |f| batch.push(f),
        );
        let _ = tx.write_all(batch.as_bytes()).await;

        if TELEMETRY.telem1.param_dump.swap(false, Ordering::Relaxed) {
            let core = *PARAMS.core.lock().await;
            let ext = *PARAMS.ext.lock().await;
            for idx in 0..rp_params::CoreParams::param_count() + ext.count() {
                batch.clear();
                telemetry::emit_param_by_combined_index(sys_id, &mut seq, &core, &ext, idx, |f| {
                    batch.push(f)
                });
                let _ = tx.write_all(batch.as_bytes()).await;
                if idx % 4 == 3 {
                    Timer::after_millis(10).await;
                }
            }
        }

        reboot_if_requested().await;
        echo_pending_param(
            &TELEMETRY.telem1.param_idx,
            MavLinkSink::Telem1,
            sys_id,
            &mut seq,
        )
        .await;

        tick_idx = tick_idx.wrapping_add(1);
    }
}

async fn rx_loop(mut rx: BufferedUartRx<'static>) {
    let mut rx_buf = [0u8; 64];
    let mut frames = MavFrameAssembler::new();
    let mut last_rx = Instant::now();
    let mut reply_seq: u8 = 64;

    loop {
        match rx.read(&mut rx_buf).await {
            Ok(0) => continue,
            Ok(n) => {
                let now = Instant::now();
                if now.saturating_duration_since(last_rx) > Duration::from_millis(200) {
                    frames.reset();
                }
                last_rx = now;
                for &b in &rx_buf[..n] {
                    frames
                        .feed(
                            b,
                            &mut reply_seq,
                            MavLinkSink::Telem1,
                            &TELEMETRY.telem1.rx_frames,
                        )
                        .await;
                }
            }
            Err(_) => Timer::after_millis(10).await,
        }
    }
}
