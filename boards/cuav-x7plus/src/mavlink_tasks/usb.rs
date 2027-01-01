//! USB CDC0 MAVLink 链路任务，含 MSP / BLHeli 4-Way 直通会话桥接。

use core::sync::atomic::Ordering;

use embassy_futures::join::join;
use embassy_futures::select::{select, Either};
use embassy_stm32::peripherals;
use embassy_stm32::usb::Driver as UsbDriver;
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver as CdcReceiver, Sender as CdcSender};
use rp_ap_compat::telemetry::{self, TelemetryLinkKind};

use super::announce::UsbAnnouncer;
use super::framing::MavFrameAssembler;
use super::log_download::fill_log_data;
use super::tx_batch::TxBatch;
use super::{echo_pending_param, reboot_if_requested};
use crate::board_state::*;
use crate::rt_loop;

type UsbTx = CdcSender<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>;
type UsbRx = CdcReceiver<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>;

pub(super) async fn write_usb_frame(
    tx: &mut UsbTx,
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

#[embassy_executor::task]
pub(crate) async fn usb_device_task(
    mut usb: embassy_usb::UsbDevice<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) -> ! {
    usb.run().await
}

#[embassy_executor::task]
pub(crate) async fn usb_mavlink_task(
    class: CdcAcmClass<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) {
    let (mut tx, mut rx) = class.split();
    let mut seq: u8 = 0;

    loop {
        join(tx.wait_connection(), rx.wait_connection()).await;
        rt_loop::set_usb_connected_hint(true);
        TELEMETRY.usb.banner_sent.store(false, Ordering::Relaxed);

        select(tx_loop(&mut tx, &mut seq), rx_loop(&mut rx)).await;
        #[cfg(not(feature = "renode-sim"))]
        {
            ESC4WAY.mute_mavlink.store(false, Ordering::Release);
            ESC4WAY.session.lock().await.abort_if_active().await;
        }
        rt_loop::set_usb_connected_hint(false);
    }
}

/// 下行：回复帧优先排空，20 Hz 节拍上发周期遥测。写端点出错即返回。
async fn tx_loop(tx: &mut UsbTx, seq: &mut u8) {
    let mut next_tick = Instant::now() + Duration::from_millis(50); // 20 Hz 基准
    let mut tick_idx: u32 = 0;
    let mut announcer = UsbAnnouncer::default();
    let mut batch = TxBatch::new();

    loop {
        // 优先零延迟排空全部 COMMAND_ACK / STATUSTEXT / AUTOPILOT_VERSION / MISSION / MAVFTP 回复帧
        while let Ok(reply) = REPLY.usb.try_receive() {
            if write_usb_frame(tx, &reply.buf[..reply.len]).await.is_err() {
                return;
            }
        }

        reboot_if_requested().await;

        match select(REPLY.usb.receive(), Timer::at(next_tick)).await {
            Either::First(reply) => {
                if write_usb_frame(tx, &reply.buf[..reply.len]).await.is_err() {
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

        #[cfg(not(feature = "renode-sim"))]
        if ESC4WAY.mute_mavlink.load(Ordering::Acquire) {
            continue;
        }

        let snap = rt_loop::read_snapshot();
        let params_now = rt_loop::read_current_params();
        let sys_id = params_now.sysid_thismav.max(1);
        let boot_ms = (Instant::now().as_micros() / 1000) as u32;

        // 排空实时环推来的即时状态提示（解锁/上锁/PreArm 拒锁/模式切换/Home 原点）
        while let Some((sev, msg)) = rt_loop::try_recv_status_event() {
            push_statustext(sev, msg);
        }

        // 连接后 200 ms 自动下发 ArduPilot 风格 8 行完整硬件与版本横幅（若 GCS 尚未触发）
        if tick_idx == 4 && !TELEMETRY.usb.banner_sent.swap(true, Ordering::AcqRel) {
            send_ardupilot_banner(MavLinkSink::Usb, sys_id, seq);
        }

        announcer.poll(tick_idx, &snap, sys_id, seq);

        let snap_in = build_telemetry_input(&snap, true);
        let board_info = build_telemetry_board_info();
        batch.clear();
        telemetry::emit_periodic_telemetry(
            TelemetryLinkKind::PrimaryUsb,
            tick_idx,
            boot_ms,
            sys_id,
            seq,
            &snap_in,
            &params_now,
            &board_info,
            |f| batch.push(f),
        );
        if write_usb_frame(tx, batch.as_bytes()).await.is_err() {
            return;
        }

        batch.clear();
        fill_log_data(sys_id, seq, &mut batch).await;
        if write_usb_frame(tx, batch.as_bytes()).await.is_err() {
            return;
        }

        if TELEMETRY.usb.param_dump.swap(false, Ordering::Relaxed) {
            let core = *PARAMS.core.lock().await;
            let ext = *PARAMS.ext.lock().await;
            for idx in 0..rp_params::CoreParams::param_count() + ext.count() {
                batch.clear();
                telemetry::emit_param_by_combined_index(sys_id, seq, &core, &ext, idx, |f| {
                    batch.push(f)
                });
                if write_usb_frame(tx, batch.as_bytes()).await.is_err() {
                    return;
                }
            }
        }
        echo_pending_param(&TELEMETRY.usb.param_idx, MavLinkSink::Usb, sys_id, seq).await;

        tick_idx = tick_idx.wrapping_add(1);
    }
}

/// 上行：4-Way 会话优先认领字节，其余交给 MAVLink 帧重组。读端点出错即返回。
async fn rx_loop(rx: &mut UsbRx) {
    let mut rx_buf = [0u8; 64];
    let mut frames = MavFrameAssembler::new();
    let mut last_rx = Instant::now();
    let mut reply_seq: u8 = 128;

    loop {
        match rx.read_packet(&mut rx_buf).await {
            Ok(0) => continue,
            Ok(n) => {
                let now = Instant::now();
                if now.saturating_duration_since(last_rx) > Duration::from_millis(150) {
                    frames.reset();
                }
                last_rx = now;
                TELEMETRY
                    .usb_rx_bytes
                    .fetch_add(n as u32, Ordering::Relaxed);

                for &b in &rx_buf[..n] {
                    #[cfg(not(feature = "renode-sim"))]
                    if feed_fourway(b).await {
                        frames.reset();
                        continue;
                    }
                    frames
                        .feed(
                            b,
                            &mut reply_seq,
                            MavLinkSink::Usb,
                            &TELEMETRY.usb.rx_frames,
                        )
                        .await;
                }
            }
            Err(_) => break,
        }
    }
}

/// 4-Way 会话进行中时把字节交给它；返回 `true` 表示该字节已被认领。
#[cfg(not(feature = "renode-sim"))]
async fn feed_fourway(b: u8) -> bool {
    let mut fw = ESC4WAY.session.lock().await;
    if !fw.is_fourway_active() {
        return false;
    }
    let was_muted = fw.is_muting_mavlink();
    let consumed = fw
        .feed_byte(b, |reply| {
            if !was_muted {
                // 清空此前积压的 MAVLink 回复帧，确保首包 MSP $M> 纯净
                while REPLY.usb.try_receive().is_ok() {}
            }
            ESC4WAY.mute_mavlink.store(true, Ordering::Release);
            let mut frame = [0u8; 280];
            let rlen = reply.len().min(frame.len());
            frame[..rlen].copy_from_slice(&reply[..rlen]);
            push_reply(frame, rlen);
        })
        .await;
    ESC4WAY
        .mute_mavlink
        .store(fw.is_muting_mavlink(), Ordering::Release);
    consumed
}
