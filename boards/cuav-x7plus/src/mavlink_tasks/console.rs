//! USB CDC1 调试控制台：4-Way 直通字节认领，回车打印一行整机状态。

use core::fmt::Write as FmtWrite;
use core::sync::atomic::Ordering;

use embassy_futures::join::join;
use embassy_stm32::peripherals;
use embassy_stm32::usb::Driver as UsbDriver;
use embassy_usb::class::cdc_acm::CdcAcmClass;
use heapless::String;
use rp_vehicles::to_ardupilot_custom_mode;

use super::usb::write_usb_frame;
#[cfg(not(feature = "renode-sim"))]
use crate::board_state::USB_4WAY_SESSION;
use crate::{periph, power_adc, rt_loop, sdlog};

#[embassy_executor::task]
pub(crate) async fn usb_secondary_console_task(
    class: CdcAcmClass<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) {
    let (mut tx, mut rx) = class.split();
    let mut rx_buf = [0u8; 64];
    #[cfg(not(feature = "renode-sim"))]
    let mut reply_buf = [0u8; 280];
    let mut line: String<352> = String::new();
    let mut rc_tag: String<64> = String::new();
    let mut sd_tag: String<64> = String::new();

    loop {
        join(tx.wait_connection(), rx.wait_connection()).await;
        loop {
            match rx.read_packet(&mut rx_buf).await {
                Ok(0) => continue,
                Ok(n) => {
                    let mut print_diag = false;
                    for &b in &rx_buf[..n] {
                        #[cfg(not(feature = "renode-sim"))]
                        {
                            let mut reply_len: usize = 0;
                            let consumed = {
                                let mut fw = USB_4WAY_SESSION.lock().await;
                                fw.feed_byte(b, |reply| {
                                    let rlen = reply.len().min(reply_buf.len());
                                    reply_buf[..rlen].copy_from_slice(&reply[..rlen]);
                                    reply_len = rlen;
                                })
                                .await
                            };
                            if reply_len > 0
                                && write_usb_frame(&mut tx, &reply_buf[..reply_len])
                                    .await
                                    .is_err()
                            {
                                break;
                            }
                            if consumed {
                                continue;
                            }
                        }
                        if b == b'\r' || b == b'\n' {
                            print_diag = true;
                        }
                    }

                    if print_diag {
                        let pwr = power_adc::read_power_readings();
                        let snap = rt_loop::read_snapshot();
                        let rad2deg = 180.0 / core::f32::consts::PI;

                        rc_tag.clear();
                        let rc_mode = periph::rc_link_mode_str();
                        let rc_frames = periph::RC_FRAMES_RX.load(Ordering::Relaxed);
                        if rc_frames > 0 {
                            let _ = write!(
                                rc_tag,
                                "{}({},{},{},{},{}{})",
                                rc_mode,
                                snap.rc_channels_us[0],
                                snap.rc_channels_us[1],
                                snap.rc_channels_us[2],
                                snap.rc_channels_us[3],
                                snap.rc_channels_us[4],
                                if snap.rc_failsafe { ",FS" } else { "" },
                            );
                        } else {
                            let _ = write!(
                                rc_tag,
                                "{}(pb4E={},pb4B={},u8B={})",
                                rc_mode,
                                rp_hal_stm32::rcin_tim3_dma::PB4_EDGES_RX.load(Ordering::Relaxed),
                                rp_hal_stm32::rcin_tim3_dma::PB4_BYTES_RX.load(Ordering::Relaxed),
                                periph::RC_RAW_BYTES.load(Ordering::Relaxed)
                            );
                        }

                        sd_tag.clear();
                        let sd_code = sdlog::SD_MODE_CODE.load(Ordering::Relaxed);
                        if sd_code == 1 {
                            let log_num = sdlog::SD_LOG_FILE_NUM.load(Ordering::Relaxed);
                            let kb = sdlog::SD_BLOCKS_WRITTEN.load(Ordering::Relaxed) / 2;
                            let mb = sdlog::SD_CAPACITY_MB.load(Ordering::Relaxed);
                            let err = sdlog::SD_WRITE_ERRORS.load(Ordering::Relaxed);
                            let _ = write!(
                                sd_tag,
                                "FAT32:{:08}.BIN({}KB,{}MB,e{})",
                                log_num, kb, mb, err
                            );
                        } else if sd_code == 2 {
                            let reason = sdlog::SdFallbackReason::from_u8(
                                sdlog::SD_FALLBACK_CODE.load(Ordering::Relaxed),
                            )
                            .short_label();
                            let mb = sdlog::SD_CAPACITY_MB.load(Ordering::Relaxed);
                            if mb > 0 {
                                let _ = write!(sd_tag, "RAM({},{}MB)", reason, mb);
                            } else {
                                let _ = write!(sd_tag, "RAM({})", reason);
                            }
                        } else {
                            let _ = write!(sd_tag, "INIT");
                        }

                        line.clear();
                        let _ = writeln!(
                            line,
                            "[X7+ v1.1] P1={} P2={} mode={} rpy=({:+.2},{:+.2},{:+.2}) alt={:+.2}m EKF3(w={:+.1},{:+.1},t={:+.1},L{}) 5V={:.2}V arm={} prearm=0x{:02X} jit={}us p1={}/{}us p2={}us rc={} sd={}\r",
                            snap.loop_count,
                            snap.p2_loop_count,
                            to_ardupilot_custom_mode(snap.vehicle_class, snap.mode),
                            snap.roll_rad * rad2deg,
                            snap.pitch_rad * rad2deg,
                            snap.yaw_rad * rad2deg,
                            snap.alt_m,
                            snap.ekf3_wind_ne_mps[0],
                            snap.ekf3_wind_ne_mps[1],
                            snap.ekf3_terrain_height_m,
                            snap.ekf3_active_lane,
                            pwr.vdd_5v_v,
                            snap.armed as u8,
                            snap.prearm_mask,
                            snap.max_jitter_us,
                            snap.p1_max_cpu_us,
                            snap.max_exec_us,
                            snap.p2_max_exec_us,
                            rc_tag,
                            sd_tag
                        );
                        if write_usb_frame(&mut tx, line.as_bytes()).await.is_err() {
                            break;
                        }
                    }
                }
                Err(_) => break,
            }
        }
        #[cfg(not(feature = "renode-sim"))]
        {
            USB_4WAY_SESSION.lock().await.abort_if_active().await;
        }
    }
}
