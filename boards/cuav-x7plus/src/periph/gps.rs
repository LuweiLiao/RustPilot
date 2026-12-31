//! USART1 u-blox UBX GPS：下发 10 Hz NAV-PVT 配置，解析定位并送入 ESKF。

use core::sync::atomic::Ordering;

use embassy_stm32::usart::{BufferedUartRx, BufferedUartTx};
use embassy_time::{with_timeout, Duration, Instant};
use embedded_io_async::{Read as AsyncRead, Write as AsyncWrite};
use rp_bus::TimestampUs;
use rp_protocols::ubx::{
    encode_cfg_msg_nav_pvt, encode_cfg_rate_10hz, GeoOrigin, UbxMessage, UbxParser,
};

use super::GPS_FRAMES_RX;
use crate::rt_loop;

/// 带发送端的 u-blox 配置任务。启动时下发 10 Hz NAV-PVT 配置，三秒无有效帧时重试。
#[embassy_executor::task]
pub async fn gps_ubx_task(mut tx: BufferedUartTx<'static>, mut rx: BufferedUartRx<'static>) -> ! {
    let rate = encode_cfg_rate_10hz();
    let pvt = encode_cfg_msg_nav_pvt(1);
    let _ = tx.write_all(&rate).await;
    let _ = tx.write_all(&pvt).await;
    let mut parser = UbxParser::new();
    let mut buf = [0u8; 64];
    let mut last_valid = Instant::now();
    let mut last_config = Instant::now();
    let mut origin: Option<GeoOrigin> = None;
    let mut quality_fixes: u8 = 0;
    loop {
        match with_timeout(Duration::from_millis(250), rx.read(&mut buf)).await {
            Ok(Ok(n)) if n > 0 => {
                let now = TimestampUs(Instant::now().as_micros());
                for &b in &buf[..n] {
                    if let Some(UbxMessage::NavPvt(fix)) = parser.feed_byte(b, now) {
                        GPS_FRAMES_RX.fetch_add(1, Ordering::Relaxed);
                        let quality = fix.valid_fix
                            && fix.fix_type >= 3
                            && fix.num_sv >= 6
                            && fix.h_acc_m > 0.0
                            && fix.h_acc_m <= 5.0
                            && fix.v_acc_m <= 10.0;
                        quality_fixes = if quality {
                            quality_fixes.saturating_add(1)
                        } else {
                            0
                        };
                        if quality {
                            last_valid = Instant::now();
                        }
                        let local_ned = if quality && quality_fixes >= 5 {
                            let orig = *origin.get_or_insert(GeoOrigin::new(
                                fix.lat_deg_1e7,
                                fix.lon_deg_1e7,
                                fix.alt_msl_mm,
                            ));
                            Some(orig.gnss_to_local_ned(&fix))
                        } else {
                            None
                        };
                        rt_loop::publish_gnss_fix(fix, local_ned);
                    }
                }
            }
            _ => {}
        }
        let now = Instant::now();
        if now.saturating_duration_since(last_valid) >= Duration::from_secs(3)
            && now.saturating_duration_since(last_config) >= Duration::from_secs(3)
        {
            let _ = tx.write_all(&rate).await;
            let _ = tx.write_all(&pvt).await;
            last_config = now;
        }
    }
}
