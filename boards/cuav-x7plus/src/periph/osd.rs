//! USART6 MSP DisplayPort OSD 10 Hz 输出（兼容 DJI O3 / Walksnail / HDZero）。

use core::sync::atomic::Ordering;

use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::Uart;
use embassy_time::Timer;
use rp_ap_compat::osd::{render_displayport_frame, OsdTelemetry};
use rp_runtime::state::flight_mode_short_name;

use super::OSD_FRAMES_TX;
use crate::rt_loop;

#[embassy_executor::task]
pub async fn osd_displayport_task(mut uart: Uart<'static, Blocking>) {
    let mut frame_buf = [0u8; 256];
    let rad2deg = 180.0 / core::f32::consts::PI;
    loop {
        Timer::after_millis(100).await; // 10 Hz DisplayPort HUD
        let snap = rt_loop::read_snapshot();
        let pwr = crate::power_adc::read_power_readings();
        let telem = OsdTelemetry {
            armed: snap.armed,
            mode_name: flight_mode_short_name(snap.mode),
            voltage_v: if pwr.batt_healthy {
                pwr.batt_voltage_v
            } else {
                pwr.vdd_5v_v
            },
            current_a: pwr.batt_current_a,
            alt_m: snap.alt_m,
            groundspeed_mps: snap.gps_groundspeed_mps,
            roll_deg: snap.roll_rad * rad2deg,
            pitch_deg: snap.pitch_rad * rad2deg,
            gps_sats: snap.gps_sats,
            rssi_pct: snap.rc_rssi,
            warning: if !snap.imu_healthy {
                Some("IMU FAULT")
            } else if crate::safety_buzzer::is_safety_engaged() {
                Some("SAFETY ON")
            } else {
                None
            },
        };
        let n = render_displayport_frame(&telem, &mut frame_buf);
        if n > 0 {
            let _ = uart.blocking_write(&frame_buf[..n]);
            OSD_FRAMES_TX.fetch_add(1, Ordering::Relaxed);
        }
    }
}
