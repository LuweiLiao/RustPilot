//! PA8 IMU 恒温加热。

use embassy_stm32::gpio::Output;
use embassy_time::{Duration, Timer};

use crate::rt_loop;

/// IMU heater hysteresis on CUAV X7+ PA8. Invalid or over-temperature input
/// always forces the heater off.
#[embassy_executor::task]
pub async fn imu_heater_task(mut heater: Output<'static>) -> ! {
    heater.set_low();
    loop {
        let temp = rt_loop::read_snapshot().temp_c;
        if temp.is_finite() && temp <= 55.0 {
            if temp < 45.0 {
                heater.set_high();
            } else if temp >= 45.5 {
                heater.set_low();
            }
        } else {
            heater.set_low();
        }
        Timer::after(Duration::from_millis(100)).await;
    }
}
