//! Thread Mode 低优先级异步 UART7 诊断打印任务。

use core::fmt::Write as FmtWrite;

use embassy_futures::yield_now;
use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::Uart;
use heapless::String;

use super::shared::DIAG_CHANNEL;

#[embassy_executor::task]
pub async fn diag_uart_task(mut uart: Uart<'static, Blocking>) -> ! {
    let mut line: String<240> = String::new();
    loop {
        let rec = DIAG_CHANNEL.receive().await;
        line.clear();
        let _ = writeln!(
            line,
            "[X7+ {}s] P1={} P2={} imu={}({:03b}) rpy=({:+.2},{:+.2},{:+.2}) alt={:+.2}m jit={}us p1={}/{}us p2={}us arm={}\r",
            rec.uptime_s,
            rec.p1_loops,
            rec.p2_loops,
            rec.active_imu,
            rec.imu_mask,
            rec.roll_deg,
            rec.pitch_deg,
            rec.yaw_deg,
            rec.alt_m,
            rec.p1_jit_us,
            rec.p1_cpu_us,
            rec.p1_wall_us,
            rec.p2_exec_us,
            rec.armed as u8,
        );
        for chunk in line.as_bytes().chunks(16) {
            let _ = uart.blocking_write(chunk);
            yield_now().await;
        }
    }
}
