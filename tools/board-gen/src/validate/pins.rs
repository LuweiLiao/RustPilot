//! R01：IMU / UART / CAN / PWM 引脚独占。

use super::Claims;
use crate::schema::BoardSpec;

pub(super) fn check(spec: &BoardSpec, errors: &mut Vec<String>) {
    let mut pins = Claims::default();
    let mut claim = |pin: Option<&String>, owner: String| {
        if let Some(pin) = pin {
            pins.claim(errors, "[R01] Pin", pin, owner);
        }
    };
    for imu in &spec.imu {
        claim(Some(&imu.cs_pin), format!("IMU{}.cs ({})", imu.id, imu.bus));
        claim(imu.drdy_pin.as_ref(), format!("IMU{}.drdy", imu.id));
    }
    for uart in &spec.uart {
        let name = format!("SERIAL{} ({})", uart.ap_serial_index, uart.periph);
        claim(uart.tx_pin.as_ref(), format!("{name}.tx"));
        claim(uart.rx_pin.as_ref(), format!("{name}.rx"));
    }
    for can in &spec.can {
        claim(Some(&can.tx_pin), format!("{}.tx", can.periph));
        claim(Some(&can.rx_pin), format!("{}.rx", can.periph));
    }
    for group in &spec.pwm_group {
        for (index, pin) in group.pins.iter().enumerate() {
            claim(Some(pin), format!("{} output {}", group.timer, index + 1));
        }
    }
}
