//! R09：时钟合理性。

use crate::schema::BoardSpec;

const STM32H74X_MAX_HZ: u32 = 480_000_000;

pub(super) fn check(spec: &BoardSpec, errors: &mut Vec<String>) {
    if spec.is_host_sim() {
        return;
    }
    if spec.board.hse_hz == 0 {
        errors.push("[R09] hse_hz must be non-zero".into());
    }
    let core_hz = spec.clocks.as_ref().map_or(0, |c| c.m7_core_hz);
    if core_hz == 0 {
        errors.push("[R09] clocks.m7_core_hz must be non-zero".into());
    }
    let arch = &spec.board.arch;
    let h74x = arch.starts_with("stm32h743") || arch.starts_with("stm32h753");
    if h74x && core_hz > STM32H74X_MAX_HZ {
        errors.push(format!(
            "[R09] m7_core_hz = {core_hz} exceeds the {arch} limit of {STM32H74X_MAX_HZ}"
        ));
    }
}
