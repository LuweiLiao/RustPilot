//! R04：定时器单一角色；R05：SERVO 编号与引脚数量。

use std::collections::BTreeSet;

use super::Claims;
use crate::schema::BoardSpec;

pub(super) fn check(spec: &BoardSpec, errors: &mut Vec<String>) {
    let mut timers = Claims::default();
    let mut servos = BTreeSet::new();
    for group in &spec.pwm_group {
        timers.claim(
            errors,
            "[R04] Timer",
            &group.timer,
            format!("PWM group {}", group.group),
        );
        if group.channels.len() != group.pins.len() {
            errors.push(format!(
                "[R05] PWM group {} channel/pin count mismatch ({} vs {})",
                group.group,
                group.channels.len(),
                group.pins.len()
            ));
        }
        for &channel in &group.channels {
            if !(1..=16).contains(&channel) {
                errors.push(format!("[R05] SERVO{channel} is outside 1..=16"));
            }
            if !servos.insert(channel) {
                errors.push(format!(
                    "[R05] SERVO{channel} assigned twice (again in PWM group {})",
                    group.group
                ));
            }
        }
    }
}
