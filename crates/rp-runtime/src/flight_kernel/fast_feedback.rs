//! Fast loop actuator feedback: bidirectional DShot RPM telemetry drives the harmonic
//! notch and, with the board health mask, the motor loss reconfiguration of the allocator.

use super::FastLoopKernel;
use rp_control::{motor_health_from_erpm, ActuatorFeedback};

/// Telemetry older than this is ignored (no notch tracking, no stall detection).
pub const ERPM_STALE_S: f32 = 0.1;
/// A motor must read as stalled this long before it is treated as failed. Covers
/// spin-up after arming, when commands lead the measured RPM. A confirmed failure stays
/// latched until disarm: the reconfigured mixer stops commanding that motor, so its
/// telemetry can no longer show whether it recovered.
pub const STALL_CONFIRM_S: f32 = 0.25;
/// First order slew applied to the eRPM notch centre per update.
pub const ERPM_NOTCH_SLEW: f32 = 0.2;
/// Lowest notch centre the eRPM tracker may select.
pub const ERPM_NOTCH_MIN_HZ: f32 = 45.0;

impl FastLoopKernel {
    /// Latest motor telemetry from the board: `motor_rpm` is the mechanical RPM per output
    /// channel decoded from bidirectional DShot eRPM (eRPM divided by pole pairs, 0 when
    /// the ESC reported nothing), `healthy_mask` the board view of which outputs work.
    pub fn update_actuator_feedback(&mut self, fb: ActuatorFeedback) {
        self.actuator_fb = fb;
        self.fb_tick = Some(self.tick);
    }

    /// Feedback handed to the allocator on the last armed tick.
    pub fn last_feedback(&self) -> ActuatorFeedback {
        self.last_feedback
    }

    pub(super) fn feedback_fresh(&self) -> bool {
        let limit = (self.p1_freq_hz * ERPM_STALE_S) as u32;
        self.fb_tick
            .is_some_and(|t| self.tick.wrapping_sub(t) <= limit.max(1))
    }

    /// Board health mask combined with latched RPM stalls of the multicopter motors.
    /// Stale telemetry adds no new stall evidence but keeps latched failures. Only called
    /// from the armed mixer (`arm_stage` is taken out of `self` at that point, so
    /// `is_armed()` cannot be used here).
    pub(super) fn allocation_feedback(&mut self) -> ActuatorFeedback {
        let mut fb = self.actuator_fb;
        let confirm = (self.p1_freq_hz * STALL_CONFIRM_S).max(1.0) as u16;
        if self.feedback_fresh() {
            let mc = self.allocator.multicopter_motor_count().min(16);
            let instant = motor_health_from_erpm(&self.last_motor_cmd, &fb.motor_rpm, mc, true);
            let all = if mc == 0 {
                0
            } else {
                (((1u32 << mc) - 1) & 0xFFFF) as u16
            };
            // Every motor "stalled" at once is a telemetry outage (ESC without bidirectional
            // DShot, broken telemetry path), not proof of thrust loss: latching it would cut
            // all motors to idle in flight. It adds no stall evidence.
            let outage = mc > 0 && instant & all == 0;
            for (k, ticks) in self.stall_ticks.iter_mut().enumerate().take(mc) {
                if outage {
                    break;
                }
                if *ticks >= confirm {
                    continue;
                }
                *ticks = if instant & (1 << k) == 0 {
                    ticks.saturating_add(1)
                } else {
                    0
                };
            }
        } else {
            fb.motor_rpm = [0.0; 16];
        }
        let mut stalled = 0u16;
        for (k, &ticks) in self.stall_ticks.iter().enumerate() {
            if ticks >= confirm {
                stalled |= 1 << k;
            }
        }
        fb.healthy_mask &= !stalled;
        self.last_feedback = fb;
        fb
    }

    /// Motors currently latched as failed from RPM telemetry (bit k = motor k).
    pub fn stalled_motor_mask(&self) -> u16 {
        let confirm = (self.p1_freq_hz * STALL_CONFIRM_S).max(1.0) as u16;
        self.stall_ticks
            .iter()
            .enumerate()
            .filter(|(_, &t)| t >= confirm)
            .fold(0, |m, (k, _)| m | (1 << k))
    }

    /// Retunes the notch from fresh RPM telemetry once per decimation window. Returns
    /// `true` when eRPM drove the notch; otherwise the FFT peak from the slow loop does.
    pub(super) fn update_erpm_notch(&mut self) -> bool {
        if !self.params.harmonic_notch_enable || !self.feedback_fresh() {
            return false;
        }
        let hz = self.notch.update_from_erpm(
            &self.actuator_fb.motor_rpm,
            self.actuator_fb.healthy_mask,
            ERPM_NOTCH_MIN_HZ,
            self.p1_freq_hz * 0.45,
            ERPM_NOTCH_SLEW,
        );
        hz > 0.0
    }
}
