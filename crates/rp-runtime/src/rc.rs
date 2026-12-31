use rp_bus::RcInput;
use rp_params::CoreParams;
use rp_vehicles::{from_ardupilot_custom_mode, FlightMode, VehicleClass};
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RcSwitchEvents {
    pub arm_switch: bool,
    pub estop_active: bool,
    pub interlock_enabled: bool,
}
pub fn decode_rc_options(
    aux_options: &[u16; 8],
    ch_us: &[u16; 16],
    failsafe: bool,
) -> RcSwitchEvents {
    let mut e = RcSwitchEvents::default();
    for (i, &o) in aux_options.iter().enumerate() {
        let p = ch_us[4 + i];
        e.arm_switch |= !failsafe && (o == 41 || o == 153) && p >= 1700;
        e.estop_active |= o == 31 && !failsafe && p >= 1700;
        e.interlock_enabled |= !failsafe && o == 32 && p >= 1700;
    }
    e
}
pub fn rc_calibration_valid(p: &CoreParams) -> bool {
    let thr = (p.rcmap[2].clamp(1, 8) - 1) as usize;
    p.rcmap.iter().enumerate().all(|(axis, &ch)| {
        let i = (ch.clamp(1, 8) - 1) as usize;
        let min = p.rc_min[i];
        let trim = p.rc_trim[i];
        let max = p.rc_max[i];
        let ok = max.saturating_sub(min) >= 200;
        if axis == 2 || i == thr {
            ok && min <= trim && trim < max
        } else {
            ok && min < trim && trim < max
        }
    })
}
pub fn apply_rc_calibration(ch: &[u16; 16], mut rc: RcInput, p: &CoreParams) -> RcInput {
    let n = |one: u8, uni: bool| {
        let i = (one.clamp(1, 16) - 1) as usize;
        let raw = ch[i] as f32;
        let (min, trim, max, rev) = if i < p.rc_min.len() {
            (
                p.rc_min[i] as f32,
                p.rc_trim[i] as f32,
                p.rc_max[i] as f32,
                p.rc_rev[i] != 0,
            )
        } else {
            (1000.0, 1500.0, 2000.0, false)
        };
        if uni {
            let mut v = ((raw - min) / (max - min).max(100.0)).clamp(0.0, 1.0);
            if rev {
                v = 1.0 - v;
            }
            v
        } else {
            let mut v = if raw >= trim {
                ((raw - trim) / (max - trim).max(50.0)).clamp(0.0, 1.0)
            } else {
                -((trim - raw) / (trim - min).max(50.0)).clamp(0.0, 1.0)
            };
            if rev {
                v = -v;
            }
            v
        }
    };
    rc.roll = n(p.rcmap[0], false);
    rc.pitch = n(p.rcmap[1], false);
    rc.throttle = n(p.rcmap[2], true);
    rc.yaw = n(p.rcmap[3], false);
    for i in 0..12 {
        rc.aux[i] = n(i as u8 + 5, true);
    }
    let ti = (p.rcmap[2].clamp(1, 16) - 1) as usize;
    if p.fs_thr_enable > 0 && ch[ti] > 0 && ch[ti] < p.fs_thr_value {
        rc.failsafe = true;
    }
    rc
}
pub const fn fltmode_slot(p: u16) -> u8 {
    if p < 1230 {
        0
    } else if p < 1360 {
        1
    } else if p < 1490 {
        2
    } else if p < 1620 {
        3
    } else if p < 1750 {
        4
    } else {
        5
    }
}
#[derive(Copy, Clone, Debug, Default)]
pub struct RcStickActions {
    pub arm_request: Option<bool>,
    pub emergency_stop: Option<bool>,
    pub mode_switch: Option<FlightMode>,
}
pub struct RcStickStateMachine {
    arm_start: Option<u64>,
    disarm_start: Option<u64>,
    arm_latched: bool,
    disarm_latched: bool,
    last_slot: Option<u8>,
    pending: Option<u8>,
    stable: u8,
    last_arm: bool,
    last_estop: bool,
}
impl core::fmt::Debug for RcStickStateMachine {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RcStickStateMachine").finish()
    }
}
impl RcStickStateMachine {
    pub const fn new() -> Self {
        Self {
            arm_start: None,
            disarm_start: None,
            arm_latched: false,
            disarm_latched: false,
            last_slot: None,
            pending: None,
            stable: 0,
            last_arm: false,
            last_estop: false,
        }
    }
    pub fn update(
        &mut self,
        rc: &RcInput,
        ch: &[u16; 16],
        p: &CoreParams,
        vehicle: VehicleClass,
        safety: bool,
        now: u64,
    ) -> RcStickActions {
        let ev = decode_rc_options(
            &[
                p.rc5_option,
                p.rc6_option,
                p.rc7_option,
                p.rc8_option,
                0,
                0,
                0,
                0,
            ],
            ch,
            rc.failsafe,
        );
        let mut a = RcStickActions::default();
        if ev.estop_active != self.last_estop {
            a.emergency_stop = Some(ev.estop_active);
            self.last_estop = ev.estop_active;
        }
        if ev.arm_switch != self.last_arm && (!ev.arm_switch || (!safety && rc.throttle < 0.08)) {
            a.arm_request = Some(ev.arm_switch);
            self.last_arm = ev.arm_switch;
        }
        if !rc.failsafe {
            if rc.throttle < 0.08 && rc.yaw > 0.8 {
                self.disarm_start = None;
                self.disarm_latched = false;
                let s = self.arm_start.get_or_insert(now);
                if !self.arm_latched && now.saturating_sub(*s) >= 1_500_000 {
                    self.arm_latched = true;
                    a.arm_request = Some(true);
                }
            } else if rc.throttle < 0.08 && rc.yaw < -0.8 {
                self.arm_start = None;
                self.arm_latched = false;
                let s = self.disarm_start.get_or_insert(now);
                if !self.disarm_latched && now.saturating_sub(*s) >= 1_500_000 {
                    self.disarm_latched = true;
                    a.arm_request = Some(false);
                }
            } else {
                self.arm_start = None;
                self.disarm_start = None;
                self.arm_latched = false;
                self.disarm_latched = false;
            }
        }
        let idx = (p.fltmode_ch.clamp(5, 16) - 1) as usize;
        let mut pwm = ch[idx];
        if p.rc_rev[idx] != 0 {
            pwm = 3000u16.saturating_sub(pwm);
        }
        let slot = fltmode_slot(pwm);
        if self.last_slot.is_none() {
            self.last_slot = Some(slot);
            a.mode_switch = from_ardupilot_custom_mode(vehicle, p.fltmode[slot as usize] as u32);
        } else if self.last_slot != Some(slot) {
            if self.pending == Some(slot) {
                self.stable = self.stable.saturating_add(1);
                if self.stable >= 4 {
                    self.last_slot = Some(slot);
                    self.pending = None;
                    self.stable = 0;
                    a.mode_switch =
                        from_ardupilot_custom_mode(vehicle, p.fltmode[slot as usize] as u32);
                }
            } else {
                self.pending = Some(slot);
                self.stable = 1;
            }
        } else {
            self.pending = None;
            self.stable = 0;
        }
        a
    }
}
#[derive(Copy, Clone, Debug, Default)]
pub struct RcLinkTracker {
    pub last_valid_us: Option<u64>,
    pub active_mode: u8,
}
impl RcLinkTracker {
    pub const fn new() -> Self {
        Self {
            last_valid_us: None,
            active_mode: 0,
        }
    }
    pub fn mark_valid(&mut self, now: u64, mode: u8) {
        self.last_valid_us = Some(now);
        self.active_mode = mode;
    }
    pub fn failsafe(&self, now: u64) -> bool {
        self.last_valid_us
            .map_or(true, |t| now.saturating_sub(t) > 500_000)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn slot() {
        assert_eq!(fltmode_slot(1500), 3);
    }
    fn params() -> CoreParams {
        CoreParams::default()
    }
    #[test]
    fn calibration_accepts_throttle_trim_at_min() {
        let mut p = params();
        p.rc_trim[2] = p.rc_min[2];
        assert!(rc_calibration_valid(&p));
    }
    #[test]
    fn calibration_rejects_short_span() {
        let mut p = params();
        p.rc_max[0] = p.rc_min[0] + 199;
        assert!(!rc_calibration_valid(&p));
    }
    #[test]
    fn options_arm() {
        let mut c = [1500u16; 16];
        c[4] = 1800;
        let e = decode_rc_options(&[41, 0, 0, 0, 0, 0, 0, 0], &c, false);
        assert!(e.arm_switch);
    }
    #[test]
    fn options_estop_high() {
        let mut c = [1500u16; 16];
        c[4] = 1700;
        let e = decode_rc_options(&[31, 0, 0, 0, 0, 0, 0, 0], &c, false);
        assert!(e.estop_active);
    }
    #[test]
    fn options_interlock() {
        let mut c = [1500u16; 16];
        c[4] = 1800;
        let e = decode_rc_options(&[32, 0, 0, 0, 0, 0, 0, 0], &c, false);
        assert!(e.interlock_enabled);
    }
    #[test]
    fn link_timeout() {
        let mut t = RcLinkTracker::new();
        assert!(t.failsafe(1));
        t.mark_valid(100, 3);
        assert!(!t.failsafe(500_000));
        assert!(t.failsafe(600_001));
    }
    #[test]
    fn stick_arm_hold() {
        let mut sm = RcStickStateMachine::new();
        let mut r = RcInput::default();
        r.failsafe = false;
        r.throttle = 0.01;
        r.yaw = 0.9;
        let p = params();
        let c = [1500u16; 16];
        sm.update(&r, &c, &p, VehicleClass::QuadCopter, true, 1);
        assert_eq!(
            sm.update(&r, &c, &p, VehicleClass::QuadCopter, true, 1_500_001)
                .arm_request,
            Some(true)
        );
    }
    #[test]
    fn stick_disarm_hold() {
        let mut sm = RcStickStateMachine::new();
        let mut r = RcInput::default();
        r.failsafe = false;
        r.throttle = 0.01;
        r.yaw = -0.9;
        let p = params();
        let c = [1500u16; 16];
        sm.update(&r, &c, &p, VehicleClass::QuadCopter, false, 1);
        assert_eq!(
            sm.update(&r, &c, &p, VehicleClass::QuadCopter, false, 1_500_001)
                .arm_request,
            Some(false)
        );
    }
    #[test]
    fn apply_calibration_center() {
        let p = params();
        let c = [1500u16; 16];
        let r = apply_rc_calibration(&c, RcInput::default(), &p);
        assert!(r.roll.abs() < 0.01);
    }
}
