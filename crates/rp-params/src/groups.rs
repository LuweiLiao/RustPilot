//! Parameter groups and selective generation counters.
use crate::{CoreParams, ParamMeta, PARAM_TABLE};

#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ParamGroupId {
    Atc,
    Wpnav,
    Ins,
    Frame,
    Alloc,
    Scr,
    Batt,
    Psc,
    Rtl,
    Land,
    Loit,
    NavL1,
    Tecs,
    Arspd,
    QuadPlane,
    Fence,
    Rally,
    Ahrs,
    Ek3,
    Rc,
    Gps,
    Can,
    Failsafe,
    Arming,
    Compass,
    Baro,
    Motor,
    SysId,
    Board,
    Servo,
    Serial,
    Other,
}

impl ParamGroupId {
    pub const COUNT: usize = 32;
    pub const fn from_group_str(group: &str) -> Self {
        if eq(group, "ATC") {
            Self::Atc
        } else if eq(group, "WPNAV") {
            Self::Wpnav
        } else if eq(group, "INS") {
            Self::Ins
        } else if eq(group, "FRAME") {
            Self::Frame
        } else if eq(group, "ALLOC") {
            Self::Alloc
        } else if eq(group, "SCR") {
            Self::Scr
        } else if eq(group, "BATT") || eq(group, "BATTERY") {
            Self::Batt
        } else if eq(group, "PSC") {
            Self::Psc
        } else if eq(group, "RTL") {
            Self::Rtl
        } else if eq(group, "LAND") {
            Self::Land
        } else if eq(group, "LOIT") {
            Self::Loit
        } else if eq(group, "NAVL1") {
            Self::NavL1
        } else if eq(group, "TECS") {
            Self::Tecs
        } else if eq(group, "ARSPD") {
            Self::Arspd
        } else if eq(group, "Q") || eq(group, "QUADPLANE") {
            Self::QuadPlane
        } else if eq(group, "FENCE") {
            Self::Fence
        } else if eq(group, "RALLY") {
            Self::Rally
        } else if eq(group, "AHRS") {
            Self::Ahrs
        } else if eq(group, "EK3") {
            Self::Ek3
        } else if starts_with_bytes(group, b"RC") {
            Self::Rc
        } else if eq(group, "GPS") {
            Self::Gps
        } else if eq(group, "CAN") {
            Self::Can
        } else if eq(group, "FS") || eq(group, "FAILSAFE") {
            Self::Failsafe
        } else if eq(group, "ARMING") {
            Self::Arming
        } else if eq(group, "COMPASS") {
            Self::Compass
        } else if eq(group, "BARO") {
            Self::Baro
        } else if eq(group, "MOT") || eq(group, "MOTOR") {
            Self::Motor
        } else if eq(group, "SYSID") {
            Self::SysId
        } else if eq(group, "BRD") || eq(group, "BOARD") {
            Self::Board
        } else if starts_with_bytes(group, b"SERVO") {
            Self::Servo
        } else if eq(group, "SERIAL") {
            Self::Serial
        } else {
            Self::Other
        }
    }
    const fn index(self) -> usize {
        self as usize
    }
}
const fn starts_with_bytes(value: &str, prefix: &[u8]) -> bool {
    let bytes = value.as_bytes();
    if prefix.len() > bytes.len() {
        return false;
    }
    let mut i = 0;
    while i < prefix.len() {
        if bytes[i] != prefix[i] {
            return false;
        }
        i += 1;
    }
    true
}

const fn eq(a: &str, b: &str) -> bool {
    let x = a.as_bytes();
    let y = b.as_bytes();
    if x.len() != y.len() {
        return false;
    }
    let mut i = 0;
    while i < x.len() {
        if x[i] != y[i] {
            return false;
        }
        i += 1;
    }
    true
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ParamGenerations {
    counters: [u16; ParamGroupId::COUNT],
}
impl Default for ParamGenerations {
    fn default() -> Self {
        Self {
            counters: [0; ParamGroupId::COUNT],
        }
    }
}
impl ParamGenerations {
    pub const fn new() -> Self {
        Self {
            counters: [0; ParamGroupId::COUNT],
        }
    }
    pub fn bump(&mut self, group: ParamGroupId) {
        self.counters[group.index()] = self.counters[group.index()].wrapping_add(1);
    }
    pub fn bump_all(&mut self) {
        let mut i = 0;
        while i < Self::COUNT {
            self.counters[i] = self.counters[i].wrapping_add(1);
            i += 1;
        }
    }
    pub const COUNT: usize = ParamGroupId::COUNT;
    pub const fn get(&self, group: ParamGroupId) -> u16 {
        self.counters[group.index()]
    }
    pub fn changed_since(&self, group: ParamGroupId, last: &mut u16) -> bool {
        let now = self.get(group);
        if now == *last {
            false
        } else {
            *last = now;
            true
        }
    }
}

impl ParamMeta {
    pub const fn group_id(&self) -> ParamGroupId {
        ParamGroupId::from_group_str(self.group)
    }
}
impl CoreParams {
    pub fn group_for_index(idx: usize) -> Option<ParamGroupId> {
        PARAM_TABLE.get(idx).map(ParamMeta::group_id)
    }
    pub fn group_for_name(name: &str) -> Option<ParamGroupId> {
        PARAM_TABLE
            .iter()
            .find(|m| m.ap_name == name)
            .map(ParamMeta::group_id)
            .or_else(|| {
                crate::EXTENDED_PARAM_TABLE
                    .iter()
                    .find(|m| m.ap_name == name)
                    .map(ParamMeta::group_id)
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn selective() {
        let mut g = ParamGenerations::new();
        let mut a = 0;
        assert!(!g.changed_since(ParamGroupId::Atc, &mut a));
        g.bump(ParamGroupId::Atc);
        assert!(g.changed_since(ParamGroupId::Atc, &mut a));
        let mut w = 0;
        assert!(!g.changed_since(ParamGroupId::Wpnav, &mut w));
        assert_eq!(ParamGroupId::from_group_str("RC1"), ParamGroupId::Rc);
        assert_eq!(ParamGroupId::from_group_str("RCMAP"), ParamGroupId::Rc);
        assert_eq!(ParamGroupId::from_group_str("SERVO8"), ParamGroupId::Servo);
    }
}
