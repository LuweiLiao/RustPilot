//! 固定容量审计环，供黑匣子与地面站遥测读取。

use rp_bus::TimestampUs;
use rp_vehicles::FlightMode;

use super::{AuthoritySource, DenyReason};

pub const AUDIT_CAPACITY: usize = 32;

/// 审计记录。租约续期不单独记录，避免设定值流把历史挤出环。
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum AuthorityEvent {
    /// 空槽占位，不会出现在 `iter` 中
    #[default]
    Empty,
    LeaseGranted {
        source: AuthoritySource,
        at: TimestampUs,
        expires_at: TimestampUs,
    },
    ModeGranted {
        source: AuthoritySource,
        mode: FlightMode,
        at: TimestampUs,
    },
    Denied {
        source: AuthoritySource,
        reason: DenyReason,
        /// 最近一次被拒的时刻
        at: TimestampUs,
        /// 合并进本条的后续重复次数
        repeats: u16,
    },
    Preempted {
        source: AuthoritySource,
        by: AuthoritySource,
        at: TimestampUs,
    },
    LeaseExpired {
        source: AuthoritySource,
        at: TimestampUs,
    },
}

#[derive(Clone, Debug)]
pub struct AuditRing {
    events: [AuthorityEvent; AUDIT_CAPACITY],
    next: usize,
    len: usize,
    total: u32,
}

impl Default for AuditRing {
    fn default() -> Self {
        Self::new()
    }
}

impl AuditRing {
    pub const fn new() -> Self {
        Self {
            events: [AuthorityEvent::Empty; AUDIT_CAPACITY],
            next: 0,
            len: 0,
            total: 0,
        }
    }

    pub const fn len(&self) -> usize {
        self.len
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// 累计写入条数（不含合并的重复拒绝），遥测端用它发现被覆盖的记录
    pub const fn total_recorded(&self) -> u32 {
        self.total
    }

    /// 从旧到新遍历
    pub fn iter(&self) -> impl DoubleEndedIterator<Item = &AuthorityEvent> + '_ {
        let start = (self.next + AUDIT_CAPACITY - self.len) % AUDIT_CAPACITY;
        (0..self.len).map(move |i| &self.events[(start + i) % AUDIT_CAPACITY])
    }

    pub(super) fn push(&mut self, event: AuthorityEvent) {
        self.events[self.next] = event;
        self.next = (self.next + 1) % AUDIT_CAPACITY;
        self.len = (self.len + 1).min(AUDIT_CAPACITY);
        self.total = self.total.wrapping_add(1);
    }

    /// 记录拒绝。末尾连续的拒绝记录里已有同来源同原因时只累加计数。
    pub(super) fn push_denial(
        &mut self,
        source: AuthoritySource,
        reason: DenyReason,
        now: TimestampUs,
    ) {
        for back in 1..=self.len {
            let idx = (self.next + AUDIT_CAPACITY - back) % AUDIT_CAPACITY;
            match &mut self.events[idx] {
                AuthorityEvent::Denied {
                    source: s,
                    reason: r,
                    at,
                    repeats,
                } => {
                    if *s == source && *r == reason {
                        *at = now;
                        *repeats = repeats.saturating_add(1);
                        return;
                    }
                }
                _ => break,
            }
        }
        self.push(AuthorityEvent::Denied {
            source,
            reason,
            at: now,
            repeats: 0,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_ring_overwrites_oldest_first() {
        let expired = |us| AuthorityEvent::LeaseExpired {
            source: AuthoritySource::WasmScript,
            at: TimestampUs(us),
        };
        let mut ring = AuditRing::new();
        for i in 0..40 {
            ring.push(expired(i));
        }
        assert_eq!((ring.len(), ring.total_recorded()), (AUDIT_CAPACITY, 40));
        assert_eq!(ring.iter().next(), Some(&expired(8)));
        assert_eq!(ring.iter().next_back(), Some(&expired(39)));
    }
}
