//! RC 链路超时与接收机失控标志看门狗。

use rp_bus::{RcInput, TimestampUs};

/// 默认 RC 链路失控看门狗超时（500 ms）
pub const DEFAULT_RC_FAILSAFE_TIMEOUT_US: u64 = 500_000;

/// RC 链路超时失控看门狗：追踪最近有效帧时间并在超时或接收机报失控时置位 failsafe
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct RcFailsafeWatchdog {
    timeout_us: u64,
    last_valid_frame: Option<TimestampUs>,
    rx_reported_failsafe: bool,
}

impl RcFailsafeWatchdog {
    pub const fn new(timeout_us: u64) -> Self {
        Self {
            timeout_us,
            last_valid_frame: None,
            rx_reported_failsafe: false,
        }
    }

    pub const fn default_500ms() -> Self {
        Self::new(DEFAULT_RC_FAILSAFE_TIMEOUT_US)
    }

    /// 喂入最新解析得到的 [`RcInput`]
    pub fn feed(&mut self, rc: &RcInput) {
        self.rx_reported_failsafe = rc.failsafe;
        if !rc.failsafe {
            self.last_valid_frame = Some(rc.timestamp);
        }
    }

    /// 判定在 now 时刻 RC 链路是否处于失控状态
    pub fn is_failsafe(&self, now: TimestampUs) -> bool {
        if self.rx_reported_failsafe {
            return true;
        }
        match self.last_valid_frame {
            None => true,
            Some(last) => now.saturating_sub(last) > self.timeout_us,
        }
    }

    /// 将当前看门狗失控判定同步写回 `rc`（超时时同时将 `link_quality` 清零）
    pub fn apply(&self, rc: &mut RcInput, now: TimestampUs) -> bool {
        let fs = self.is_failsafe(now);
        rc.failsafe = fs;
        if fs {
            rc.link_quality = 0;
        }
        fs
    }

    #[inline]
    pub const fn timeout_us(&self) -> u64 {
        self.timeout_us
    }

    #[inline]
    pub const fn last_valid_frame(&self) -> Option<TimestampUs> {
        self.last_valid_frame
    }

    #[inline]
    pub const fn elapsed_since_valid_us(&self, now: TimestampUs) -> Option<u64> {
        match self.last_valid_frame {
            Some(last) => Some(now.saturating_sub(last)),
            None => None,
        }
    }
}

impl Default for RcFailsafeWatchdog {
    fn default() -> Self {
        Self::default_500ms()
    }
}
