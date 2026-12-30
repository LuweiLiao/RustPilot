#![forbid(unsafe_code)]

//! Linux 机载端 / PC SITL 平台实现层（实现 `rp-pal` 契约）。

use std::time::Instant;

use rp_bus::TimestampUs;
use rp_pal::MonotonicClock;

#[derive(Debug)]
pub struct LinuxMonotonicClock {
    origin: Instant,
}

impl LinuxMonotonicClock {
    pub fn new() -> Self {
        Self {
            origin: Instant::now(),
        }
    }
}

impl Default for LinuxMonotonicClock {
    fn default() -> Self {
        Self::new()
    }
}

impl MonotonicClock for LinuxMonotonicClock {
    fn now_us(&self) -> TimestampUs {
        TimestampUs(self.origin.elapsed().as_micros() as u64)
    }
}
