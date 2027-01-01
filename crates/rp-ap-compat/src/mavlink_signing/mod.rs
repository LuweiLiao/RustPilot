mod sha256;
pub use sha256::Sha256;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum UnsignedPolicy {
    RejectAll,
    AllowNonCritical,
    AllowAll,
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct MavlinkSigningConfig {
    pub enabled: bool,
    pub secret_key: [u8; 32],
    pub accept_unsigned_policy: UnsignedPolicy,
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VerifyResult {
    Valid,
    UnsignedAllowed,
    InvalidLength,
    InvalidSignature,
    Replay,
    TimestampSkew,
    UnsignedRejected,
    Disabled,
}
#[derive(Debug)]
pub struct MavlinkSigner<const MAX_LINKS: usize = 8> {
    pub config: MavlinkSigningConfig,
    links: [(u8, u64, bool); MAX_LINKS],
}
impl<const N: usize> MavlinkSigner<N> {
    pub const fn new(config: MavlinkSigningConfig) -> Self {
        Self {
            config,
            links: [(0, 0, false); N],
        }
    }
    pub fn sign_v2_frame(
        &mut self,
        frame: &mut [u8],
        payload_len: usize,
        crc_extra: u8,
        link_id: u8,
        now_10us: u64,
    ) -> Option<usize> {
        if !self.config.enabled {
            return None;
        }
        let base = 12 + payload_len;
        if frame.len() < base + 13 || payload_len > 255 || frame.first().copied() != Some(0xfd) {
            return None;
        }
        frame[1] = payload_len as u8;
        frame[2] |= 1;
        let crc = x25(&frame[1..10 + payload_len], crc_extra);
        frame[10 + payload_len..12 + payload_len].copy_from_slice(&crc.to_le_bytes());
        let ts = now_10us & 0xffff_ffff_ffff;
        frame[base] = link_id;
        for i in 0..6 {
            frame[base + 1 + i] = (ts >> (8 * i)) as u8;
        }
        let mut h = Sha256::new();
        h.update(&self.config.secret_key);
        h.update(&frame[..base]);
        h.update(&frame[base..base + 7]);
        let digest = h.finalize();
        frame[base + 7..base + 13].copy_from_slice(&digest[..6]);
        Some(base + 13)
    }
    pub fn verify_frame(&mut self, frame: &[u8], now: u64) -> VerifyResult {
        if !self.config.enabled {
            return VerifyResult::Disabled;
        }
        if frame.len() < 12 || frame[0] != 0xfd {
            return VerifyResult::InvalidLength;
        }
        let len = frame[1] as usize;
        let signed = frame[2] & 1 != 0;
        if !signed {
            if frame.len() != 12 + len {
                return VerifyResult::InvalidLength;
            }
            let critical = is_critical(frame);
            if matches!(self.config.accept_unsigned_policy, UnsignedPolicy::AllowAll)
                || (matches!(
                    self.config.accept_unsigned_policy,
                    UnsignedPolicy::AllowNonCritical
                ) && !critical)
            {
                return VerifyResult::UnsignedAllowed;
            }
            return VerifyResult::UnsignedRejected;
        }
        if frame.len() != 12 + len + 13 {
            return VerifyResult::InvalidLength;
        }
        let base = 12 + len;
        let link_id = frame[base];
        let mut ts = 0u64;
        for i in 0..6 {
            ts |= (frame[base + 1 + i] as u64) << (8 * i);
        }
        if ts.abs_diff(now) > 6_000_000 {
            return VerifyResult::TimestampSkew;
        }
        let mut h = Sha256::new();
        h.update(&self.config.secret_key);
        h.update(&frame[..base]);
        h.update(&frame[base..base + 7]);
        let d = h.finalize();
        let mut diff = 0u8;
        for i in 0..6 {
            diff |= d[i] ^ frame[base + 7 + i];
        }
        if diff != 0 {
            return VerifyResult::InvalidSignature;
        }
        if let Some(slot) = self
            .links
            .iter()
            .position(|&(id, _, seen)| seen && id == link_id)
        {
            if ts <= self.links[slot].1 {
                return VerifyResult::Replay;
            }
            self.links[slot] = (link_id, ts, true);
            return VerifyResult::Valid;
        }
        if let Some(slot) = self.links.iter().position(|&(_, _, seen)| !seen) {
            self.links[slot] = (link_id, ts, true);
        } else if let Some((slot, _)) = self
            .links
            .iter()
            .enumerate()
            .min_by_key(|(_, entry)| entry.1)
        {
            self.links[slot] = (link_id, ts, true);
        } else {
            return VerifyResult::InvalidSignature;
        }
        VerifyResult::Valid
    }
}
fn x25(data: &[u8], extra: u8) -> u16 {
    let mut c = 0xffff;
    for &b in data.iter().chain(core::slice::from_ref(&extra)) {
        c ^= b as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    c
}
fn is_critical(f: &[u8]) -> bool {
    if f.len() < 10 {
        return true;
    }
    let id = (f[7] as u32) | ((f[8] as u32) << 8) | ((f[9] as u32) << 16);
    matches!(
        id,
        11 | 23 | 39..=47 | 70 | 73 | 75 | 76 | 82 | 84 | 86 | 110
    )
}
#[cfg(test)]
mod tests;
