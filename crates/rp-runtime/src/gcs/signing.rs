//! MAVLink v2 signing gate: every inbound frame is checked against the host's signing
//! policy before the router acts on it.

use super::{handle_gcs_frame, GcsHost, MavLinkSink};
use rp_ap_compat::mavlink_gcs::GcsInboundFrame;
use rp_ap_compat::mavlink_signing::VerifyResult;

/// Inbound frames dropped by the signing gate, by reason.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct SigningRejectCounters {
    pub invalid_length: u32,
    pub invalid_signature: u32,
    pub replay: u32,
    pub timestamp_skew: u32,
    pub unsigned_rejected: u32,
}

impl SigningRejectCounters {
    pub const fn total(&self) -> u32 {
        self.invalid_length
            .saturating_add(self.invalid_signature)
            .saturating_add(self.replay)
            .saturating_add(self.timestamp_skew)
            .saturating_add(self.unsigned_rejected)
    }

    /// Counts `r` when it rejects the frame; returns `true` when the frame may be handled.
    pub fn admit(&mut self, r: VerifyResult) -> bool {
        let slot = match r {
            VerifyResult::Valid | VerifyResult::UnsignedAllowed | VerifyResult::Disabled => {
                return true
            }
            VerifyResult::InvalidLength => &mut self.invalid_length,
            VerifyResult::InvalidSignature => &mut self.invalid_signature,
            VerifyResult::Replay => &mut self.replay,
            VerifyResult::TimestampSkew => &mut self.timestamp_skew,
            VerifyResult::UnsignedRejected => &mut self.unsigned_rejected,
        };
        *slot = slot.saturating_add(1);
        false
    }
}

/// Verifies `raw` with [`GcsHost::verify_inbound_signature`] and dispatches `frame` only
/// when it passes. Rejections are counted in `rejects` and the frame is dropped silently
/// (no reply, so a forger learns nothing). Returns the verification result.
pub async fn handle_signed_gcs_frame<H: GcsHost>(
    h: &mut H,
    frame: GcsInboundFrame,
    raw: &[u8],
    seq: &mut u8,
    sink: MavLinkSink,
    rejects: &mut SigningRejectCounters,
) -> VerifyResult {
    let r = h.verify_inbound_signature(raw);
    if rejects.admit(r) {
        handle_gcs_frame(h, frame, raw, seq, sink).await;
    }
    r
}
