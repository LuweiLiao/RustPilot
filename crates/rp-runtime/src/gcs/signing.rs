//! MAVLink v2 signing gate: every inbound frame is checked against the host's signing
//! policy before the router acts on it.

use super::{handle_common_offboard_frame, handle_gcs_frame, handle_service_frame};
use super::{GcsHost, MavLinkSink};
use rp_ap_compat::mavlink_gcs::{decode_gcs_mavlink_v2, GcsInboundFrame};
use rp_ap_compat::mavlink_signing::VerifyResult;
use rp_ap_compat::{decode_common_inbound, decode_service_inbound};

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

/// What [`dispatch_inbound_frame`] did with a complete inbound frame.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum InboundOutcome {
    /// Passed the signing gate and was handled by one of the routers.
    Dispatched,
    /// Dropped by the signing gate (counted in the reject counters).
    Rejected(VerifyResult),
    /// Not a message any router handles.
    Unknown,
}

/// Single entry for every complete inbound frame on a link: service messages
/// (`DISTANCE_SENSOR`, `LANDING_TARGET`, `ADSB_VEHICLE`, ...), offboard messages
/// (`SET_ATTITUDE_TARGET`, `SET_POSITION_TARGET_*`, `COMMAND_INT`) and GCS messages are
/// all checked by [`GcsHost::verify_inbound_signature`] before they are decoded and acted
/// on, so no router is reachable around the signing gate.
pub async fn dispatch_inbound_frame<H: GcsHost>(
    h: &mut H,
    raw: &[u8],
    seq: &mut u8,
    sink: MavLinkSink,
    rejects: &mut SigningRejectCounters,
) -> InboundOutcome {
    let known = decode_service_inbound(raw).is_some()
        || decode_common_inbound(raw).is_some()
        || decode_gcs_mavlink_v2(raw).is_some();
    if !known {
        return InboundOutcome::Unknown;
    }
    let r = h.verify_inbound_signature(raw);
    if !rejects.admit(r) {
        return InboundOutcome::Rejected(r);
    }
    if let Some(service) = decode_service_inbound(raw) {
        handle_service_frame(h, service);
    } else if let Some(common) = decode_common_inbound(raw) {
        handle_common_offboard_frame(h, common);
    } else if let Some(frame) = decode_gcs_mavlink_v2(raw) {
        handle_gcs_frame(h, frame, raw, seq, sink).await;
    }
    InboundOutcome::Dispatched
}
