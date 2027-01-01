//! Signing gate on every inbound router: offboard (`SET_ATTITUDE_TARGET`), GCS and service
//! frames all go through `dispatch_inbound_frame`.

extern crate std;
use super::mock_host::MockGcsHost;
use super::*;
use rp_ap_compat::mavlink_common::{CRC_EXTRA_SET_ATTITUDE_TARGET, MSG_ID_SET_ATTITUDE_TARGET};
use rp_ap_compat::mavlink_signing::{
    MavlinkSigner, MavlinkSigningConfig, UnsignedPolicy, VerifyResult,
};
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};

const KEY: [u8; 32] = [0x33; 32];

struct NoopWake;
impl Wake for NoopWake {
    fn wake(self: Arc<Self>) {}
}
fn block_on<F: core::future::Future>(f: F) -> F::Output {
    let waker = Waker::from(Arc::new(NoopWake));
    let mut cx = Context::from_waker(&waker);
    let mut f = std::pin::pin!(f);
    loop {
        if let Poll::Ready(v) = f.as_mut().poll(&mut cx) {
            return v;
        }
    }
}

fn cfg(policy: UnsignedPolicy) -> MavlinkSigningConfig {
    MavlinkSigningConfig {
        enabled: true,
        secret_key: KEY,
        accept_unsigned_policy: policy,
    }
}

/// Unsigned `SET_ATTITUDE_TARGET` (msg 82) asking for a 60 degree roll at 90 % thrust.
fn attitude_frame() -> std::vec::Vec<u8> {
    let mut p = [0u8; 39];
    let q = [0.866f32, 0.5, 0.0, 0.0];
    for (k, v) in q.iter().enumerate() {
        p[4 + 4 * k..8 + 4 * k].copy_from_slice(&v.to_le_bytes());
    }
    p[32..36].copy_from_slice(&0.9f32.to_le_bytes());
    let mut out = [0u8; 64];
    let n = rp_ap_compat::encode_mavlink_v2(
        42,
        191,
        0,
        MSG_ID_SET_ATTITUDE_TARGET,
        CRC_EXTRA_SET_ATTITUDE_TARGET,
        &p,
        &mut out,
    )
    .unwrap();
    out[..n].to_vec()
}

fn signed(mut f: std::vec::Vec<u8>, ts: u64) -> std::vec::Vec<u8> {
    let len = f[1] as usize;
    f.resize(12 + len + 13, 0);
    let mut gcs = MavlinkSigner::<1>::new(cfg(UnsignedPolicy::RejectAll));
    gcs.sign_v2_frame(&mut f, len, CRC_EXTRA_SET_ATTITUDE_TARGET, 1, ts)
        .unwrap();
    f
}

fn feed(h: &mut MockGcsHost, raw: &[u8], rej: &mut SigningRejectCounters) -> InboundOutcome {
    let mut seq = 0;
    block_on(dispatch_inbound_frame(
        h,
        raw,
        &mut seq,
        MavLinkSink::Usb,
        rej,
    ))
}

#[test]
fn unsigned_offboard_attitude_cannot_bypass_the_signing_gate() {
    let mut h = MockGcsHost::new();
    h.signer = Some(MavlinkSigner::new(cfg(UnsignedPolicy::AllowNonCritical)));
    let mut rej = SigningRejectCounters::default();
    let out = feed(&mut h, &attitude_frame(), &mut rej);
    assert_eq!(
        out,
        InboundOutcome::Rejected(VerifyResult::UnsignedRejected)
    );
    assert_eq!(h.attitude_cmds, 0);
    assert_eq!(rej.unsigned_rejected, 1);
    // Correctly signed by the key holder it is flown.
    let now_10us = h.now_us() / 10;
    let ok = feed(&mut h, &signed(attitude_frame(), now_10us), &mut rej);
    assert_eq!(ok, InboundOutcome::Dispatched);
    assert_eq!(h.attitude_cmds, 1);
}

#[test]
fn signing_disabled_keeps_every_router_working() {
    let mut h = MockGcsHost::new();
    let mut rej = SigningRejectCounters::default();
    assert_eq!(
        feed(&mut h, &attitude_frame(), &mut rej),
        InboundOutcome::Dispatched
    );
    assert_eq!(h.attitude_cmds, 1);
    assert_eq!(
        feed(&mut h, &[0xfd, 0, 0], &mut rej),
        InboundOutcome::Unknown
    );
    assert_eq!(rej.total(), 0);
}
