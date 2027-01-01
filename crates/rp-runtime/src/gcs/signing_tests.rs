//! Signing gate tests: real SHA-256 signed MAVLink v2 frames through `handle_signed_gcs_frame`.

extern crate std;
use super::mock_host::MockGcsHost;
use super::*;
use rp_ap_compat::mavlink_signing::{
    MavlinkSigner, MavlinkSigningConfig, UnsignedPolicy, VerifyResult,
};
use rp_vehicles::FlightMode;
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};

const KEY: [u8; 32] = [0x5a; 32];
/// `MockGcsHost::now_us()` in the signer's 10 us units.
const NOW_10US: u64 = 100_000;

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

fn config(policy: UnsignedPolicy) -> MavlinkSigningConfig {
    MavlinkSigningConfig {
        enabled: true,
        secret_key: KEY,
        accept_unsigned_policy: policy,
    }
}

fn host(policy: UnsignedPolicy) -> MockGcsHost {
    let mut h = MockGcsHost::new();
    h.signer = Some(MavlinkSigner::new(config(policy)));
    h
}

/// MAVLink X.25 CRC over header and payload plus CRC_EXTRA; anyone can compute it.
fn x25(data: &[u8], extra: u8) -> u16 {
    let mut c: u16 = 0xffff;
    for &b in data.iter().chain(core::iter::once(&extra)) {
        let mut t = b ^ (c as u8);
        t ^= t << 4;
        c = (c >> 8) ^ ((t as u16) << 8) ^ ((t as u16) << 3) ^ ((t as u16) >> 4);
    }
    c
}

/// Rewrites the frame CRC after a payload edit (6 byte SET_MODE payload).
fn fix_crc(f: &mut [u8]) {
    let crc = x25(&f[1..16], rp_ap_compat::mavlink_gcs::CRC_EXTRA_SET_MODE);
    f[16..18].copy_from_slice(&crc.to_le_bytes());
}

/// Unsigned SET_MODE (msg 11) frame selecting ArduCopter Land (custom mode 9).
fn set_mode_frame() -> std::vec::Vec<u8> {
    let mut f = std::vec![0u8; 12 + 6];
    f[0] = 0xfd;
    f[1] = 6;
    f[5] = 42;
    f[6] = 190;
    f[7] = rp_ap_compat::mavlink_gcs::MSG_ID_SET_MODE as u8;
    f[10..14].copy_from_slice(&9u32.to_le_bytes());
    f[14] = 1;
    f[15] = 1;
    fix_crc(&mut f);
    f
}

/// The same frame signed by a GCS holding `KEY`, at `ts_10us`.
fn signed_set_mode(ts_10us: u64) -> std::vec::Vec<u8> {
    let mut f = set_mode_frame();
    f.resize(12 + 6 + 13, 0);
    let mut gcs = MavlinkSigner::<1>::new(config(UnsignedPolicy::RejectAll));
    let n = gcs
        .sign_v2_frame(
            &mut f,
            6,
            rp_ap_compat::mavlink_gcs::CRC_EXTRA_SET_MODE,
            3,
            ts_10us,
        )
        .unwrap();
    assert_eq!(n, f.len());
    f
}

fn feed(h: &mut MockGcsHost, raw: &[u8], rejects: &mut SigningRejectCounters) -> VerifyResult {
    let frame = decode_gcs_mavlink_v2(raw).expect("SET_MODE decodes");
    let mut seq = 0;
    block_on(handle_signed_gcs_frame(
        h,
        frame,
        raw,
        &mut seq,
        MavLinkSink::Usb,
        rejects,
    ))
}

#[test]
fn valid_signed_frame_is_dispatched() {
    let mut h = host(UnsignedPolicy::RejectAll);
    let mut rej = SigningRejectCounters::default();
    assert_eq!(
        feed(&mut h, &signed_set_mode(NOW_10US), &mut rej),
        VerifyResult::Valid
    );
    assert_eq!(h.mode, Some(FlightMode::Land));
    assert_eq!(rej.total(), 0);
}

#[test]
fn tampered_payload_is_rejected_and_counted() {
    let mut h = host(UnsignedPolicy::RejectAll);
    let mut rej = SigningRejectCounters::default();
    let mut f = signed_set_mode(NOW_10US);
    f[10] = 6; // custom mode 9 (Land) -> 6 (RTL) after signing, CRC recomputed
    fix_crc(&mut f);
    assert_eq!(feed(&mut h, &f, &mut rej), VerifyResult::InvalidSignature);
    assert_eq!(h.mode, None);
    assert_eq!(rej.invalid_signature, 1);
    let mut g = signed_set_mode(NOW_10US + 1);
    let last = g.len() - 1;
    g[last] ^= 0x01; // corrupt the signature itself
    assert_eq!(feed(&mut h, &g, &mut rej), VerifyResult::InvalidSignature);
    assert_eq!(rej.invalid_signature, 2);
    assert_eq!(h.mode, None);
}

#[test]
fn replayed_frame_is_rejected_after_first_use() {
    let mut h = host(UnsignedPolicy::RejectAll);
    let mut rej = SigningRejectCounters::default();
    let f = signed_set_mode(NOW_10US);
    assert_eq!(feed(&mut h, &f, &mut rej), VerifyResult::Valid);
    h.mode = None;
    assert_eq!(feed(&mut h, &f, &mut rej), VerifyResult::Replay);
    assert_eq!(h.mode, None);
    assert_eq!(rej.replay, 1);
    // An older timestamp on the same link is a replay as well.
    let old = signed_set_mode(NOW_10US - 50);
    assert_eq!(feed(&mut h, &old, &mut rej), VerifyResult::Replay);
    assert_eq!(rej.replay, 2);
    // A strictly newer one is accepted.
    assert_eq!(
        feed(&mut h, &signed_set_mode(NOW_10US + 5), &mut rej),
        VerifyResult::Valid
    );
    assert_eq!(h.mode, Some(FlightMode::Land));
}

#[test]
fn stale_timestamp_is_rejected() {
    let mut h = host(UnsignedPolicy::RejectAll);
    let mut rej = SigningRejectCounters::default();
    let far = signed_set_mode(NOW_10US + 7_000_000);
    assert_eq!(feed(&mut h, &far, &mut rej), VerifyResult::TimestampSkew);
    assert_eq!(rej.timestamp_skew, 1);
    assert_eq!(h.mode, None);
}

#[test]
fn unsigned_critical_frame_is_rejected_but_policy_can_allow_it() {
    let mut h = host(UnsignedPolicy::AllowNonCritical);
    let mut rej = SigningRejectCounters::default();
    // SET_MODE is a critical message: unsigned copies need a signature.
    assert_eq!(
        feed(&mut h, &set_mode_frame(), &mut rej),
        VerifyResult::UnsignedRejected
    );
    assert_eq!(h.mode, None);
    assert_eq!(rej.unsigned_rejected, 1);
    let mut open = host(UnsignedPolicy::AllowAll);
    assert_eq!(
        feed(&mut open, &set_mode_frame(), &mut rej),
        VerifyResult::UnsignedAllowed
    );
    assert_eq!(open.mode, Some(FlightMode::Land));
    assert_eq!(rej.total(), 1);
}

#[test]
fn hosts_without_signing_keep_dispatching() {
    let mut h = MockGcsHost::new();
    let mut rej = SigningRejectCounters::default();
    assert_eq!(
        feed(&mut h, &set_mode_frame(), &mut rej),
        VerifyResult::Disabled
    );
    assert_eq!(h.mode, Some(FlightMode::Land));
    assert_eq!(rej.total(), 0);
}
