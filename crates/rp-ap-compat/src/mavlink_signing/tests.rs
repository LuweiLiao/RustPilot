use super::*;
#[test]
fn sha256_fips_vectors() {
    let h = Sha256::new();
    assert_eq!(
        h.finalize(),
        hex("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855")
    );
    let mut h = Sha256::new();
    h.update(b"abc");
    assert_eq!(
        h.finalize(),
        hex("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad")
    );
    let mut h = Sha256::new();
    h.update(&[b'a'; 1000]);
    assert_eq!(
        h.finalize(),
        hex("41edece42d63e8d9bf515a9ba6932e1c20cbc9f5a5d134645adb5db1b9737ea3")
    );
}
fn hex(s: &str) -> [u8; 32] {
    let b = s.as_bytes();
    let mut o = [0; 32];
    for i in 0..32 {
        o[i] = (d(b[i * 2]) << 4) | d(b[i * 2 + 1]);
    }
    o
}
fn d(x: u8) -> u8 {
    match x {
        b'0'..=b'9' => x - b'0',
        b'a'..=b'f' => x - b'a' + 10,
        _ => 0,
    }
}
#[test]
fn sign_verify_and_replay() {
    let key = [7u8; 32];
    let cfg = MavlinkSigningConfig {
        enabled: true,
        secret_key: key,
        accept_unsigned_policy: UnsignedPolicy::RejectAll,
    };
    let mut s = MavlinkSigner::<2>::new(cfg);
    let mut f = [0u8; 64];
    f[0] = 0xfd;
    f[1] = 3;
    f[7] = 0;
    f[8] = 0;
    f[9] = 0;
    f[10..13].copy_from_slice(&[1, 2, 3]);
    let n = s.sign_v2_frame(&mut f, 3, 50, 1, 100).unwrap();
    assert_eq!(n, 28);
    assert_eq!(s.verify_frame(&f[..n], 100), VerifyResult::Valid);
    assert_eq!(s.verify_frame(&f[..n], 100), VerifyResult::Replay);
}
#[test]
fn tamper_and_unsigned_policy() {
    let key = [1u8; 32];
    let cfg = MavlinkSigningConfig {
        enabled: true,
        secret_key: key,
        accept_unsigned_policy: UnsignedPolicy::RejectAll,
    };
    let mut s = MavlinkSigner::<1>::new(cfg);
    let mut f = [0u8; 40];
    f[0] = 0xfd;
    f[1] = 1;
    f[7] = 75;
    f[10] = 0x90;
    f[11] = 1;
    let n = s.sign_v2_frame(&mut f, 1, 0, 0, 10).unwrap();
    f[12] ^= 1;
    assert_eq!(s.verify_frame(&f[..n], 10), VerifyResult::InvalidSignature);
    let mut u = [0u8; 12];
    u[0] = 0xfd;
    u[1] = 0;
    u[7] = 75;
    u[10] = 0x90;
    u[11] = 1;
    assert_eq!(s.verify_frame(&u, 10), VerifyResult::UnsignedRejected);
}

fn config(key: [u8; 32], policy: UnsignedPolicy) -> MavlinkSigningConfig {
    MavlinkSigningConfig {
        enabled: true,
        secret_key: key,
        accept_unsigned_policy: policy,
    }
}
fn signed_frame(key: [u8; 32], link: u8, ts: u64, msg_id: u8) -> ([u8; 64], usize) {
    let mut s = MavlinkSigner::<1>::new(config(key, UnsignedPolicy::RejectAll));
    let mut f = [0u8; 64];
    f[0] = 0xfd;
    f[1] = 0;
    f[7] = msg_id;
    let n = s.sign_v2_frame(&mut f, 0, 0, link, ts).unwrap();
    (f, n)
}
#[test]
fn arbitrary_link_id_and_symmetric_clock_skew() {
    let key = [3u8; 32];
    let (f, n) = signed_frame(key, 200, 1_000_500, 0);
    let mut s = MavlinkSigner::<1>::new(config(key, UnsignedPolicy::RejectAll));
    assert_eq!(s.verify_frame(&f[..n], 1_000_000), VerifyResult::Valid);
    let (future, n2) = signed_frame(key, 201, 7_000_500, 0);
    assert_eq!(
        s.verify_frame(&future[..n2], 0),
        VerifyResult::TimestampSkew
    );
}
#[test]
fn wrong_key_does_not_consume_timestamp() {
    let key = [4u8; 32];
    let (f, n) = signed_frame(key, 200, 500, 0);
    let mut wrong = MavlinkSigner::<1>::new(config([5u8; 32], UnsignedPolicy::RejectAll));
    assert_eq!(
        wrong.verify_frame(&f[..n], 500),
        VerifyResult::InvalidSignature
    );
    let mut right = MavlinkSigner::<1>::new(config(key, UnsignedPolicy::RejectAll));
    assert_eq!(right.verify_frame(&f[..n], 500), VerifyResult::Valid);
}
#[test]
fn unsigned_policy_critical_control_messages() {
    let key = [6u8; 32];
    let mut s = MavlinkSigner::<2>::new(config(key, UnsignedPolicy::AllowNonCritical));
    let mut heartbeat = [0u8; 12];
    heartbeat[0] = 0xfd;
    assert_eq!(s.verify_frame(&heartbeat, 0), VerifyResult::UnsignedAllowed);
    for id in [75u8, 70u8] {
        let mut frame = [0u8; 12];
        frame[0] = 0xfd;
        frame[7] = id;
        assert_eq!(s.verify_frame(&frame, 0), VerifyResult::UnsignedRejected);
    }
}

/// 2027 in 10 us ticks since 2015-01-01: what Mission Planner / QGC put in the signature.
const GCS_EPOCH_10US: u64 = 12 * 365 * 86_400 * 100_000;
#[test]
fn rolling_clock_accepts_real_gcs_epoch_and_still_rejects_replay_and_stale() {
    let key = [9u8; 32];
    let mut s = MavlinkSigner::<2>::new(config(key, UnsignedPolicy::RejectAll));
    // Boot relative local clock: the symmetric check rejects the GCS epoch outright.
    let (f, n) = signed_frame(key, 1, GCS_EPOCH_10US, 0);
    assert_eq!(s.verify_frame(&f[..n], 500), VerifyResult::TimestampSkew);
    let mut s = MavlinkSigner::<2>::new(config(key, UnsignedPolicy::RejectAll));
    assert_eq!(s.verify_frame_rolling(&f[..n], 500), VerifyResult::Valid);
    assert_eq!(s.verify_frame_rolling(&f[..n], 600), VerifyResult::Replay);
    // A forged future timestamp without the key does not move the clock.
    let (bad, bn) = signed_frame([1u8; 32], 2, GCS_EPOCH_10US * 2, 0);
    assert_eq!(
        s.verify_frame_rolling(&bad[..bn], 700),
        VerifyResult::InvalidSignature
    );
    // Another link 30 s behind the learnt clock is fine, 2 min behind is stale.
    let (ok, on) = signed_frame(key, 3, GCS_EPOCH_10US - 3_000_000, 0);
    assert_eq!(s.verify_frame_rolling(&ok[..on], 800), VerifyResult::Valid);
    let (old, oldn) = signed_frame(key, 4, GCS_EPOCH_10US - 12_000_000, 0);
    assert_eq!(
        s.verify_frame_rolling(&old[..oldn], 900),
        VerifyResult::TimestampSkew
    );
    // The clock keeps running with local time after it was learnt.
    let later = 900 + 20_000_000; // 200 s later
    let (late, ln) = signed_frame(key, 5, GCS_EPOCH_10US + 100, 0);
    assert_eq!(
        s.verify_frame_rolling(&late[..ln], later),
        VerifyResult::TimestampSkew
    );
}
#[test]
fn rolling_clock_rejects_short_and_crafted_lengths() {
    let key = [2u8; 32];
    let mut s = MavlinkSigner::<1>::new(config(key, UnsignedPolicy::RejectAll));
    let (mut f, n) = signed_frame(key, 1, GCS_EPOCH_10US, 0);
    assert_eq!(
        s.verify_frame_rolling(&f[..5], 0),
        VerifyResult::InvalidLength
    );
    assert_eq!(
        s.verify_frame_rolling(&f[..n - 1], 0),
        VerifyResult::InvalidLength
    );
    f[1] = 200; // length field larger than the buffer
    assert_eq!(
        s.verify_frame_rolling(&f[..n], 0),
        VerifyResult::InvalidLength
    );
}
