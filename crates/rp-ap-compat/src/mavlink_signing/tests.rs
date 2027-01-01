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
    let mut u = [0u8; 13];
    u[0] = 0xfd;
    u[1] = 3;
    u[7] = 75;
    u[10] = 0x90;
    u[11] = 1;
    assert_eq!(s.verify_frame(&u, 10), VerifyResult::UnsignedRejected);
}
