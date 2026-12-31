//! Unit tests for the MSP v1 and BLHeli 4-Way session.

extern crate std;
use super::fourway::*;
use super::*;
use std::task::{Context, Poll, Waker};
use std::vec;
use std::vec::Vec;

fn block_on<F: core::future::Future>(future: F) -> F::Output {
    let waker = Waker::noop();
    let mut cx = Context::from_waker(waker);
    let mut future = std::pin::pin!(future);
    loop {
        if let Poll::Ready(value) = future.as_mut().poll(&mut cx) {
            return value;
        }
    }
}

struct Mock {
    now: u64,
    allow: bool,
    entered: bool,
    exited: bool,
    connected: bool,
    flash: [u8; 256],
}
impl Mock {
    fn new() -> Self {
        Self {
            now: 1_000_000,
            allow: true,
            entered: false,
            exited: false,
            connected: false,
            flash: [0; 256],
        }
    }
}
impl Esc4WayBackend for Mock {
    fn now_us(&self) -> u64 {
        self.now
    }
    fn uid_bytes(&self) -> [u8; 12] {
        *b"0123456789AB"
    }
    fn board_id(&self) -> [u8; 4] {
        *b"X7PL"
    }
    fn motor_pwm_us(&self) -> [u16; 4] {
        [1000, 1001, 1002, 1003]
    }
    fn rc_channels_us(&self) -> [u16; 16] {
        [1500; 16]
    }
    fn battery_voltage_dv(&self) -> u16 {
        160
    }
    fn armed(&self) -> bool {
        !self.allow
    }
    fn can_enter_passthrough(&self) -> bool {
        self.allow
    }
    async fn delay_ms(&mut self, ms: u32) {
        self.now += ms as u64 * 1000;
    }
    async fn enter_passthrough(&mut self) -> bool {
        self.entered = true;
        true
    }
    async fn exit_passthrough(&mut self) {
        self.exited = true;
        self.entered = false;
    }
    async fn bl_connect(&mut self, _chan: u8) -> Option<[u8; 4]> {
        self.connected = true;
        Some([0x10, 0xf3, 1, 0])
    }
    async fn bl_keep_alive(&mut self, _chan: u8) -> bool {
        self.connected
    }
    async fn bl_read_flash(&mut self, _chan: u8, addr: u16, dst: &mut [u8]) -> bool {
        let a = addr as usize;
        dst.copy_from_slice(&self.flash[a..a + dst.len()]);
        true
    }
    async fn bl_write_flash(&mut self, _chan: u8, addr: u16, data: &[u8]) -> bool {
        let a = addr as usize;
        self.flash[a..a + data.len()].copy_from_slice(data);
        true
    }
    async fn bl_verify_flash(&mut self, _chan: u8, addr: u16, data: &[u8]) -> u8 {
        let a = addr as usize;
        if self.flash[a..a + data.len()] == *data {
            BR_SUCCESS
        } else {
            BR_ERROR_VERIFY
        }
    }
    async fn bl_erase_page(&mut self, _chan: u8, page: u8) -> bool {
        let a = page as usize * 2;
        self.flash[a..a + 2].fill(0xff);
        true
    }
    async fn bl_exit_bootloader(&mut self, _chan: u8) {
        self.connected = false;
    }
}
fn msp(cmd: u8, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![b'$', b'M', b'<', payload.len() as u8, cmd];
    f.extend_from_slice(payload);
    let mut c = f[3] ^ cmd;
    for &x in payload {
        c ^= x;
    }
    f.push(c);
    f
}
fn four(cmd: u8, addr: u16, payload: &[u8]) -> Vec<u8> {
    let wire_payload = if payload.is_empty() {
        &[0u8][..]
    } else {
        payload
    };
    let mut f = vec![
        CMD_LOCAL_ESCAPE,
        cmd,
        (addr >> 8) as u8,
        addr as u8,
        if wire_payload.len() == 256 {
            0
        } else {
            wire_payload.len() as u8
        },
    ];
    f.extend_from_slice(wire_payload);
    let c = crc16_xmodem(&f);
    f.extend_from_slice(&c.to_be_bytes());
    f
}
fn feed<const N: usize>(s: &mut BlHeli4WaySession<N>, b: &mut Mock, frame: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    for &x in frame {
        block_on(s.feed_byte(x, b, |r| out.extend_from_slice(r)));
    }
    out
}
#[test]
fn crc_vectors() {
    assert_eq!(crc16_xmodem(b""), 0);
    assert_eq!(crc16_xmodem(b"123456789"), 0x31c3);
}
#[test]
fn msp_handshake_payloads_and_checksum() {
    let mut s = BlHeli4WaySession::<4>::new();
    let mut b = Mock::new();
    for (cmd, p) in [
        (1, &[0, 1, 44][..]),
        (2, b"BTFL"),
        (5, b"Dec 31 202618:00:005a9bafc"),
        (116, b"ARM;"),
        (119, &[0][..]),
        (160, b"0123456789AB"),
    ] {
        let r = feed(&mut s, &mut b, &msp(cmd, p));
        assert_eq!(&r[0..3], b"$M>");
        assert_eq!(r[4], cmd);
        let mut c = r[3] ^ r[4];
        for x in &r[5..r.len() - 1] {
            c ^= *x;
        }
        assert_eq!(c, r[r.len() - 1]);
    }
}
#[test]
fn set_4way_denied() {
    let mut s = BlHeli4WaySession::<4>::new();
    let mut b = Mock::new();
    b.allow = false;
    let r = feed(&mut s, &mut b, &msp(245, &[]));
    assert_eq!(r[5], 0);
    assert!(!s.is_fourway_active());
}
#[test]
fn set_4way_and_interface_commands() {
    let mut s = BlHeli4WaySession::<4>::new();
    let mut b = Mock::new();
    assert_eq!(feed(&mut s, &mut b, &msp(245, &[]))[5], 4);
    assert!(s.is_fourway_active());
    assert_eq!(
        feed(&mut s, &mut b, &four(CMD_INTERFACE_TEST_ALIVE, 0, &[0]))[6],
        ACK_OK
    );
    assert_eq!(
        feed(&mut s, &mut b, &four(CMD_PROTOCOL_GET_VERSION, 0, &[]))[5],
        SERIAL_4WAY_PROTOCOL_VER
    );
    assert_eq!(
        &feed(&mut s, &mut b, &four(CMD_INTERFACE_GET_NAME, 0, &[]))[5..14],
        b"m4wFCIntf"
    );
}
#[test]
fn device_flash_roundtrip() {
    let mut s = BlHeli4WaySession::<4>::new();
    let mut b = Mock::new();
    feed(&mut s, &mut b, &msp(245, &[]));
    feed(&mut s, &mut b, &four(CMD_DEVICE_INIT_FLASH, 0, &[0]));
    let data = [1, 2, 3, 4];
    feed(&mut s, &mut b, &four(CMD_DEVICE_WRITE, 0x20, &data));
    let r = feed(&mut s, &mut b, &four(CMD_DEVICE_READ, 0x20, &[4]));
    assert_eq!(&r[5..9], &data);
    let r = feed(&mut s, &mut b, &four(CMD_DEVICE_VERIFY, 0x20, &data));
    assert_eq!(r[6], ACK_OK);
}
#[test]
fn device_write_256_byte_zero_length_roundtrip_stays_synchronized() {
    let mut s = BlHeli4WaySession::<4>::new();
    let mut b = Mock::new();
    feed(&mut s, &mut b, &msp(245, &[]));
    feed(&mut s, &mut b, &four(CMD_DEVICE_INIT_FLASH, 0, &[0]));
    let data: Vec<u8> = (0..=255).collect();
    let reply = feed(&mut s, &mut b, &four(CMD_DEVICE_WRITE, 0, &data));
    assert_eq!(reply[6], ACK_OK);
    let reply = feed(&mut s, &mut b, &four(CMD_DEVICE_READ, 0, &[0]));
    assert_eq!(reply.len(), 264);
    assert_eq!(&reply[5..261], &data[..]);
    assert_eq!(reply[261], ACK_OK);
}
#[test]
fn interface_exit_calls_backend() {
    let mut s = BlHeli4WaySession::<4>::new();
    let mut b = Mock::new();
    feed(&mut s, &mut b, &msp(245, &[]));
    feed(&mut s, &mut b, &four(CMD_INTERFACE_EXIT, 0, &[]));
    assert!(!s.is_fourway_active());
    assert!(b.exited);
}
#[test]
fn invalid_crc_and_channel() {
    let mut s = BlHeli4WaySession::<4>::new();
    let mut b = Mock::new();
    feed(&mut s, &mut b, &msp(245, &[]));
    let mut bad = four(CMD_PROTOCOL_GET_VERSION, 0, &[]);
    let n = bad.len();
    bad[n - 1] ^= 1;
    assert_eq!(feed(&mut s, &mut b, &bad)[6], ACK_I_INVALID_CRC);
    assert_eq!(
        feed(&mut s, &mut b, &four(CMD_DEVICE_INIT_FLASH, 0, &[4]))[6],
        ACK_I_INVALID_CHANNEL
    );
}
#[test]
fn reconnect_resynchronizes_msp() {
    let mut s = BlHeli4WaySession::<4>::new();
    let mut b = Mock::new();
    feed(&mut s, &mut b, &msp(245, &[]));
    assert!(s.is_fourway_active());
    let r = feed(&mut s, &mut b, &msp(1, &[]));
    assert_eq!(r[4], 1);
    assert!(!s.is_fourway_active());
}
#[test]
fn abort_exits_active_session() {
    let mut s = BlHeli4WaySession::<4>::new();
    let mut b = Mock::new();
    feed(&mut s, &mut b, &msp(245, &[]));
    block_on(s.abort_if_active(&mut b));
    assert!(b.exited);
    assert!(!s.is_fourway_active());
}
