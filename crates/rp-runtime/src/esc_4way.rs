//! Sans-I/O MSP v1 and BLHeli 4-way protocol primitives.
use core::future::Future;
pub fn crc16_xmodem(data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}
pub trait Esc4WayBackend {
    type Error;
    fn now_us(&self) -> u64;
    fn uid_bytes(&self) -> [u8; 12];
    fn board_id(&self) -> [u8; 4];
    fn motor_pwm_us(&self) -> [u16; 4];
    fn rc_channels_us(&self) -> [u16; 16];
    fn battery_voltage_dv(&self) -> u16;
    fn armed(&self) -> bool;
    fn enter_passthrough(&mut self) -> impl Future<Output = Result<(), Self::Error>>;
    fn exit_passthrough(&mut self) -> impl Future<Output = Result<(), Self::Error>>;
    fn connect_1wire(&mut self, motor: u8) -> impl Future<Output = Result<(), Self::Error>>;
    fn keep_alive(&mut self) -> impl Future<Output = Result<(), Self::Error>>;
    fn read_eeprom(
        &mut self,
        addr: u16,
        len: u8,
    ) -> impl Future<Output = Result<[u8; 192], Self::Error>>;
    fn write_eeprom(
        &mut self,
        addr: u16,
        data: &[u8],
    ) -> impl Future<Output = Result<(), Self::Error>>;
    fn verify_eeprom(&mut self) -> impl Future<Output = Result<bool, Self::Error>>;
    fn erase_eeprom(&mut self) -> impl Future<Output = Result<(), Self::Error>>;
    fn reset_esc(&mut self) -> impl Future<Output = Result<(), Self::Error>>;
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SessionState {
    Idle,
    Passthrough,
}
#[derive(Copy, Clone, Debug)]
pub struct BlHeli4WaySession<const N: usize = 4> {
    pub state: SessionState,
    pub selected: u8,
    pub motors: [u8; N],
}
impl<const N: usize> Default for BlHeli4WaySession<N> {
    fn default() -> Self {
        Self {
            state: SessionState::Idle,
            selected: 0,
            motors: [0; N],
        }
    }
}
impl<const N: usize> BlHeli4WaySession<N> {
    pub const fn new() -> Self {
        Self {
            state: SessionState::Idle,
            selected: 0,
            motors: [0; N],
        }
    }
    pub fn reset(&mut self) {
        self.state = SessionState::Idle;
        self.selected = 0;
    }
    pub fn msp_response<B: Esc4WayBackend>(
        &self,
        b: &B,
        cmd: u16,
        payload: &[u8],
        out: &mut [u8; 256],
    ) -> usize {
        let mut p = [0u8; 64];
        let n = match cmd {
            1 => {
                p[..3].copy_from_slice(&[0, 1, 0]);
                3
            }
            2 => {
                p[..4].copy_from_slice(b"RUST");
                4
            }
            3 => {
                p[..3].copy_from_slice(b"1.0");
                3
            }
            4 => {
                p[..4].copy_from_slice(&b.board_id());
                4
            }
            5 => {
                let s = b"RustPilot build 2026-12-31";
                p[..s.len().min(26)].copy_from_slice(&s[..s.len().min(26)]);
                26
            }
            10 => {
                p[..8].copy_from_slice(b"RustPilot");
                8
            }
            119 => {
                p[..4].copy_from_slice(&[0, 1, 2, 3]);
                4
            }
            160 => {
                let id = b.uid_bytes();
                p[..12].copy_from_slice(&id);
                12
            }
            _ => {
                let l = payload.len().min(64);
                p[..l].copy_from_slice(&payload[..l]);
                l
            }
        };
        let l = n.min(255);
        if out.len() < l + 6 {
            return 0;
        }
        out[0] = b'$';
        out[1] = b'M';
        out[2] = b'>';
        out[3] = l as u8;
        out[4] = cmd as u8;
        out[5..5 + l].copy_from_slice(&p[..l]);
        let mut c = out[3] ^ out[4];
        for x in &out[5..5 + l] {
            c ^= *x;
        }
        out[5 + l] = c;
        6 + l
    }
}
