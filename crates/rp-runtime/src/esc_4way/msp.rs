//! MSP v1 frame parser and command replies.

use super::{BlHeli4WaySession, Esc4WayBackend, SessionState};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(super) enum MspState {
    Idle,
    M,
    Dir,
    Size,
    Cmd,
    Payload,
    Checksum,
}

impl<const N: usize> BlHeli4WaySession<N> {
    pub(super) async fn process_msp_byte<B: Esc4WayBackend, F: FnMut(&[u8])>(
        &mut self,
        b: u8,
        backend: &mut B,
        send: &mut F,
    ) -> bool {
        match self.msp_state {
            MspState::Idle => {
                if b == b'$' {
                    self.msp_state = MspState::M;
                    true
                } else {
                    false
                }
            }
            MspState::M => {
                if b == b'M' {
                    self.msp_state = MspState::Dir;
                    true
                } else {
                    self.msp_state = MspState::Idle;
                    false
                }
            }
            MspState::Dir => {
                if b == b'<' {
                    self.msp_state = MspState::Size;
                    self.msp_seen = true;
                    true
                } else {
                    self.msp_state = MspState::Idle;
                    false
                }
            }
            MspState::Size => {
                self.msp_size = b as usize;
                self.msp_index = 0;
                self.msp_crc = b;
                self.msp_state = if self.msp_size <= 64 {
                    MspState::Cmd
                } else {
                    MspState::Idle
                };
                true
            }
            MspState::Cmd => {
                self.msp_cmd = b;
                self.msp_crc ^= b;
                self.msp_state = if self.msp_size == 0 {
                    MspState::Checksum
                } else {
                    MspState::Payload
                };
                true
            }
            MspState::Payload => {
                self.msp_payload[self.msp_index] = b;
                self.msp_index += 1;
                self.msp_crc ^= b;
                if self.msp_index == self.msp_size {
                    self.msp_state = MspState::Checksum
                }
                true
            }
            MspState::Checksum => {
                self.msp_state = MspState::Idle;
                if b == self.msp_crc {
                    self.handle_msp(backend, send).await;
                }
                true
            }
        }
    }
    fn msp_reply<F: FnMut(&[u8])>(cmd: u8, payload: &[u8], send: &mut F) {
        let n = payload.len().min(64);
        let mut f = [0u8; 72];
        f[0] = b'$';
        f[1] = b'M';
        f[2] = b'>';
        f[3] = n as u8;
        f[4] = cmd;
        f[5..5 + n].copy_from_slice(&payload[..n]);
        let mut c = f[3] ^ cmd;
        for &x in &payload[..n] {
            c ^= x;
        }
        f[5 + n] = c;
        send(&f[..6 + n]);
    }
    fn msp_error<F: FnMut(&[u8])>(cmd: u8, send: &mut F) {
        send(&[b'$', b'M', b'!', 0, cmd, cmd]);
    }
    async fn handle_msp<B: Esc4WayBackend, F: FnMut(&[u8])>(&mut self, b: &mut B, send: &mut F) {
        match self.msp_cmd {
            1 => Self::msp_reply(1, &[0, 1, 44], send),
            2 => Self::msp_reply(2, b"BTFL", send),
            3 => Self::msp_reply(3, &[4, 3, 0], send),
            4 => {
                let id = b.board_id();
                let mut p = [0; 9];
                p[..4].copy_from_slice(&id);
                Self::msp_reply(4, &p, send)
            }
            5 => Self::msp_reply(5, b"Dec 31 202618:00:005a9bafc", send),
            10 => Self::msp_reply(10, b"RustPilot", send),
            36 => Self::msp_reply(36, &[0, 0, 0, 0], send),
            42 => Self::msp_reply(42, &[3, 0], send),
            90 => Self::msp_reply(90, &[1, 1, 0, 7, 0, 0, 0, 0], send),
            100 => Self::msp_reply(100, &[231, 3, 42, 0, 0, 0, 0], send),
            101 => Self::msp_reply(101, &[0xfa, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], send),
            104 => {
                let m = b.motor_pwm_us();
                let mut p = [0u8; 16];
                for i in 0..4 {
                    p[i * 2..i * 2 + 2].copy_from_slice(&m[i].to_le_bytes());
                }
                Self::msp_reply(104, &p, send)
            }
            105 => {
                let r = b.rc_channels_us();
                let mut p = [0u8; 32];
                for i in 0..16 {
                    p[i * 2..i * 2 + 2].copy_from_slice(&r[i].to_le_bytes());
                }
                Self::msp_reply(105, &p, send)
            }
            110 => {
                let mut p = [0u8; 7];
                p[0] = b.battery_voltage_dv().min(255) as u8;
                Self::msp_reply(110, &p, send)
            }
            114 => Self::msp_reply(114, &[0; 22], send),
            116 => Self::msp_reply(116, b"ARM;", send),
            119 => Self::msp_reply(119, &[0], send),
            130 => {
                let mut p = [0; 10];
                p[0] = b.battery_voltage_dv().min(255) as u8;
                Self::msp_reply(130, &p, send)
            }
            131 => Self::msp_reply(131, &[0x2e, 0x04, 0xd0, 0x07, 0xe8, 0x03, 4, 14, 0], send),
            150 => Self::msp_reply(
                150,
                &[0xfa, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                send,
            ),
            160 => {
                let id = b.uid_bytes();
                Self::msp_reply(160, &id, send)
            }
            214 => Self::msp_reply(214, &[], send),
            245 => {
                if b.can_enter_passthrough() && b.enter_passthrough().await {
                    self.state = SessionState::Passthrough;
                    self.high_since_us = b.now_us();
                    self.connected = [false; 4];
                    Self::msp_reply(245, &[4], send)
                } else {
                    Self::msp_reply(245, &[0], send)
                }
            }
            _ => Self::msp_error(self.msp_cmd, send),
        }
    }
}
