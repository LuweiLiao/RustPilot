//! Sans-I/O MSP v1 and BLHeli 4-Way protocol state machine: session facade and byte routing.
#![allow(async_fn_in_trait)]

mod backend;
mod fourway;
mod msp;
#[cfg(test)]
mod tests;

pub use backend::Esc4WayBackend;
use fourway::{FourWayState, IM_ARM_BLB};
use msp::MspState;

pub const MAX_BL_CHUNK: usize = 256;
pub const BR_SUCCESS: u8 = 0x30;
pub const BR_ERROR_VERIFY: u8 = 0xC0;

pub fn crc16_xmodem(data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &byte in data {
        crc ^= (byte as u16) << 8;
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

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SessionState {
    Idle,
    Passthrough,
}

#[derive(Copy, Clone, Debug)]
pub struct BlHeli4WaySession<const N: usize = 4> {
    pub state: SessionState,
    msp_state: MspState,
    msp_size: usize,
    msp_index: usize,
    msp_cmd: u8,
    msp_crc: u8,
    msp_payload: [u8; 64],
    fw_state: FourWayState,
    fw_cmd: u8,
    fw_addr: u16,
    fw_len: usize,
    fw_index: usize,
    fw_crc_rx: u16,
    fw_buf: [u8; MAX_BL_CHUNK],
    fw_crc_buf: [u8; 5 + MAX_BL_CHUNK],
    last_activity_us: u64,
    msp_seen: bool,
    high_since_us: u64,
    pub selected: u8,
    pub motors: [u8; N],
    connected: [bool; 4],
    interface_mode: [u8; 4],
}
impl<const N: usize> Default for BlHeli4WaySession<N> {
    fn default() -> Self {
        Self::new()
    }
}
impl<const N: usize> BlHeli4WaySession<N> {
    pub const fn new() -> Self {
        Self {
            state: SessionState::Idle,
            msp_state: MspState::Idle,
            msp_size: 0,
            msp_index: 0,
            msp_cmd: 0,
            msp_crc: 0,
            msp_payload: [0; 64],
            fw_state: FourWayState::Idle,
            fw_cmd: 0,
            fw_addr: 0,
            fw_len: 0,
            fw_index: 0,
            fw_crc_rx: 0,
            fw_buf: [0; MAX_BL_CHUNK],
            fw_crc_buf: [0; 5 + MAX_BL_CHUNK],
            last_activity_us: 0,
            msp_seen: false,
            high_since_us: 0,
            selected: 0,
            motors: [0; N],
            connected: [false; 4],
            interface_mode: [IM_ARM_BLB; 4],
        }
    }
    pub fn reset(&mut self) {
        self.state = SessionState::Idle;
        self.msp_state = MspState::Idle;
        self.fw_state = FourWayState::Idle;
        self.msp_seen = false;
        self.selected = 0;
        self.connected = [false; 4];
    }
    pub fn is_fourway_active(&self) -> bool {
        self.state == SessionState::Passthrough
    }
    pub fn is_muting_mavlink(&self, now_us: u64) -> bool {
        self.is_fourway_active()
            || (self.msp_seen && now_us.saturating_sub(self.last_activity_us) < 8_000_000)
    }
    pub async fn abort_if_active<B: Esc4WayBackend>(&mut self, backend: &mut B) {
        if self.is_fourway_active() {
            backend.exit_passthrough().await;
        }
        self.reset();
    }

    pub async fn feed_byte<B: Esc4WayBackend, F: FnMut(&[u8])>(
        &mut self,
        b: u8,
        backend: &mut B,
        mut send_reply: F,
    ) -> bool {
        self.last_activity_us = backend.now_us();
        if self.is_fourway_active() && self.fw_state == FourWayState::Idle && b == b'$' {
            self.state = SessionState::Idle;
            self.msp_state = MspState::Idle;
        }
        if self.is_fourway_active() {
            self.process_fourway_byte(b, backend, &mut send_reply).await;
            return true;
        }
        self.process_msp_byte(b, backend, &mut send_reply).await
    }
}
