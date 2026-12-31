//! Sans-I/O MSP v1 and BLHeli 4-Way protocol state machine.
#![allow(async_fn_in_trait)]

pub const MAX_BL_CHUNK: usize = 256;
pub const BR_SUCCESS: u8 = 0x30;
pub const BR_ERROR_VERIFY: u8 = 0xC0;

const CMD_REMOTE_ESCAPE: u8 = 0x2e;
const CMD_LOCAL_ESCAPE: u8 = 0x2f;
const CMD_INTERFACE_TEST_ALIVE: u8 = 0x30;
const CMD_PROTOCOL_GET_VERSION: u8 = 0x31;
const CMD_INTERFACE_GET_NAME: u8 = 0x32;
const CMD_INTERFACE_GET_VERSION: u8 = 0x33;
const CMD_INTERFACE_EXIT: u8 = 0x34;
const CMD_DEVICE_RESET: u8 = 0x35;
const CMD_DEVICE_INIT_FLASH: u8 = 0x37;
const CMD_DEVICE_PAGE_ERASE: u8 = 0x39;
const CMD_DEVICE_READ: u8 = 0x3a;
const CMD_DEVICE_WRITE: u8 = 0x3b;
const CMD_INTERFACE_SET_MODE: u8 = 0x3f;
const CMD_DEVICE_VERIFY: u8 = 0x40;
const SERIAL_4WAY_PROTOCOL_VER: u8 = 107;
const SERIAL_4WAY_VERSION_HI: u8 = 200;
const SERIAL_4WAY_VERSION_LO: u8 = 6;
const ACK_OK: u8 = 0x00;
const ACK_I_INVALID_CMD: u8 = 0x02;
const ACK_I_INVALID_CRC: u8 = 0x03;
const ACK_I_VERIFY_ERROR: u8 = 0x04;
const ACK_I_INVALID_CHANNEL: u8 = 0x08;
const ACK_D_GENERAL_ERROR: u8 = 0x0f;
const IM_SIL_BLB: u8 = 1;
const IM_ATM_BLB: u8 = 2;
const IM_ARM_BLB: u8 = 4;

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

pub trait Esc4WayBackend {
    fn now_us(&self) -> u64;
    fn uid_bytes(&self) -> [u8; 12];
    fn board_id(&self) -> [u8; 4];
    fn motor_pwm_us(&self) -> [u16; 4];
    fn rc_channels_us(&self) -> [u16; 16];
    fn battery_voltage_dv(&self) -> u16;
    fn armed(&self) -> bool;
    fn can_enter_passthrough(&self) -> bool;
    async fn delay_ms(&mut self, ms: u32);
    async fn enter_passthrough(&mut self) -> bool;
    async fn exit_passthrough(&mut self);
    async fn bl_connect(&mut self, chan: u8) -> Option<[u8; 4]>;
    async fn bl_keep_alive(&mut self, chan: u8) -> bool;
    async fn bl_read_flash(&mut self, chan: u8, addr: u16, dst: &mut [u8]) -> bool;
    async fn bl_write_flash(&mut self, chan: u8, addr: u16, data: &[u8]) -> bool;
    async fn bl_verify_flash(&mut self, chan: u8, addr: u16, data: &[u8]) -> u8;
    async fn bl_erase_page(&mut self, chan: u8, page: u8) -> bool;
    async fn bl_exit_bootloader(&mut self, chan: u8);
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SessionState {
    Idle,
    Passthrough,
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum MspState {
    Idle,
    M,
    Dir,
    Size,
    Cmd,
    Payload,
    Checksum,
}
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum FourWayState {
    Idle,
    Cmd,
    AddrHi,
    AddrLo,
    ParamLen,
    Param,
    CrcHi,
    CrcLo,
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

    async fn process_msp_byte<B: Esc4WayBackend, F: FnMut(&[u8])>(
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

    fn fourway_reply<F: FnMut(&[u8])>(&self, param: &[u8], ack: u8, send: &mut F) {
        let n = param.len().clamp(1, MAX_BL_CHUNK);
        let mut f = [0u8; 5 + MAX_BL_CHUNK + 3];
        f[0] = CMD_REMOTE_ESCAPE;
        f[1] = self.fw_cmd;
        f[2] = (self.fw_addr >> 8) as u8;
        f[3] = self.fw_addr as u8;
        f[4] = if n == 256 { 0 } else { n as u8 };
        f[5..5 + n].copy_from_slice(&param[..n]);
        f[5 + n] = ack;
        let c = crc16_xmodem(&f[..6 + n]);
        f[6 + n] = (c >> 8) as u8;
        f[7 + n] = c as u8;
        send(&f[..8 + n]);
    }
    async fn process_fourway_byte<B: Esc4WayBackend, F: FnMut(&[u8])>(
        &mut self,
        b: u8,
        backend: &mut B,
        send: &mut F,
    ) {
        match self.fw_state {
            FourWayState::Idle => {
                if b == CMD_LOCAL_ESCAPE {
                    self.fw_crc_buf[0] = b;
                    self.fw_state = FourWayState::Cmd
                }
            }
            FourWayState::Cmd => {
                self.fw_cmd = b;
                self.fw_crc_buf[1] = b;
                self.fw_state = FourWayState::AddrHi
            }
            FourWayState::AddrHi => {
                self.fw_addr = (b as u16) << 8;
                self.fw_crc_buf[2] = b;
                self.fw_state = FourWayState::AddrLo
            }
            FourWayState::AddrLo => {
                self.fw_addr |= b as u16;
                self.fw_crc_buf[3] = b;
                self.fw_state = FourWayState::ParamLen
            }
            FourWayState::ParamLen => {
                self.fw_len = if b == 0 { 256 } else { b as usize };
                self.fw_index = 0;
                self.fw_crc_buf[4] = b;
                self.fw_state = if self.fw_len == 0 {
                    FourWayState::CrcHi
                } else if self.fw_len <= MAX_BL_CHUNK {
                    FourWayState::Param
                } else {
                    FourWayState::Idle
                }
            }
            FourWayState::Param => {
                self.fw_buf[self.fw_index] = b;
                self.fw_crc_buf[5 + self.fw_index] = b;
                self.fw_index += 1;
                if self.fw_index == self.fw_len {
                    self.fw_state = FourWayState::CrcHi
                }
            }
            FourWayState::CrcHi => {
                self.fw_crc_rx = (b as u16) << 8;
                self.fw_state = FourWayState::CrcLo
            }
            FourWayState::CrcLo => {
                self.fw_crc_rx |= b as u16;
                self.fw_state = FourWayState::Idle;
                if crc16_xmodem(&self.fw_crc_buf[..5 + self.fw_len]) != self.fw_crc_rx {
                    self.fourway_reply(&[0], ACK_I_INVALID_CRC, send)
                } else {
                    self.handle_fourway(backend, send).await
                }
            }
        }
    }
    async fn handle_fourway<B: Esc4WayBackend, F: FnMut(&[u8])>(
        &mut self,
        b: &mut B,
        send: &mut F,
    ) {
        match self.fw_cmd {
            CMD_INTERFACE_TEST_ALIVE => {
                let ack = if self.selected < 4 && self.connected[self.selected as usize] {
                    if b.bl_keep_alive(self.selected).await {
                        ACK_OK
                    } else {
                        self.connected[self.selected as usize] = false;
                        ACK_D_GENERAL_ERROR
                    }
                } else {
                    ACK_OK
                };
                self.fourway_reply(&[0], ack, send)
            }
            CMD_PROTOCOL_GET_VERSION => {
                self.fourway_reply(&[SERIAL_4WAY_PROTOCOL_VER], ACK_OK, send)
            }
            CMD_INTERFACE_GET_NAME => self.fourway_reply(b"m4wFCIntf", ACK_OK, send),
            CMD_INTERFACE_GET_VERSION => self.fourway_reply(
                &[SERIAL_4WAY_VERSION_HI, SERIAL_4WAY_VERSION_LO],
                ACK_OK,
                send,
            ),
            CMD_INTERFACE_EXIT => {
                self.fourway_reply(&[0], ACK_OK, send);
                b.exit_passthrough().await;
                self.reset()
            }
            CMD_DEVICE_RESET => {
                let ch = self.fw_buf[0];
                if ch >= 4 {
                    self.fourway_reply(&[ch], ACK_I_INVALID_CHANNEL, send)
                } else {
                    self.selected = ch;
                    b.bl_exit_bootloader(ch).await;
                    self.connected[ch as usize] = false;
                    self.fourway_reply(&[ch], ACK_OK, send)
                }
            }
            CMD_DEVICE_INIT_FLASH => {
                let ch = self.fw_buf[0];
                if ch >= 4 {
                    self.fourway_reply(&[ch], ACK_I_INVALID_CHANNEL, send);
                    return;
                }
                self.selected = ch;
                self.connected[ch as usize] = false;
                let elapsed = b.now_us().saturating_sub(self.high_since_us) / 1000;
                if elapsed < 620 {
                    b.delay_ms((620 - elapsed) as u32).await
                }
                let mut info = None;
                for attempt in 0..16 {
                    if attempt > 0 {
                        b.delay_ms(150).await;
                    }
                    let connected_now = b.bl_connect(ch).await;
                    if connected_now.is_some() {
                        info = connected_now;
                        break;
                    }
                }
                if let Some(x) = info {
                    let dev = u16::from_le_bytes([x[0], x[1]]);
                    let mode = match dev {
                        0x9307 | 0x930a | 0x930f | 0x940b => IM_ATM_BLB,
                        0xf310 | 0xf330 | 0xf410 | 0xf390 | 0xf850 | 0xe8b1 | 0xe8b2 => IM_SIL_BLB,
                        _ => IM_ARM_BLB,
                    };
                    self.interface_mode[ch as usize] = mode;
                    self.connected[ch as usize] = true;
                    self.fourway_reply(&[x[0], x[1], x[2], mode], ACK_OK, send)
                } else {
                    self.fourway_reply(&[ch], ACK_D_GENERAL_ERROR, send)
                }
            }
            CMD_INTERFACE_SET_MODE => {
                let mode = self.fw_buf[0];
                self.interface_mode[self.selected as usize] = mode;
                self.fourway_reply(&[mode], ACK_OK, send)
            }
            CMD_DEVICE_READ => {
                let ch = self.selected;
                if ch >= 4 || !self.connected[ch as usize] {
                    self.fourway_reply(&[0], ACK_D_GENERAL_ERROR, send);
                    return;
                }
                let n = if self.fw_buf[0] == 0 {
                    MAX_BL_CHUNK
                } else {
                    (self.fw_buf[0] as usize).min(MAX_BL_CHUNK)
                };
                let mut d = [0; MAX_BL_CHUNK];
                if b.bl_read_flash(ch, self.fw_addr, &mut d[..n]).await {
                    self.fourway_reply(&d[..n], ACK_OK, send)
                } else {
                    self.fourway_reply(&[0], ACK_D_GENERAL_ERROR, send)
                }
            }
            CMD_DEVICE_PAGE_ERASE => {
                let page = self.fw_buf[0];
                let ch = self.selected;
                if ch >= 4 || !self.connected[ch as usize] {
                    self.fourway_reply(&[page], ACK_D_GENERAL_ERROR, send)
                } else {
                    let ok = b.bl_erase_page(ch, page).await;
                    self.fourway_reply(&[page], if ok { ACK_OK } else { ACK_D_GENERAL_ERROR }, send)
                }
            }
            CMD_DEVICE_WRITE => {
                let ch = self.selected;
                let n = self.fw_len.min(MAX_BL_CHUNK);
                if ch >= 4 || !self.connected[ch as usize] {
                    self.fourway_reply(&[0], ACK_D_GENERAL_ERROR, send)
                } else {
                    let ok = b.bl_write_flash(ch, self.fw_addr, &self.fw_buf[..n]).await;
                    self.fourway_reply(&[0], if ok { ACK_OK } else { ACK_D_GENERAL_ERROR }, send)
                }
            }
            CMD_DEVICE_VERIFY => {
                let ch = self.selected;
                let n = self.fw_len.min(MAX_BL_CHUNK);
                if ch >= 4 || !self.connected[ch as usize] {
                    self.fourway_reply(&[0], ACK_D_GENERAL_ERROR, send)
                } else {
                    let ack = match b.bl_verify_flash(ch, self.fw_addr, &self.fw_buf[..n]).await {
                        BR_SUCCESS => ACK_OK,
                        BR_ERROR_VERIFY => ACK_I_VERIFY_ERROR,
                        _ => ACK_D_GENERAL_ERROR,
                    };
                    self.fourway_reply(&[0], ack, send)
                }
            }
            _ => self.fourway_reply(&[0], ACK_I_INVALID_CMD, send),
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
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
}
