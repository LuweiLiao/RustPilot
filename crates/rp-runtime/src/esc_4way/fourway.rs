//! BLHeli 4-Way frame parser and command execution.

use super::{
    crc16_xmodem, BlHeli4WaySession, Esc4WayBackend, BR_ERROR_VERIFY, BR_SUCCESS, MAX_BL_CHUNK,
};

pub(super) const CMD_REMOTE_ESCAPE: u8 = 0x2e;
pub(super) const CMD_LOCAL_ESCAPE: u8 = 0x2f;
pub(super) const CMD_INTERFACE_TEST_ALIVE: u8 = 0x30;
pub(super) const CMD_PROTOCOL_GET_VERSION: u8 = 0x31;
pub(super) const CMD_INTERFACE_GET_NAME: u8 = 0x32;
pub(super) const CMD_INTERFACE_GET_VERSION: u8 = 0x33;
pub(super) const CMD_INTERFACE_EXIT: u8 = 0x34;
pub(super) const CMD_DEVICE_RESET: u8 = 0x35;
pub(super) const CMD_DEVICE_INIT_FLASH: u8 = 0x37;
pub(super) const CMD_DEVICE_PAGE_ERASE: u8 = 0x39;
pub(super) const CMD_DEVICE_READ: u8 = 0x3a;
pub(super) const CMD_DEVICE_WRITE: u8 = 0x3b;
pub(super) const CMD_INTERFACE_SET_MODE: u8 = 0x3f;
pub(super) const CMD_DEVICE_VERIFY: u8 = 0x40;
pub(super) const SERIAL_4WAY_PROTOCOL_VER: u8 = 107;
pub(super) const SERIAL_4WAY_VERSION_HI: u8 = 200;
pub(super) const SERIAL_4WAY_VERSION_LO: u8 = 6;
pub(super) const ACK_OK: u8 = 0x00;
pub(super) const ACK_I_INVALID_CMD: u8 = 0x02;
pub(super) const ACK_I_INVALID_CRC: u8 = 0x03;
pub(super) const ACK_I_VERIFY_ERROR: u8 = 0x04;
pub(super) const ACK_I_INVALID_CHANNEL: u8 = 0x08;
pub(super) const ACK_D_GENERAL_ERROR: u8 = 0x0f;
pub(super) const IM_SIL_BLB: u8 = 1;
pub(super) const IM_ATM_BLB: u8 = 2;
pub(super) const IM_ARM_BLB: u8 = 4;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(super) enum FourWayState {
    Idle,
    Cmd,
    AddrHi,
    AddrLo,
    ParamLen,
    Param,
    CrcHi,
    CrcLo,
}

impl<const N: usize> BlHeli4WaySession<N> {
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
    pub(super) async fn process_fourway_byte<B: Esc4WayBackend, F: FnMut(&[u8])>(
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
