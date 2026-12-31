//! CUAV X7+ 标准 MSP + BLHeli 4-Way Passthrough 透传服务（兼容 BLHeliSuite32 / AM32 / ESC Configurator）。
//!
//! 复用 [`crate::am32_esc`] 已在真机验证通过的 19200 bps 单线半双工 Bootloader 引擎，
//! 在 USB CDC 主口上自动识别 MSP v1 (`$M<`) 与 4-Way (`0x2F` → `0x2E`) 协议：
//! - 收到 `$M<` 时自动静默 MAVLink 遥测并响应 Betaflight/Cleanflight MSP 查询；
//! - 收到 `MSP_SET_4WAY_IF (245)` 时在未解锁/安全开关解除前提下暂停 P1 DShot 输出、
//!   拉高 M1–M4 信号线引导 4 颗电调进入 Bootloader，并切入 4-Way 二进制透传；
//! - 收到 `cmd_InterfaceExit (0x34)` 或 USB 断开时安全重启电调、无损恢复 `TIM5` DShot600 与 MAVLink。

#![cfg(not(feature = "renode-sim"))]

use embassy_time::{Instant, Timer};

use rp_hal_stm32::am32_onewire::{
    bl_connect, bl_erase_page, bl_exit_bootloader, bl_keep_alive, bl_read_flash_slice,
    bl_verify_flash_slice, bl_write_flash_slice, calibrate_bit_cycles, pin_mode_output,
    restore_all_pins, save_all_pins, SavedPinConfig, BR_ERROR_VERIFY, BR_SUCCESS, MAX_BL_CHUNK,
    MOTOR_PINS,
};

/// 4-Way 透传支持的主电机数量（CUAV X7+ TIM5 M1..M4）。
const NUM_MOTORS: u8 = 4;

// --- MSP v1 命令编号 ---
const MSP_API_VERSION: u8 = 1;
const MSP_FC_VARIANT: u8 = 2;
const MSP_FC_VERSION: u8 = 3;
const MSP_BOARD_INFO: u8 = 4;
const MSP_BUILD_INFO: u8 = 5;
const MSP_NAME: u8 = 10;
const MSP_FEATURE_CONFIG: u8 = 36;
const MSP_MIXER_CONFIG: u8 = 42;
const MSP_ADVANCED_CONFIG: u8 = 90;
const MSP_IDENT: u8 = 100;
const MSP_STATUS: u8 = 101;
const MSP_MOTOR: u8 = 104;
const MSP_RC: u8 = 105;
const MSP_ANALOG: u8 = 110;
const MSP_MISC: u8 = 114;
const MSP_BOXNAMES: u8 = 116;
const MSP_BOXIDS: u8 = 119;
const MSP_BATTERY_STATE: u8 = 130;
const MSP_MOTOR_CONFIG: u8 = 131;
const MSP_STATUS_EX: u8 = 150;
const MSP_UID: u8 = 160;
const MSP_SET_MOTOR: u8 = 214;
const MSP_SET_4WAY_IF: u8 = 245;

// --- BLHeli 4-Way 协议常量（严格对齐 Betaflight `serial_4way.c` & ArduPilot `blheli_4way_protocol.h`）---
const CMD_REMOTE_ESCAPE: u8 = 0x2E; // '.' (FC -> PC)
const CMD_LOCAL_ESCAPE: u8 = 0x2F; // '/' (PC -> FC)

const CMD_INTERFACE_TEST_ALIVE: u8 = 0x30;
const CMD_PROTOCOL_GET_VERSION: u8 = 0x31;
const CMD_INTERFACE_GET_NAME: u8 = 0x32;
const CMD_INTERFACE_GET_VERSION: u8 = 0x33;
const CMD_INTERFACE_EXIT: u8 = 0x34;
const CMD_DEVICE_RESET: u8 = 0x35;
const CMD_DEVICE_INIT_FLASH: u8 = 0x37;
const CMD_DEVICE_PAGE_ERASE: u8 = 0x39;
const CMD_DEVICE_READ: u8 = 0x3A;
const CMD_DEVICE_WRITE: u8 = 0x3B;
const CMD_INTERFACE_SET_MODE: u8 = 0x3F;
const CMD_DEVICE_VERIFY: u8 = 0x40;

const SERIAL_4WAY_PROTOCOL_VER: u8 = 107;
const SERIAL_4WAY_VERSION_HI: u8 = 200; // v20.0.0.6 -> 20006 / 100 = 200
const SERIAL_4WAY_VERSION_LO: u8 = 6;

const ACK_OK: u8 = 0x00;
const ACK_I_INVALID_CMD: u8 = 0x02;
const ACK_I_INVALID_CRC: u8 = 0x03;
const ACK_I_VERIFY_ERROR: u8 = 0x04;
const ACK_I_INVALID_CHANNEL: u8 = 0x08;
const ACK_D_GENERAL_ERROR: u8 = 0x0F;

const IM_SIL_BLB: u8 = 1;
const IM_ATM_BLB: u8 = 2;
const IM_ARM_BLB: u8 = 4;

/// 4-Way 串口帧 CRC-16/XMODEM（多项式 `0x1021`，初值 `0x0000`，大端发送）。
pub fn crc16_xmodem(data: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

#[derive(Copy, Clone, PartialEq, Eq)]
enum MspParseState {
    Idle,
    HeaderM,
    HeaderDir,
    Size,
    Cmd,
    Payload,
    Checksum,
}

#[derive(Copy, Clone, PartialEq, Eq)]
enum FourWayParseState {
    Idle,
    Cmd,
    AddrHi,
    AddrLo,
    ParamLen,
    Param,
    CrcHi,
    CrcLo,
}

/// 挂在 USB CDC0 上的 MSP + BLHeli 4-Way Passthrough 会话状态机。
pub struct BlHeli4WaySession {
    msp_mode_seen: bool,
    fourway_active: bool,
    p1_paused: bool,
    saved_pins: [SavedPinConfig; 4],
    bit_cycles: u32,
    high_since_us: u64,
    last_activity_us: u64,

    // 当前选中电调通道与连接状态
    chan: u8,
    connected: [bool; 4],
    interface_mode: [u8; 4],

    // MSP v1 解析器
    msp_state: MspParseState,
    msp_len: usize,
    msp_idx: usize,
    msp_cmd: u8,
    msp_crc: u8,
    msp_buf: [u8; 64],

    // 4-Way 二进制帧解析器
    fw_state: FourWayParseState,
    fw_cmd: u8,
    fw_addr: u16,
    fw_param_len: usize,
    fw_idx: usize,
    fw_crc_rx: u16,
    fw_buf: [u8; MAX_BL_CHUNK],
    fw_crc_buf: [u8; 5 + MAX_BL_CHUNK],
}

impl BlHeli4WaySession {
    pub const fn new() -> Self {
        Self {
            msp_mode_seen: false,
            fourway_active: false,
            p1_paused: false,
            saved_pins: [SavedPinConfig::ZERO; 4],
            bit_cycles: 25_000,
            high_since_us: 0,
            last_activity_us: 0,
            chan: 0,
            connected: [false; 4],
            interface_mode: [IM_ARM_BLB; 4],
            msp_state: MspParseState::Idle,
            msp_len: 0,
            msp_idx: 0,
            msp_cmd: 0,
            msp_crc: 0,
            msp_buf: [0u8; 64],
            fw_state: FourWayParseState::Idle,
            fw_cmd: 0,
            fw_addr: 0,
            fw_param_len: 0,
            fw_idx: 0,
            fw_crc_rx: 0,
            fw_buf: [0u8; MAX_BL_CHUNK],
            fw_crc_buf: [0u8; 5 + MAX_BL_CHUNK],
        }
    }

    #[inline]
    pub fn is_muting_mavlink(&self) -> bool {
        if self.fourway_active {
            return true;
        }
        if self.msp_mode_seen {
            let now = Instant::now().as_micros();
            // MSP 握手阶段静默 MAVLink 最多 8 秒；若未进入 4-Way 则自动恢复 MAVLink
            if now.saturating_sub(self.last_activity_us) < 8_000_000 {
                return true;
            }
        }
        false
    }

    #[inline]
    pub fn is_fourway_active(&self) -> bool {
        self.fourway_active
    }

    /// 供 USB 断开或异常退出时强制清理，无损恢复 `TIM5` DShot600 输出与 P1。
    pub async fn abort_if_active(&mut self) {
        if self.p1_paused || self.fourway_active {
            self.exit_hardware_passthrough().await;
        }
        self.msp_mode_seen = false;
        self.fourway_active = false;
        self.msp_state = MspParseState::Idle;
        self.fw_state = FourWayParseState::Idle;
    }

    /// 向会话喂入来自 USB CDC0 的单字节；返回 `true` 表示该字节已被 MSP/4-Way 消费，不应再送给 MAVLink 解析器。
    pub async fn feed_byte<F>(&mut self, b: u8, mut send_reply: F) -> bool
    where
        F: FnMut(&[u8]),
    {
        if self.fourway_active {
            // 若上位机异常断开后直接重新发起 MSP (`$M<`) 握手，在帧边界自动切回 MSP 解析避免锁死
            if self.fw_state == FourWayParseState::Idle && b == b'$' {
                self.fourway_active = false;
                self.msp_state = MspParseState::Idle;
                return self.process_msp_byte(b, &mut send_reply).await || self.msp_mode_seen;
            }
            self.process_fourway_byte(b, &mut send_reply).await;
            return true;
        }

        // 若尚未进入 4-Way，检测 MSP v1 前导 `$M<`；如果正在解析 MSP 帧则持续消费
        let consumed = self.process_msp_byte(b, &mut send_reply).await;
        if !consumed && self.msp_state == MspParseState::Idle {
            self.msp_mode_seen = false;
        }
        consumed
    }

    async fn enter_hardware_passthrough(&mut self) -> bool {
        if self.p1_paused {
            return true;
        }
        let snap = crate::rt_loop::read_snapshot();
        if snap.armed || snap.motor_test_active || rp_hal_stm32::safety_buzzer::is_safety_engaged() {
            return false;
        }

        crate::rt_loop::set_esc_passthrough_request(true);
        let mut acked = false;
        for _ in 0..40 {
            if crate::rt_loop::is_esc_passthrough_active() {
                acked = true;
                break;
            }
            Timer::after_millis(1).await;
        }
        if !acked {
            crate::rt_loop::set_esc_passthrough_request(false);
            return false;
        }

        let (_mhz, bit_cyc) = calibrate_bit_cycles().await;
        self.bit_cycles = bit_cyc;
        self.saved_pins = save_all_pins();
        for &mp in &MOTOR_PINS {
            pin_mode_output(mp, true);
        }
        self.high_since_us = Instant::now().as_micros();
        self.p1_paused = true;
        self.connected = [false; 4];
        self.interface_mode = [IM_ARM_BLB; 4];
        true
    }

    async fn exit_hardware_passthrough(&mut self) {
        if !self.p1_paused {
            return;
        }
        for &mp in MOTOR_PINS.iter() {
            // 无论连接状态如何都发送 CMD_RUN，清理可能已进入 bootloader 的电调。
            bl_exit_bootloader(mp, self.bit_cycles);
            Timer::after_millis(5).await;
            pin_mode_output(mp, false);
        }
        Timer::after_millis(200).await;
        restore_all_pins(&self.saved_pins);
        crate::rt_loop::set_esc_passthrough_request(false);
        self.p1_paused = false;
        self.connected = [false; 4];
    }

    fn send_msp_reply<F>(cmd: u8, payload: &[u8], send_reply: &mut F)
    where
        F: FnMut(&[u8]),
    {
        let mut frame = [0u8; 72];
        let len = payload.len().min(64);
        frame[0] = b'$';
        frame[1] = b'M';
        frame[2] = b'>';
        frame[3] = len as u8;
        frame[4] = cmd;
        let mut crc = (len as u8) ^ cmd;
        for (i, &v) in payload[..len].iter().enumerate() {
            frame[5 + i] = v;
            crc ^= v;
        }
        frame[5 + len] = crc;
        send_reply(&frame[..6 + len]);
    }

    fn send_msp_error<F>(cmd: u8, send_reply: &mut F)
    where
        F: FnMut(&[u8]),
    {
        let frame = [b'$', b'M', b'!', 0, cmd, cmd];
        send_reply(&frame);
    }

    async fn process_msp_byte<F>(&mut self, b: u8, send_reply: &mut F) -> bool
    where
        F: FnMut(&[u8]),
    {
        match self.msp_state {
            MspParseState::Idle => {
                if b == b'$' {
                    self.msp_state = MspParseState::HeaderM;
                    return true;
                }
                false
            }
            MspParseState::HeaderM => {
                if b == b'M' {
                    self.msp_state = MspParseState::HeaderDir;
                    return true;
                }
                self.msp_state = MspParseState::Idle;
                false
            }
            MspParseState::HeaderDir => {
                if b == b'<' {
                    self.msp_state = MspParseState::Size;
                    self.msp_mode_seen = true;
                    self.last_activity_us = Instant::now().as_micros();
                    return true;
                }
                self.msp_state = MspParseState::Idle;
                false
            }
            MspParseState::Size => {
                self.msp_len = b as usize;
                self.msp_idx = 0;
                self.msp_crc = b;
                if self.msp_len > self.msp_buf.len() {
                    self.msp_state = MspParseState::Idle;
                } else {
                    self.msp_state = MspParseState::Cmd;
                }
                true
            }
            MspParseState::Cmd => {
                self.msp_cmd = b;
                self.msp_crc ^= b;
                self.msp_state = if self.msp_len == 0 {
                    MspParseState::Checksum
                } else {
                    MspParseState::Payload
                };
                true
            }
            MspParseState::Payload => {
                self.msp_buf[self.msp_idx] = b;
                self.msp_idx += 1;
                self.msp_crc ^= b;
                if self.msp_idx >= self.msp_len {
                    self.msp_state = MspParseState::Checksum;
                }
                true
            }
            MspParseState::Checksum => {
                self.msp_state = MspParseState::Idle;
                if b == self.msp_crc {
                    self.last_activity_us = Instant::now().as_micros();
                    self.handle_msp_command(send_reply).await;
                }
                true
            }
        }
    }

    async fn handle_msp_command<F>(&mut self, send_reply: &mut F)
    where
        F: FnMut(&[u8]),
    {
        match self.msp_cmd {
            MSP_API_VERSION => {
                // MSP protocol 0, API v1.44
                Self::send_msp_reply(MSP_API_VERSION, &[0, 1, 44], send_reply);
            }
            MSP_FC_VARIANT => {
                Self::send_msp_reply(MSP_FC_VARIANT, b"BTFL", send_reply);
            }
            MSP_FC_VERSION => {
                Self::send_msp_reply(MSP_FC_VERSION, &[4, 3, 0], send_reply);
            }
            MSP_BOARD_INFO => {
                let info = [b'X', b'7', b'P', b'L', 0, 0, 0, 0, 0];
                Self::send_msp_reply(MSP_BOARD_INFO, &info, send_reply);
            }
            MSP_BUILD_INFO => {
                // 标准 Betaflight 26 字节格式: 11B date + 8B time + 7B git rev
                Self::send_msp_reply(MSP_BUILD_INFO, b"Dec 31 202618:00:005a9bafc", send_reply);
            }
            MSP_NAME => {
                Self::send_msp_reply(MSP_NAME, b"RustPilot", send_reply);
            }
            MSP_FEATURE_CONFIG => {
                Self::send_msp_reply(MSP_FEATURE_CONFIG, &[0, 0, 0, 0], send_reply);
            }
            MSP_MIXER_CONFIG => {
                // mixer=3 (QUADX), yaw_motors_reversed=0
                Self::send_msp_reply(MSP_MIXER_CONFIG, &[3, 0], send_reply);
            }
            MSP_ADVANCED_CONFIG => {
                // gyro_sync_denom=1, pid_process_denom=1, unsynced=0, motorPwmProtocol=7 (DSHOT600)
                Self::send_msp_reply(MSP_ADVANCED_CONFIG, &[1, 1, 0, 7, 0, 0, 0, 0], send_reply);
            }
            MSP_IDENT => {
                // MultiWii v2.31, QuadX (3), MSP v42, capability 0
                Self::send_msp_reply(MSP_IDENT, &[231, 3, 42, 0, 0, 0, 0], send_reply);
            }
            MSP_STATUS => {
                // cycleTime=250us, i2cErr=0, sensors=0, flightModeFlags=0 (disarmed), profile=0
                let status: [u8; 11] = [0xFA, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0];
                Self::send_msp_reply(MSP_STATUS, &status, send_reply);
            }
            MSP_STATUS_EX => {
                let status_ex: [u8; 16] = [0xFA, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
                Self::send_msp_reply(MSP_STATUS_EX, &status_ex, send_reply);
            }
            MSP_MOTOR => {
                // 4 路电机未解锁 1000us (0x03E8)，其余 4 路为 0
                let motors: [u8; 16] = [
                    0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0, 0, 0, 0, 0, 0, 0, 0,
                ];
                Self::send_msp_reply(MSP_MOTOR, &motors, send_reply);
            }
            MSP_RC => {
                let rc: [u8; 16] = [
                    0xDC, 0x05, 0xDC, 0x05, 0xE8, 0x03, 0xDC, 0x05, 0xE8, 0x03, 0xE8, 0x03, 0xE8,
                    0x03, 0xE8, 0x03,
                ];
                Self::send_msp_reply(MSP_RC, &rc, send_reply);
            }
            MSP_ANALOG => {
                Self::send_msp_reply(MSP_ANALOG, &[0u8; 7], send_reply);
            }
            MSP_MISC => {
                Self::send_msp_reply(MSP_MISC, &[0u8; 22], send_reply);
            }
            MSP_BOXNAMES => {
                Self::send_msp_reply(MSP_BOXNAMES, b"ARM;", send_reply);
            }
            MSP_BOXIDS => {
                // permanent box ID 0 = BOXARM，供 BLHeliSuite32 核对未解锁状态
                Self::send_msp_reply(MSP_BOXIDS, &[0u8], send_reply);
            }
            MSP_BATTERY_STATE => {
                Self::send_msp_reply(MSP_BATTERY_STATE, &[0u8; 10], send_reply);
            }
            MSP_MOTOR_CONFIG => {
                // minthrottle=1070, maxthrottle=2000, mincommand=1000, motorCount=4, poles=14, dshotTelem=0
                let cfg: [u8; 9] = [0x2E, 0x04, 0xD0, 0x07, 0xE8, 0x03, NUM_MOTORS, 14, 0];
                Self::send_msp_reply(MSP_MOTOR_CONFIG, &cfg, send_reply);
            }
            MSP_SET_MOTOR => {
                Self::send_msp_reply(MSP_SET_MOTOR, &[], send_reply);
            }
            MSP_UID => {
                let mut uid = [0u8; 12];
                let uid_ptr = 0x1FF1_E800 as *const u32;
                let w0 = unsafe { core::ptr::read_volatile(uid_ptr) }.to_le_bytes();
                let w1 = unsafe { core::ptr::read_volatile(uid_ptr.add(1)) }.to_le_bytes();
                let w2 = unsafe { core::ptr::read_volatile(uid_ptr.add(2)) }.to_le_bytes();
                uid[0..4].copy_from_slice(&w0);
                uid[4..8].copy_from_slice(&w1);
                uid[8..12].copy_from_slice(&w2);
                Self::send_msp_reply(MSP_UID, &uid, send_reply);
            }
            MSP_SET_4WAY_IF => {
                if self.enter_hardware_passthrough().await {
                    self.fourway_active = true;
                    self.fw_state = FourWayParseState::Idle;
                    Self::send_msp_reply(MSP_SET_4WAY_IF, &[NUM_MOTORS], send_reply);
                } else {
                    Self::send_msp_reply(MSP_SET_4WAY_IF, &[0], send_reply);
                }
            }
            _ => {
                Self::send_msp_error(self.msp_cmd, send_reply);
            }
        }
    }

    fn send_fourway_reply<F>(&self, param: &[u8], ack: u8, send_reply: &mut F)
    where
        F: FnMut(&[u8]),
    {
        let mut frame = [0u8; 5 + MAX_BL_CHUNK + 3];
        let len = param.len().clamp(1, MAX_BL_CHUNK);
        frame[0] = CMD_REMOTE_ESCAPE;
        frame[1] = self.fw_cmd;
        frame[2] = (self.fw_addr >> 8) as u8;
        frame[3] = (self.fw_addr & 0xFF) as u8;
        frame[4] = if len == 256 { 0 } else { len as u8 };
        frame[5..5 + len].copy_from_slice(&param[..len]);
        frame[5 + len] = ack;
        let crc = crc16_xmodem(&frame[..6 + len]);
        frame[6 + len] = (crc >> 8) as u8;
        frame[7 + len] = (crc & 0xFF) as u8;
        send_reply(&frame[..8 + len]);
    }

    async fn process_fourway_byte<F>(&mut self, b: u8, send_reply: &mut F)
    where
        F: FnMut(&[u8]),
    {
        match self.fw_state {
            FourWayParseState::Idle => {
                if b == CMD_LOCAL_ESCAPE {
                    self.fw_crc_buf[0] = b;
                    self.fw_state = FourWayParseState::Cmd;
                }
            }
            FourWayParseState::Cmd => {
                self.fw_cmd = b;
                self.fw_crc_buf[1] = b;
                self.fw_state = FourWayParseState::AddrHi;
            }
            FourWayParseState::AddrHi => {
                self.fw_addr = (b as u16) << 8;
                self.fw_crc_buf[2] = b;
                self.fw_state = FourWayParseState::AddrLo;
            }
            FourWayParseState::AddrLo => {
                self.fw_addr |= b as u16;
                self.fw_crc_buf[3] = b;
                self.fw_state = FourWayParseState::ParamLen;
            }
            FourWayParseState::ParamLen => {
                self.fw_crc_buf[4] = b;
                self.fw_param_len = if b == 0 { 256 } else { b as usize };
                self.fw_idx = 0;
                self.fw_state = FourWayParseState::Param;
            }
            FourWayParseState::Param => {
                self.fw_buf[self.fw_idx] = b;
                self.fw_crc_buf[5 + self.fw_idx] = b;
                self.fw_idx += 1;
                if self.fw_idx >= self.fw_param_len {
                    self.fw_state = FourWayParseState::CrcHi;
                }
            }
            FourWayParseState::CrcHi => {
                self.fw_crc_rx = (b as u16) << 8;
                self.fw_state = FourWayParseState::CrcLo;
            }
            FourWayParseState::CrcLo => {
                self.fw_crc_rx |= b as u16;
                self.fw_state = FourWayParseState::Idle;
                self.last_activity_us = Instant::now().as_micros();

                let expected = crc16_xmodem(&self.fw_crc_buf[..5 + self.fw_param_len]);
                if expected != self.fw_crc_rx {
                    self.send_fourway_reply(&[0], ACK_I_INVALID_CRC, send_reply);
                    return;
                }
                self.handle_fourway_command(send_reply).await;
            }
        }
    }

    async fn handle_fourway_command<F>(&mut self, send_reply: &mut F)
    where
        F: FnMut(&[u8]),
    {
        match self.fw_cmd {
            CMD_INTERFACE_TEST_ALIVE => {
                let ch = self.chan as usize;
                let ack = if ch < 4 && self.connected[ch] {
                    if bl_keep_alive(MOTOR_PINS[ch], self.bit_cycles) {
                        ACK_OK
                    } else {
                        self.connected[ch] = false;
                        ACK_D_GENERAL_ERROR
                    }
                } else {
                    ACK_OK
                };
                self.send_fourway_reply(&[0], ack, send_reply);
            }
            CMD_PROTOCOL_GET_VERSION => {
                self.send_fourway_reply(&[SERIAL_4WAY_PROTOCOL_VER], ACK_OK, send_reply);
            }
            CMD_INTERFACE_GET_NAME => {
                self.send_fourway_reply(b"m4wFCIntf", ACK_OK, send_reply);
            }
            CMD_INTERFACE_GET_VERSION => {
                self.send_fourway_reply(
                    &[SERIAL_4WAY_VERSION_HI, SERIAL_4WAY_VERSION_LO],
                    ACK_OK,
                    send_reply,
                );
            }
            CMD_INTERFACE_EXIT => {
                self.send_fourway_reply(&[0], ACK_OK, send_reply);
                self.exit_hardware_passthrough().await;
                self.fourway_active = false;
                self.msp_mode_seen = false;
            }
            CMD_DEVICE_RESET => {
                let chan = self.fw_buf[0];
                if chan >= NUM_MOTORS {
                    self.send_fourway_reply(&[chan], ACK_I_INVALID_CHANNEL, send_reply);
                    return;
                }
                self.chan = chan;
                let idx = chan as usize;
                if self.connected[idx] {
                    bl_exit_bootloader(MOTOR_PINS[idx], self.bit_cycles);
                    self.connected[idx] = false;
                }
                self.send_fourway_reply(&[chan], ACK_OK, send_reply);
            }
            CMD_DEVICE_INIT_FLASH => {
                let chan = self.fw_buf[0];
                if chan >= NUM_MOTORS {
                    self.send_fourway_reply(&[chan], ACK_I_INVALID_CHANNEL, send_reply);
                    return;
                }
                self.chan = chan;
                let idx = chan as usize;
                self.connected[idx] = false;

                // 确保所有电调在首次拉高后至少经过 620 ms 完成 0.5 s 超时重启进入 Bootloader
                let elapsed_ms =
                    Instant::now().as_micros().saturating_sub(self.high_since_us) / 1_000;
                if elapsed_ms < 620 {
                    Timer::after_millis(620 - elapsed_ms).await;
                }

                let mp = MOTOR_PINS[idx];
                let mut boot_info: Option<[u8; 8]> = None;
                // 覆盖电调已武装 (0.5 s) 与未武装刚上电 (2.0 s) 两种超时重启窗口
                for attempt in 0..16u8 {
                    if attempt > 0 {
                        pin_mode_output(mp, true);
                        Timer::after_millis(150).await;
                    }
                    if let Ok(info) = bl_connect(mp, self.bit_cycles) {
                        boot_info = Some(info);
                        break;
                    }
                }

                if let Some(info) = boot_info {
                    // 严格对齐 AP_BLHeli / Betaflight 4-Way 返回的 4 字节设备标识：
                    // [dev_lo=BootInfo[5], dev_hi=BootInfo[4], rev=BootInfo[3], interface_mode]
                    let dev0 = info[5];
                    let dev1 = info[4];
                    let dev2 = info[3];
                    let devword = u16::from_le_bytes([dev0, dev1]);
                    let imode = match devword {
                        0x9307 | 0x930A | 0x930F | 0x940B => IM_ATM_BLB,
                        0xF310 | 0xF330 | 0xF410 | 0xF390 | 0xF850 | 0xE8B1 | 0xE8B2 => IM_SIL_BLB,
                        _ if dev0 == 0x06 && dev1 > 0x00 && dev1 < 0x90 => IM_ARM_BLB,
                        _ => IM_ARM_BLB,
                    };
                    self.interface_mode[idx] = imode;
                    self.connected[idx] = true;
                    pin_mode_output(mp, true);
                    self.send_fourway_reply(&[dev0, dev1, dev2, imode], ACK_OK, send_reply);
                } else {
                    pin_mode_output(mp, true);
                    self.send_fourway_reply(&[chan], ACK_D_GENERAL_ERROR, send_reply);
                }
            }
            CMD_INTERFACE_SET_MODE => {
                let mode = self.fw_buf[0];
                let idx = (self.chan as usize).min(3);
                self.interface_mode[idx] = mode;
                self.send_fourway_reply(&[mode], ACK_OK, send_reply);
            }
            CMD_DEVICE_READ => {
                let idx = self.chan as usize;
                if idx >= 4 || !self.connected[idx] {
                    self.send_fourway_reply(&[0], ACK_D_GENERAL_ERROR, send_reply);
                    return;
                }
                let nbytes = if self.fw_buf[0] == 0 {
                    256
                } else {
                    self.fw_buf[0] as usize
                };
                let mut data = [0u8; MAX_BL_CHUNK];
                let mp = MOTOR_PINS[idx];
                if bl_read_flash_slice(mp, self.fw_addr, &mut data[..nbytes], self.bit_cycles)
                    .is_ok()
                {
                    pin_mode_output(mp, true);
                    self.send_fourway_reply(&data[..nbytes], ACK_OK, send_reply);
                } else {
                    pin_mode_output(mp, true);
                    self.send_fourway_reply(&[0], ACK_D_GENERAL_ERROR, send_reply);
                }
            }
            CMD_DEVICE_PAGE_ERASE => {
                let idx = self.chan as usize;
                let page = self.fw_buf[0];
                if idx >= 4 || !self.connected[idx] {
                    self.send_fourway_reply(&[page], ACK_D_GENERAL_ERROR, send_reply);
                    return;
                }
                let addr = if self.interface_mode[idx] == IM_ARM_BLB {
                    (page as u16) << 10
                } else {
                    (page as u16) << 9
                };
                let mp = MOTOR_PINS[idx];
                rp_hal_stm32::boot::kick_iwdg();
                let ok = bl_erase_page(mp, addr, self.bit_cycles);
                rp_hal_stm32::boot::kick_iwdg();
                pin_mode_output(mp, true);
                let ack = if ok { ACK_OK } else { ACK_D_GENERAL_ERROR };
                self.send_fourway_reply(&[page], ack, send_reply);
            }
            CMD_DEVICE_WRITE => {
                let idx = self.chan as usize;
                if idx >= 4 || !self.connected[idx] {
                    self.send_fourway_reply(&[0], ACK_D_GENERAL_ERROR, send_reply);
                    return;
                }
                let nbytes = self.fw_param_len.clamp(1, MAX_BL_CHUNK);
                let mp = MOTOR_PINS[idx];
                rp_hal_stm32::boot::kick_iwdg();
                let ok = bl_write_flash_slice(
                    mp,
                    self.fw_addr,
                    &self.fw_buf[..nbytes],
                    self.bit_cycles,
                );
                rp_hal_stm32::boot::kick_iwdg();
                pin_mode_output(mp, true);
                let ack = if ok { ACK_OK } else { ACK_D_GENERAL_ERROR };
                self.send_fourway_reply(&[0], ack, send_reply);
            }
            CMD_DEVICE_VERIFY => {
                let idx = self.chan as usize;
                if idx >= 4 || !self.connected[idx] {
                    self.send_fourway_reply(&[0], ACK_D_GENERAL_ERROR, send_reply);
                    return;
                }
                let nbytes = self.fw_param_len.clamp(1, MAX_BL_CHUNK);
                let mp = MOTOR_PINS[idx];
                let ack = match bl_verify_flash_slice(
                    mp,
                    self.fw_addr,
                    &self.fw_buf[..nbytes],
                    self.bit_cycles,
                ) {
                    Some(BR_SUCCESS) => ACK_OK,
                    Some(BR_ERROR_VERIFY) => ACK_I_VERIFY_ERROR,
                    _ => ACK_D_GENERAL_ERROR,
                };
                pin_mode_output(mp, true);
                self.send_fourway_reply(&[0], ack, send_reply);
            }
            _ => {
                self.send_fourway_reply(&[0], ACK_I_INVALID_CMD, send_reply);
            }
        }
    }
}

