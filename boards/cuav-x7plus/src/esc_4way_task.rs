#![cfg(not(feature = "renode-sim"))]
use embassy_time::{Instant, Timer};
use rp_hal_stm32::am32_onewire as am32;
use rp_runtime::esc_4way::{BlHeli4WaySession, Esc4WayBackend};
pub struct X7Esc4WayBackend {
    saved_pins: [am32::SavedPinConfig; 4],
    bit_cycles: u32,
}
impl X7Esc4WayBackend {
    pub const fn new() -> Self {
        Self {
            saved_pins: [am32::SavedPinConfig::ZERO; 4],
            bit_cycles: 25_000,
        }
    }
}
impl Default for X7Esc4WayBackend {
    fn default() -> Self {
        Self::new()
    }
}
impl Esc4WayBackend for X7Esc4WayBackend {
    fn now_us(&self) -> u64 {
        Instant::now().as_micros()
    }
    fn uid_bytes(&self) -> [u8; 12] {
        let (a, b, c) = rp_hal_stm32::boot::read_stm32_uid_words();
        let mut o = [0; 12];
        o[..4].copy_from_slice(&a.to_le_bytes());
        o[4..8].copy_from_slice(&b.to_le_bytes());
        o[8..].copy_from_slice(&c.to_le_bytes());
        o
    }
    fn board_id(&self) -> [u8; 4] {
        *b"CX7P"
    }
    fn motor_pwm_us(&self) -> [u16; 4] {
        let p = crate::rt_loop::read_snapshot().pwm_us;
        [p[0], p[1], p[2], p[3]]
    }
    fn rc_channels_us(&self) -> [u16; 16] {
        crate::rt_loop::read_snapshot().rc_channels_us
    }
    fn battery_voltage_dv(&self) -> u16 {
        (rp_hal_stm32::power_adc::read_power_readings().batt_voltage_v * 10.0) as u16
    }
    fn armed(&self) -> bool {
        crate::rt_loop::read_snapshot().armed
    }
    fn can_enter_passthrough(&self) -> bool {
        let s = crate::rt_loop::read_snapshot();
        !s.armed && !s.motor_test_active && !rp_hal_stm32::safety_buzzer::is_safety_engaged()
    }
    async fn delay_ms(&mut self, ms: u32) {
        rp_hal_stm32::boot::kick_iwdg();
        Timer::after_millis(ms as u64).await
    }
    async fn enter_passthrough(&mut self) -> bool {
        if !self.can_enter_passthrough() {
            return false;
        }
        crate::rt_loop::set_esc_passthrough_request(true);
        Timer::after_millis(20).await;
        self.saved_pins = am32::save_all_pins();
        self.bit_cycles = am32::calibrate_bit_cycles().await.1;
        for &mp in &am32::MOTOR_PINS {
            am32::pin_mode_output(mp, true)
        }
        true
    }
    async fn exit_passthrough(&mut self) {
        am32::restore_all_pins(&self.saved_pins);
        crate::rt_loop::set_esc_passthrough_request(false)
    }
    async fn bl_connect(&mut self, c: u8) -> Option<[u8; 4]> {
        if c >= 4 {
            return None;
        }
        let mp = am32::MOTOR_PINS[c as usize];
        let out = am32::bl_connect(mp, self.bit_cycles)
            .ok()
            .map(|i| [i[5], i[4], i[3], 4]);
        am32::pin_mode_output(mp, true);
        out
    }
    async fn bl_keep_alive(&mut self, c: u8) -> bool {
        if c >= 4 {
            return false;
        }
        rp_hal_stm32::boot::kick_iwdg();
        let mp = am32::MOTOR_PINS[c as usize];
        let ok = am32::bl_keep_alive(mp, self.bit_cycles);
        am32::pin_mode_output(mp, true);
        rp_hal_stm32::boot::kick_iwdg();
        ok
    }
    async fn bl_read_flash(&mut self, c: u8, a: u16, d: &mut [u8]) -> bool {
        if c >= 4 {
            return false;
        }
        rp_hal_stm32::boot::kick_iwdg();
        let mp = am32::MOTOR_PINS[c as usize];
        let ok = am32::bl_read_flash_slice(mp, a, d, self.bit_cycles).is_ok();
        am32::pin_mode_output(mp, true);
        rp_hal_stm32::boot::kick_iwdg();
        ok
    }
    async fn bl_write_flash(&mut self, c: u8, a: u16, d: &[u8]) -> bool {
        if c >= 4 {
            return false;
        }
        rp_hal_stm32::boot::kick_iwdg();
        let mp = am32::MOTOR_PINS[c as usize];
        let ok = am32::bl_write_flash_slice(mp, a, d, self.bit_cycles);
        am32::pin_mode_output(mp, true);
        rp_hal_stm32::boot::kick_iwdg();
        ok
    }
    async fn bl_verify_flash(&mut self, c: u8, a: u16, d: &[u8]) -> u8 {
        if c >= 4 {
            return 0xC0;
        }
        rp_hal_stm32::boot::kick_iwdg();
        let mp = am32::MOTOR_PINS[c as usize];
        let ok = am32::bl_verify_flash_slice(mp, a, d, self.bit_cycles).unwrap_or(0xC0);
        am32::pin_mode_output(mp, true);
        rp_hal_stm32::boot::kick_iwdg();
        ok
    }
    async fn bl_erase_page(&mut self, c: u8, p: u8) -> bool {
        if c >= 4 {
            return false;
        }
        rp_hal_stm32::boot::kick_iwdg();
        let mp = am32::MOTOR_PINS[c as usize];
        let ok = am32::bl_erase_page(mp, (p as u16) << 10, self.bit_cycles);
        am32::pin_mode_output(mp, true);
        rp_hal_stm32::boot::kick_iwdg();
        ok
    }
    async fn bl_exit_bootloader(&mut self, c: u8) {
        if c < 4 {
            am32::bl_exit_bootloader(am32::MOTOR_PINS[c as usize], self.bit_cycles)
        }
    }
}
pub struct X7Esc4WaySession {
    session: BlHeli4WaySession<4>,
    backend: X7Esc4WayBackend,
}
impl X7Esc4WaySession {
    pub const fn new() -> Self {
        Self {
            session: BlHeli4WaySession::new(),
            backend: X7Esc4WayBackend::new(),
        }
    }
    pub fn is_active(&self) -> bool {
        self.session.is_muting_mavlink(self.backend.now_us())
    }
    pub fn is_passthrough(&self) -> bool {
        self.session.is_fourway_active()
    }
    pub fn is_fourway_active(&self) -> bool {
        self.is_passthrough()
    }
    pub fn is_muting_mavlink(&self) -> bool {
        self.is_active()
    }
    pub async fn feed_byte<F: FnMut(&[u8])>(&mut self, b: u8, f: F) -> bool {
        self.session.feed_byte(b, &mut self.backend, f).await
    }
    #[allow(dead_code)]
    pub async fn tick(&mut self) {
        self.backend.delay_ms(1).await
    }
    pub async fn abort_if_active(&mut self) {
        self.session.abort_if_active(&mut self.backend).await
    }
}
impl Default for X7Esc4WaySession {
    fn default() -> Self {
        Self::new()
    }
}
