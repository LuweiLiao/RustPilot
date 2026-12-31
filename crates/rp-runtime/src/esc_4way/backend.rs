//! Hardware access required by the ESC passthrough session.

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
