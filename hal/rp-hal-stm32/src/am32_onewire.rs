#[cfg(not(feature = "stm32h743"))]
mod host {
    pub const AM32_EEPROM_LEN: usize = 192;
    pub const MAX_BL_CHUNK: usize = 256;
    pub const BR_SUCCESS: u8 = 0x30;
    pub const BR_ERROR_VERIFY: u8 = 0xc0;
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum Am32ParamJob {
        Read {
            motor_mask: u8,
        },
        Write {
            motor_mask: u8,
            offset: u8,
            value: Option<u8>,
        },
    }
    pub fn blheli_crc16(data: &[u8]) -> u16 {
        let mut crc = 0;
        for &b in data {
            let mut x = b;
            for _ in 0..8 {
                if (x & 1) ^ ((crc & 1) as u8) != 0 {
                    crc = (crc >> 1) ^ 0xa001
                } else {
                    crc >>= 1
                }
                x >>= 1;
            }
        }
        crc
    }
    pub fn is_valid_am32_eeprom(e: &[u8]) -> bool {
        e.len() == AM32_EEPROM_LEN && e.iter().any(|&x| x != 0)
    }
}
#[cfg(not(feature = "stm32h743"))]
pub use host::*;
#[cfg(feature = "stm32h743")]
#[allow(dead_code)]
mod hw {
    // CUAV X7+ AM32 电调单线半双工 Bootloader 参数直读/直写驱动（19200 bps 8N1）。
    //
    // 不经由 DShot 命令帧，直接沿 `PH10/PH11/PH12/PI0` (M1..M4) 与 AM32 Bootloader 通信，
    // 读写电调 Flash 模拟 EEPROM (`eepromBuffer[192]`) 中的全部配置参数（如 `dir_reversed`、
    // `bi_direction`、`pwm_frequency`、`motor_poles`、`beep_volume` 等），写后逐字节读回校验。
    //
    // ## 协议依据
    // - 单线半双工 19200 bps 8N1（空闲高电平），使用 STM32H743 480 MHz `DWT->CYCCNT` 精确计时
    //   （`480_000_000 / 19_200 = 25_000` 周期/比特，整数零误差）。
    // - 握手与帧格式严格对齐 ArduPilot `AP_BLHeli` / AM32 Bootloader（CRC-16 `0xA001` 小端）。
    // - AM32 运行态在信号线持续拉高无 DShot 脉冲后（armed 0.5 s / disarmed 2.0 s）自动执行
    //   `NVIC_SystemReset()` 进入 Bootloader；完成后发送 `CMD_RUN (0x00, 0x00)` 跳回 AM32 主程序。

    use core::fmt::Write as FmtWrite;

    use embassy_stm32::pac;
    use embassy_time::{Instant, Timer};
    use heapless::String;

    /// AM32 `eepromBuffer` 标准长度（字节，覆盖完整 `EEprom_t` 结构）。
    pub const AM32_EEPROM_LEN: usize = 192;

    /// AM32 `EEprom_t` 关键字段字节偏移（严格对齐 `AM32/Inc/eeprom.h`）。
    #[allow(dead_code)]
    pub const EEPROM_OFF_MAGIC: usize = 0;
    pub const EEPROM_OFF_VERSION: usize = 1;
    pub const EEPROM_OFF_FW_MAJOR: usize = 3;
    pub const EEPROM_OFF_FW_MINOR: usize = 4;
    pub const EEPROM_OFF_DIR_REVERSED: usize = 17;
    pub const EEPROM_OFF_BI_DIRECTION: usize = 18;
    pub const EEPROM_OFF_USE_SINE_START: usize = 19;
    pub const EEPROM_OFF_PWM_FREQ: usize = 24;
    pub const EEPROM_OFF_STARTUP_POWER: usize = 25;
    pub const EEPROM_OFF_MOTOR_POLES: usize = 27;
    pub const EEPROM_OFF_BRAKE_ON_STOP: usize = 28;
    pub const EEPROM_OFF_BEEP_VOLUME: usize = 30;
    #[allow(dead_code)]
    pub const EEPROM_OFF_LVC_ENABLE: usize = 36;

    /// 480 MHz CPU 下的 19200 bps 默认周期数（运行时按 DWT 实测自动标定）。
    const BIT_CYCLES: u32 = 25_000;

    /// Cortex-M7 CoreDebug / DWT 寄存器地址。
    const DEMCR_ADDR: usize = 0xE000_EDFC;
    const DWT_CTRL_ADDR: usize = 0xE000_1000;
    const DWT_CYCCNT_ADDR: usize = 0xE000_1004;
    const DWT_LAR_ADDR: usize = 0xE000_1FB0;
    const DWT_LAR_UNLOCK_KEY: u32 = 0xC5AC_CE55;

    /// BLHeli / AM32 Bootloader 协议常量（对齐 `AP_BLHeli/blheli_4way_protocol.h`）。
    pub const BR_SUCCESS: u8 = 0x30;
    pub const BR_ERROR_VERIFY: u8 = 0xC0;
    pub const BR_ERROR_COMMAND: u8 = 0xC1;
    const CMD_RUN: u8 = 0x00;
    const CMD_PROG_FLASH: u8 = 0x01;
    const CMD_ERASE_FLASH: u8 = 0x02;
    const CMD_READ_FLASH_SIL: u8 = 0x03;
    const CMD_VERIFY_FLASH_ARM: u8 = 0x04;
    const CMD_KEEP_ALIVE: u8 = 0xFD;
    const CMD_SET_BUFFER: u8 = 0xFE;
    const CMD_SET_ADDRESS: u8 = 0xFF;

    /// 单次 4-Way / Bootloader 读写最大数据块长度（256 字节，BLHeliSuite32 常用整页读）。
    pub const MAX_BL_CHUNK: usize = 256;

    /// AM32 / BLHeli Bootloader 21 字节握手序列（已内置尾部 CRC16 `0xF4, 0x7D`）。
    const BOOT_INIT: [u8; 21] = [
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x0D, b'B', b'L', b'H', b'e', b'l', b'i', 0xF4, 0x7D,
    ];

    /// AM32 EEPROM 参数配置任务请求。
    #[derive(Copy, Clone, Debug)]
    pub enum Am32ParamJob {
        /// 只读扫描选定电调（`motor_mask` bit0..3 对应 M1..M4），回报 `BootInfo` 与关键 EEPROM 参数。
        Read { motor_mask: u8 },
        /// 直接修改选定电调的指定 EEPROM 字节并逐字节读回校验。
        /// `value = None` 表示对布尔参数（如 `dir_reversed`）执行 `0 <-> 1` 翻转。
        Write {
            motor_mask: u8,
            offset: u8,
            value: Option<u8>,
        },
    }

    /// 单个电调引脚保存的原始 GPIO 配置（用于在退出直连模式后无损恢复 `TIM5` AF2 输出）。
    #[derive(Copy, Clone, Debug, Default)]
    pub struct SavedPinConfig {
        moder: u32,
        otyper: u32,
        ospeedr: u32,
        pupdr: u32,
    }

    impl SavedPinConfig {
        pub const ZERO: Self = Self {
            moder: 0,
            otyper: 0,
            ospeedr: 0,
            pupdr: 0,
        };
    }

    #[derive(Copy, Clone, Debug)]
    pub struct MotorPin {
        is_port_i: bool,
        pin: usize,
    }

    pub const MOTOR_PINS: [MotorPin; 4] = [
        MotorPin {
            is_port_i: false,
            pin: 10,
        }, // M1 = PH10
        MotorPin {
            is_port_i: false,
            pin: 11,
        }, // M2 = PH11
        MotorPin {
            is_port_i: false,
            pin: 12,
        }, // M3 = PH12
        MotorPin {
            is_port_i: true,
            pin: 0,
        }, // M4 = PI0
    ];

    #[inline(always)]
    pub fn enable_dwt_cyccnt() {
        unsafe {
            let demcr = DEMCR_ADDR as *mut u32;
            core::ptr::write_volatile(demcr, core::ptr::read_volatile(demcr) | (1 << 24));
            // Cortex-M7 需要先写 LAR 解锁 DWT，否则 CYCCNT 不会计数。
            core::ptr::write_volatile(DWT_LAR_ADDR as *mut u32, DWT_LAR_UNLOCK_KEY);
            let ctrl = DWT_CTRL_ADDR as *mut u32;
            core::ptr::write_volatile(ctrl, core::ptr::read_volatile(ctrl) | 1);
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
        }
    }

    #[inline(always)]
    fn cyccnt() -> u32 {
        unsafe { core::ptr::read_volatile(DWT_CYCCNT_ADDR as *const u32) }
    }

    #[inline(always)]
    fn spin_until(start: u32, target_elapsed: u32) {
        while cyccnt().wrapping_sub(start) < target_elapsed {}
    }

    #[inline(always)]
    fn gpio_port(pin: MotorPin) -> pac::gpio::Gpio {
        if pin.is_port_i {
            pac::GPIOI
        } else {
            pac::GPIOH
        }
    }

    pub fn save_all_pins() -> [SavedPinConfig; 4] {
        let mut saved = [SavedPinConfig {
            moder: 0,
            otyper: 0,
            ospeedr: 0,
            pupdr: 0,
        }; 4];
        for (idx, &mp) in MOTOR_PINS.iter().enumerate() {
            let g = gpio_port(mp);
            let shift2 = mp.pin * 2;
            saved[idx] = SavedPinConfig {
                moder: (g.moder().read().0 >> shift2) & 0x3,
                otyper: (g.otyper().read().0 >> mp.pin) & 0x1,
                ospeedr: (g.ospeedr().read().0 >> shift2) & 0x3,
                pupdr: (g.pupdr().read().0 >> shift2) & 0x3,
            };
        }
        saved
    }

    pub fn restore_all_pins(saved: &[SavedPinConfig; 4]) {
        for (idx, &mp) in MOTOR_PINS.iter().enumerate() {
            let g = gpio_port(mp);
            let shift2 = mp.pin * 2;
            let mask2 = !(0x3u32 << shift2);
            let mask1 = !(0x1u32 << mp.pin);
            let cfg = saved[idx];
            g.otyper()
                .modify(|w| w.0 = (w.0 & mask1) | ((cfg.otyper & 0x1) << mp.pin));
            g.ospeedr()
                .modify(|w| w.0 = (w.0 & mask2) | ((cfg.ospeedr & 0x3) << shift2));
            g.pupdr()
                .modify(|w| w.0 = (w.0 & mask2) | ((cfg.pupdr & 0x3) << shift2));
            g.moder()
                .modify(|w| w.0 = (w.0 & mask2) | ((cfg.moder & 0x3) << shift2));
        }
    }

    #[inline(always)]
    fn pin_set_level(mp: MotorPin, high: bool) {
        let g = gpio_port(mp);
        if high {
            g.bsrr().write(|w| w.set_bs(mp.pin, true));
        } else {
            g.bsrr().write(|w| w.set_br(mp.pin, true));
        }
    }

    #[inline(always)]
    pub fn pin_mode_output(mp: MotorPin, initial_high: bool) {
        let g = gpio_port(mp);
        pin_set_level(mp, initial_high);
        g.otyper()
            .modify(|w| w.set_ot(mp.pin, pac::gpio::vals::Ot::PUSH_PULL));
        g.ospeedr()
            .modify(|w| w.set_ospeedr(mp.pin, pac::gpio::vals::Ospeedr::LOW_SPEED));
        g.pupdr()
            .modify(|w| w.set_pupdr(mp.pin, pac::gpio::vals::Pupdr::PULL_UP));
        g.moder()
            .modify(|w| w.set_moder(mp.pin, pac::gpio::vals::Moder::OUTPUT));
    }

    #[inline(always)]
    fn pin_mode_input_pullup(mp: MotorPin) {
        let g = gpio_port(mp);
        g.ospeedr()
            .modify(|w| w.set_ospeedr(mp.pin, pac::gpio::vals::Ospeedr::LOW_SPEED));
        g.pupdr()
            .modify(|w| w.set_pupdr(mp.pin, pac::gpio::vals::Pupdr::PULL_UP));
        g.moder()
            .modify(|w| w.set_moder(mp.pin, pac::gpio::vals::Moder::INPUT));
    }

    #[inline(always)]
    fn pin_mode_input_pull(mp: MotorPin, pull: pac::gpio::vals::Pupdr) {
        let g = gpio_port(mp);
        g.ospeedr()
            .modify(|w| w.set_ospeedr(mp.pin, pac::gpio::vals::Ospeedr::LOW_SPEED));
        g.pupdr().modify(|w| w.set_pupdr(mp.pin, pull));
        g.moder()
            .modify(|w| w.set_moder(mp.pin, pac::gpio::vals::Moder::INPUT));
    }

    #[inline(always)]
    fn pin_read(mp: MotorPin) -> bool {
        let g = gpio_port(mp);
        ((g.idr().read().0 >> mp.pin) & 1) != 0
    }

    /// 标准 BLHeli / AM32 Bootloader CRC-16（反射多项式 `0xA001`，初值 `0x0000`）。
    pub fn blheli_crc16(data: &[u8]) -> u16 {
        let mut crc: u16 = 0;
        for &byte in data {
            let mut xb = byte;
            for _ in 0..8 {
                if ((xb & 0x01) ^ ((crc & 0x0001) as u8)) != 0 {
                    crc = (crc >> 1) ^ 0xA001;
                } else {
                    crc >>= 1;
                }
                xb >>= 1;
            }
        }
        crc
    }

    /// 在关闭中断的情况下连续发送原始字节序列，杜绝 P1(4kHz)/P2(500Hz) 在字节间抢占打断 AM32 Bootloader 收包。
    fn sw_tx_bytes_raw_noirq(mp: MotorPin, bytes: &[u8], bit_cycles: u32) {
        let half_bit = bit_cycles / 2;
        pin_mode_output(mp, true);
        let t_idle = cyccnt();
        spin_until(t_idle, bit_cycles * 2);

        let last_idx = bytes.len().saturating_sub(1);
        for (idx, &b) in bytes.iter().enumerate() {
            let t0 = cyccnt();
            // Start bit (LOW)
            pin_set_level(mp, false);
            spin_until(t0, bit_cycles);
            // 8 data bits LSB-first
            for bit in 0..8u32 {
                pin_set_level(mp, ((b >> bit) & 1) != 0);
                spin_until(t0, bit_cycles * (bit + 2));
            }
            // Stop bit (HIGH)
            pin_set_level(mp, true);
            if idx == last_idx {
                spin_until(t0, bit_cycles * 9 + half_bit);
                pin_mode_input_pullup(mp);
            } else {
                spin_until(t0, bit_cycles * 10);
            }
        }
        pin_mode_input_pullup(mp);
    }

    /// 在关闭中断的情况下连续发送 payload + CRC16（小端），末字节停止位中点立刻切为上拉输入。
    fn sw_tx_with_crc_noirq(mp: MotorPin, payload: &[u8], bit_cycles: u32) {
        let half_bit = bit_cycles / 2;
        let crc = blheli_crc16(payload);
        let crc_bytes = [crc as u8, (crc >> 8) as u8];
        pin_mode_output(mp, true);
        let t_idle = cyccnt();
        spin_until(t_idle, bit_cycles * 2);

        let total = payload.len() + 2;
        for (idx, &b) in payload.iter().chain(crc_bytes.iter()).enumerate() {
            let t0 = cyccnt();
            pin_set_level(mp, false);
            spin_until(t0, bit_cycles);
            for bit in 0..8u32 {
                pin_set_level(mp, ((b >> bit) & 1) != 0);
                spin_until(t0, bit_cycles * (bit + 2));
            }
            pin_set_level(mp, true);
            if idx + 1 == total {
                spin_until(t0, bit_cycles * 9 + half_bit);
                pin_mode_input_pullup(mp);
            } else {
                spin_until(t0, bit_cycles * 10);
            }
        }
        pin_mode_input_pullup(mp);
    }

    /// 在关闭中断的情况下按 DWT 周期精确接收 `out.len()` 字节（无任何中断抖动或 TX->RX 切换空窗）。
    fn sw_rx_bytes_noirq(
        mp: MotorPin,
        out: &mut [u8],
        first_timeout_ms: u32,
        bit_cycles: u32,
    ) -> usize {
        let half_bit = bit_cycles / 2;
        let sample_first = bit_cycles + half_bit;
        let cyc_per_ms = ((bit_cycles as u64) * 19_200 / 1_000).max(1) as u32;
        let inter_byte_cyc = cyc_per_ms.saturating_mul(8);
        pin_mode_input_pullup(mp);

        for (idx, slot) in out.iter_mut().enumerate() {
            // 等待下降沿（Start bit = LOW），支持 > 100 ms 的长超时（以 1 ms 步进避免 32-bit CYCCNT 溢出）
            if idx == 0 {
                let mut found = false;
                for _ in 0..first_timeout_ms {
                    let t_ms = cyccnt();
                    while cyccnt().wrapping_sub(t_ms) < cyc_per_ms {
                        if !pin_read(mp) {
                            found = true;
                            break;
                        }
                    }
                    if found {
                        break;
                    }
                }
                if !found {
                    return 0;
                }
            } else {
                let t_wait = cyccnt();
                while pin_read(mp) {
                    if cyccnt().wrapping_sub(t_wait) >= inter_byte_cyc {
                        return idx;
                    }
                }
            }

            let t_start = cyccnt();
            let mut val: u8 = 0;
            for bit in 0..8u32 {
                spin_until(t_start, sample_first + bit * bit_cycles);
                if pin_read(mp) {
                    val |= 1u8 << bit;
                }
            }
            // 等至停止位中点（9.5 bit），确保线已回到空闲高电平，避免把 bit7=0 误判成下一字节起始位。
            spin_until(t_start, bit_cycles * 9 + half_bit);
            *slot = val;
        }

        out.len()
    }

    /// 采样 60 ms 内目标引脚边沿次数与首个低电平脉宽（微秒），全程原子关闭中断避免错过快速应答。
    fn probe_rx_edges(mp: MotorPin, bit_cycles: u32) -> (u16, u32) {
        cortex_m::interrupt::free(|_| {
            sw_tx_bytes_raw_noirq(mp, &BOOT_INIT, bit_cycles);
            let cyc_per_us = ((bit_cycles as u64) * 19_200 / 1_000_000).max(1) as u32;
            let cyc_per_ms = cyc_per_us.saturating_mul(1_000);
            let mut prev = pin_read(mp);
            let mut edges: u16 = 0;
            let mut low_start: Option<u32> = None;
            let mut first_low_us: u32 = 0;
            for _ in 0..60u32 {
                let t_ms = cyccnt();
                while cyccnt().wrapping_sub(t_ms) < cyc_per_ms {
                    let cur = pin_read(mp);
                    if cur != prev {
                        edges = edges.saturating_add(1);
                        let now_c = cyccnt();
                        if !cur && low_start.is_none() && first_low_us == 0 {
                            low_start = Some(now_c);
                        } else if cur {
                            if let Some(s) = low_start.take() {
                                first_low_us = now_c.wrapping_sub(s) / cyc_per_us;
                            }
                        }
                        prev = cur;
                    }
                }
            }
            (edges, first_low_us)
        })
    }

    /// 实测 DWT CYCCNT 主频并返回精确 19200 bps 比特周期数。
    pub async fn calibrate_bit_cycles() -> (u32, u32) {
        enable_dwt_cyccnt();
        let t0_us = Instant::now().as_micros();
        let c0 = cyccnt();
        Timer::after_millis(10).await;
        let dc = cyccnt().wrapping_sub(c0);
        let dt_us = Instant::now().as_micros().saturating_sub(t0_us).max(1);
        let cpu_mhz = ((dc as u64) / dt_us) as u32;
        let bit_cycles = if (100..=600).contains(&cpu_mhz) {
            ((dc as u64) * 1_000_000 / (dt_us * 19_200)) as u32
        } else {
            BIT_CYCLES
        };
        (cpu_mhz, bit_cycles)
    }

    /// 尝试与单颗 AM32/BLHeli_32 Bootloader 握手（TX + RX 原子完成，零抢占空窗），成功返回 8 字节 `BootInfo`。
    pub fn bl_connect(
        mp: MotorPin,
        bit_cycles: u32,
    ) -> Result<[u8; 8], (&'static str, usize, [u8; 4])> {
        let mut reply = [0u8; 9];
        let n = cortex_m::interrupt::free(|_| {
            sw_tx_bytes_raw_noirq(mp, &BOOT_INIT, bit_cycles);
            sw_rx_bytes_noirq(mp, &mut reply, 50, bit_cycles)
        });
        let preview = [reply[0], reply[1], reply[2], reply[3]];
        if n < 9 {
            return Err(("short", n, preview));
        }
        if &reply[0..3] != b"471" {
            return Err(("magic", n, preview));
        }
        if reply[8] != BR_SUCCESS {
            return Err(("ack", n, preview));
        }
        let mut info = [0u8; 8];
        info.copy_from_slice(&reply[0..8]);
        Ok(info)
    }

    fn bl_set_address(mp: MotorPin, addr: u16, bit_cycles: u32) -> bool {
        let cmd = [
            CMD_SET_ADDRESS,
            0x00,
            (addr >> 8) as u8,
            (addr & 0xFF) as u8,
        ];
        let mut ack = [0u8; 1];
        let n = cortex_m::interrupt::free(|_| {
            sw_tx_with_crc_noirq(mp, &cmd, bit_cycles);
            sw_rx_bytes_noirq(mp, &mut ack, 40, bit_cycles)
        });
        n == 1 && ack[0] == BR_SUCCESS
    }

    pub fn bl_read_flash_slice(
        mp: MotorPin,
        addr: u16,
        out: &mut [u8],
        bit_cycles: u32,
    ) -> Result<(), (&'static str, usize, u8)> {
        let len = out.len();
        if len == 0 || len > MAX_BL_CHUNK {
            return Err(("bad_len", len, 0));
        }
        if !bl_set_address(mp, addr, bit_cycles) {
            return Err(("set_addr", 0, 0));
        }
        let len_byte = if len == 256 { 0u8 } else { len as u8 };
        let cmd = [CMD_READ_FLASH_SIL, len_byte];
        let mut raw = [0u8; MAX_BL_CHUNK + 3];
        let want = len + 3;
        let n = cortex_m::interrupt::free(|_| {
            sw_tx_with_crc_noirq(mp, &cmd, bit_cycles);
            sw_rx_bytes_noirq(mp, &mut raw[..want], 120, bit_cycles)
        });
        if n != want {
            return Err(("rx_len", n, raw[0]));
        }
        if raw[len + 2] != BR_SUCCESS {
            return Err(("rx_ack", n, raw[len + 2]));
        }
        let expected_crc = blheli_crc16(&raw[..len]);
        let actual_crc = u16::from_le_bytes([raw[len], raw[len + 1]]);
        if expected_crc != actual_crc {
            return Err(("rx_crc", n, raw[0]));
        }
        out.copy_from_slice(&raw[..len]);
        Ok(())
    }

    fn bl_read_flash(
        mp: MotorPin,
        addr: u16,
        out: &mut [u8; AM32_EEPROM_LEN],
        bit_cycles: u32,
    ) -> Result<(), (&'static str, usize, u8)> {
        bl_read_flash_slice(mp, addr, out, bit_cycles)
    }

    fn bl_send_set_buffer(mp: MotorPin, data: &[u8], bit_cycles: u32) -> bool {
        let len = data.len();
        if len == 0 || len > MAX_BL_CHUNK {
            return false;
        }
        let set_buf = [CMD_SET_BUFFER, 0x00, (len >> 8) as u8, (len & 0xFF) as u8];
        let mut ack = [0u8; 1];
        let n_sb = cortex_m::interrupt::free(|_| {
            sw_tx_with_crc_noirq(mp, &set_buf, bit_cycles);
            sw_rx_bytes_noirq(mp, &mut ack, 5, bit_cycles)
        });
        if n_sb == 1 && ack[0] != BR_SUCCESS {
            return false;
        }

        let n_data = cortex_m::interrupt::free(|_| {
            sw_tx_with_crc_noirq(mp, data, bit_cycles);
            sw_rx_bytes_noirq(mp, &mut ack, 80, bit_cycles)
        });
        n_data == 1 && ack[0] == BR_SUCCESS
    }

    pub fn bl_write_flash_slice(
        mp: MotorPin,
        addr: u16,
        data: &[u8],
        bit_cycles: u32,
    ) -> bool {
        if !bl_set_address(mp, addr, bit_cycles) {
            return false;
        }
        if !bl_send_set_buffer(mp, data, bit_cycles) {
            return false;
        }
        let prog = [CMD_PROG_FLASH, 0x01];
        let mut ack = [0u8; 1];
        let n_prog = cortex_m::interrupt::free(|_| {
            sw_tx_with_crc_noirq(mp, &prog, bit_cycles);
            sw_rx_bytes_noirq(mp, &mut ack, 500, bit_cycles)
        });
        n_prog == 1 && ack[0] == BR_SUCCESS
    }

    /// 校验 ARM Bootloader 指定地址数据块，返回底层 Bootloader ACK（`BR_SUCCESS` / `BR_ERROR_VERIFY`）。
    pub fn bl_verify_flash_slice(
        mp: MotorPin,
        addr: u16,
        data: &[u8],
        bit_cycles: u32,
    ) -> Option<u8> {
        if !bl_set_address(mp, addr, bit_cycles) {
            return None;
        }
        if !bl_send_set_buffer(mp, data, bit_cycles) {
            return None;
        }
        let cmd = [CMD_VERIFY_FLASH_ARM, 0x01];
        let mut ack = [0u8; 1];
        let n = cortex_m::interrupt::free(|_| {
            sw_tx_with_crc_noirq(mp, &cmd, bit_cycles);
            sw_rx_bytes_noirq(mp, &mut ack, 80, bit_cycles)
        });
        if n == 1 {
            Some(ack[0])
        } else {
            None
        }
    }

    pub fn bl_keep_alive(mp: MotorPin, bit_cycles: u32) -> bool {
        let cmd = [CMD_KEEP_ALIVE, 0x00];
        let mut ack = [0u8; 1];
        let n = cortex_m::interrupt::free(|_| {
            sw_tx_with_crc_noirq(mp, &cmd, bit_cycles);
            sw_rx_bytes_noirq(mp, &mut ack, 40, bit_cycles)
        });
        n == 1 && (ack[0] == BR_ERROR_COMMAND || ack[0] == BR_SUCCESS)
    }

    fn bl_write_flash(
        mp: MotorPin,
        addr: u16,
        data: &[u8; AM32_EEPROM_LEN],
        bit_cycles: u32,
    ) -> bool {
        bl_write_flash_slice(mp, addr, data, bit_cycles)
    }

    pub fn bl_erase_page(mp: MotorPin, addr: u16, bit_cycles: u32) -> bool {
        if !bl_set_address(mp, addr, bit_cycles) {
            return false;
        }
        let erase = [CMD_ERASE_FLASH, 0x01];
        let mut ack = [0u8; 1];
        let n = cortex_m::interrupt::free(|_| {
            sw_tx_with_crc_noirq(mp, &erase, bit_cycles);
            sw_rx_bytes_noirq(mp, &mut ack, 2500, bit_cycles)
        });
        n == 1 && ack[0] == BR_SUCCESS
    }

    pub fn bl_exit_bootloader(mp: MotorPin, bit_cycles: u32) {
        let run = [CMD_RUN, 0x00];
        cortex_m::interrupt::free(|_| {
            sw_tx_with_crc_noirq(mp, &run, bit_cycles);
        });
    }

    #[inline]
    fn is_valid_am32_eeprom(buf: &[u8; AM32_EEPROM_LEN]) -> bool {
        (1..=5).contains(&buf[EEPROM_OFF_VERSION])
            && (1..=3).contains(&buf[EEPROM_OFF_FW_MAJOR])
            && buf[EEPROM_OFF_DIR_REVERSED] <= 1
            && buf[EEPROM_OFF_BI_DIRECTION] <= 1
    }

    type EepromReadDiag = (&'static str, u16, usize, [u8; 6]);

    /// 根据 `BootInfo[4]`（Flash 容量码）定位并校验 AM32 EEPROM 地址。
    fn read_verified_eeprom(
        mp: MotorPin,
        boot_info: &[u8; 8],
        bit_cycles: u32,
    ) -> Result<(u16, [u8; AM32_EEPROM_LEN]), EepromReadDiag> {
        let candidates: &[u16] = match boot_info[4] {
            0x1F => &[0x7C00],
            0x35 => &[0xF800, 0x7C00],
            0x2B => &[0x7E00, 0xFC00],
            0x47 => &[0x7C00, 0xF800],
            _ => &[0x7C00, 0xF800],
        };
        let mut eeprom = [0u8; AM32_EEPROM_LEN];
        let mut last_diag: (&'static str, u16, usize, [u8; 6]) = ("none", 0, 0, [0; 6]);
        for &addr in candidates {
            match bl_read_flash(mp, addr, &mut eeprom, bit_cycles) {
                Ok(()) => {
                    if is_valid_am32_eeprom(&eeprom) {
                        return Ok((addr, eeprom));
                    }
                    last_diag = (
                        "hdr",
                        addr,
                        AM32_EEPROM_LEN,
                        [
                            eeprom[0], eeprom[1], eeprom[3], eeprom[4], eeprom[17], eeprom[18],
                        ],
                    );
                }
                Err((tag, n, b0)) => {
                    last_diag = (tag, addr, n, [b0, 0, 0, 0, 0, 0]);
                }
            }
        }
        Err(last_diag)
    }

    /// 执行一次完整的 AM32 单线 Bootloader EEPROM 读取或参数写入（带逐字节读回校验）。
    ///
    /// 调用前必须已确认未解锁、安全开关已解除、电机测试未运行，并已暂停 P1 对 `TIM5` 的访问。
    pub async fn run_am32_eeprom_job<F, R, Q>(
        job: Am32ParamJob,
        can_enter: bool,
        mut request_passthrough: R,
        mut is_passthrough_active: Q,
        mut report: F,
    ) where
        F: FnMut(u8, &str),
        R: FnMut(bool),
        Q: FnMut() -> bool,
    {
        enable_dwt_cyccnt();

        let motor_mask = match job {
            Am32ParamJob::Read { motor_mask } => motor_mask & 0x0F,
            Am32ParamJob::Write { motor_mask, .. } => motor_mask & 0x0F,
        };
        if !can_enter {
            report(4, "AM32 EEPROM: gate denied");
            return;
        }
        if motor_mask == 0 {
            report(4, "AM32 EEPROM: empty motor mask");
            return;
        }

        // 1. 暂停 P1 DShot/PWM 输出（等待 P1 完成当前拍并交出 TIM5 引脚控制权）
        request_passthrough(true);
        let mut acked = false;
        for _ in 0..40 {
            if is_passthrough_active() {
                acked = true;
                break;
            }
            Timer::after_millis(1).await;
        }
        if !acked {
            request_passthrough(false);
            report(4, "AM32 EEPROM: P1 refused pause (armed/safety)");
            return;
        }

        // 实测 DWT CYCCNT 主频并自动标定 19200 bps 周期数，同时确认 DWT 已解锁计数
        let t0_us = Instant::now().as_micros();
        let c0 = cyccnt();
        Timer::after_millis(10).await;
        let dc = cyccnt().wrapping_sub(c0);
        let dt_us = Instant::now().as_micros().saturating_sub(t0_us).max(1);
        let cpu_mhz = ((dc as u64) / dt_us) as u32;
        let bit_cycles = if (100..=600).contains(&cpu_mhz) {
            ((dc as u64) * 1_000_000 / (dt_us * 19_200)) as u32
        } else {
            BIT_CYCLES
        };
        {
            let mut diag: String<64> = String::new();
            let _ = write!(diag, "AM32 diag: cpu={}MHz bit_cyc={}", cpu_mhz, bit_cycles);
            report(6, diag.as_str());
        }

        // 2. 保存 PH10/PH11/PH12/PI0 原始 GPIO 配置；先做首路引脚电气自检，再拉高进入 Bootloader
        let saved_pins = save_all_pins();
        if let Some((first_idx, &first_mp)) = MOTOR_PINS
            .iter()
            .enumerate()
            .find(|(i, _)| (motor_mask & (1u8 << *i)) != 0)
        {
            pin_mode_output(first_mp, false);
            spin_until(cyccnt(), bit_cycles);
            let lo = u8::from(pin_read(first_mp));
            pin_mode_output(first_mp, true);
            spin_until(cyccnt(), bit_cycles);
            let hi = u8::from(pin_read(first_mp));
            pin_mode_input_pull(first_mp, pac::gpio::vals::Pupdr::PULL_UP);
            spin_until(cyccnt(), bit_cycles);
            let pu = u8::from(pin_read(first_mp));
            pin_mode_input_pull(first_mp, pac::gpio::vals::Pupdr::FLOATING);
            spin_until(cyccnt(), bit_cycles);
            let flt = u8::from(pin_read(first_mp));
            pin_mode_input_pull(first_mp, pac::gpio::vals::Pupdr::PULL_DOWN);
            spin_until(cyccnt(), bit_cycles);
            let pd = u8::from(pin_read(first_mp));
            let mut pdiag: String<64> = String::new();
            let _ = write!(
                pdiag,
                "AM32 pin M{}: lo={} hi={} pu={} flt={} pd={}",
                first_idx + 1,
                lo,
                hi,
                pu,
                flt,
                pd
            );
            report(6, pdiag.as_str());
        }

        for (idx, &mp) in MOTOR_PINS.iter().enumerate() {
            let selected = (motor_mask & (1u8 << idx)) != 0;
            pin_mode_output(mp, selected);
        }

        // 先等待 550 ms（刚跨过 armed 0.5 s 超时重启），随后每隔 160 ms 密集探测至 ~2.6 s，覆盖所有 Bootloader 窗口
        Timer::after_millis(550).await;

        for (idx, &mp) in MOTOR_PINS.iter().enumerate() {
            if (motor_mask & (1u8 << idx)) == 0 {
                continue;
            }
            let m_num = idx + 1;

            let mut boot_info: Option<[u8; 8]> = None;
            let mut last_err: (&'static str, usize, [u8; 4]) = ("none", 0, [0; 4]);
            for attempt in 0..14u8 {
                if attempt > 0 {
                    pin_mode_output(mp, true);
                    Timer::after_millis(160).await;
                }
                match bl_connect(mp, bit_cycles) {
                    Ok(info) => {
                        boot_info = Some(info);
                        break;
                    }
                    Err(e) => {
                        last_err = e;
                    }
                }
            }

            let Some(info) = boot_info else {
                let (edges, first_low_us) = probe_rx_edges(mp, bit_cycles);
                pin_mode_input_pullup(mp);
                let idle_lvl = u8::from(pin_read(mp));
                let mut line: String<64> = String::new();
                let _ = write!(
                    line,
                    "AM32 M{}: {} n={} pin={} e={} low={}us",
                    m_num, last_err.0, last_err.1, idle_lvl, edges, first_low_us
                );
                report(4, line.as_str());
                pin_mode_output(mp, false);
                continue;
            };

            let (eeprom_addr, mut eeprom) = match read_verified_eeprom(mp, &info, bit_cycles) {
                Ok(v) => v,
                Err(_) => {
                    // 使用 32 字节短包快扫关键地址（单次仅 ~18 ms，避免触发电调看门狗），精确定位 EEPROM 布局
                    let probe_addrs: [u16; 6] = [0x7C00, 0xF800, 0x7E00, 0xF400, 0x0FE0, 0x1000];
                    let mut tmp = [0u8; 32];
                    for &pa in &probe_addrs {
                        let mut line: String<64> = String::new();
                        match bl_read_flash_slice(mp, pa, &mut tmp, bit_cycles) {
                            Ok(()) => {
                                let _ = write!(
                                line,
                                "M{}@{:04x}:{:02x}{:02x}{:02x}{:02x}{:02x}{:02x} {:02x}{:02x}{:02x}{:02x}",
                                m_num,
                                pa,
                                tmp[0],
                                tmp[1],
                                tmp[2],
                                tmp[3],
                                tmp[4],
                                tmp[5],
                                tmp[16],
                                tmp[17],
                                tmp[18],
                                tmp[19]
                            );
                            }
                            Err((tag, n, b0)) => {
                                let _ = write!(
                                    line,
                                    "M{}@{:04x}:err({} n={} {:02x})",
                                    m_num, pa, tag, n, b0
                                );
                            }
                        }
                        report(6, line.as_str());
                    }
                    bl_exit_bootloader(mp, bit_cycles);
                    Timer::after_millis(10).await;
                    pin_mode_output(mp, false);
                    continue;
                }
            };

            match job {
                Am32ParamJob::Read { .. } => {
                    let mut l1: String<64> = String::new();
                    let _ = write!(
                        l1,
                        "AM32 M{}: id={:02x}{:02x}@{:04x} v{}.{} ev={} dir={} bi={}",
                        m_num,
                        info[4],
                        info[5],
                        eeprom_addr,
                        eeprom[EEPROM_OFF_FW_MAJOR],
                        eeprom[EEPROM_OFF_FW_MINOR],
                        eeprom[EEPROM_OFF_VERSION],
                        eeprom[EEPROM_OFF_DIR_REVERSED],
                        eeprom[EEPROM_OFF_BI_DIRECTION]
                    );
                    report(6, l1.as_str());

                    let mut l2: String<64> = String::new();
                    let _ = write!(
                        l2,
                        "AM32 M{}: poles={} pwm={} pwr={} sine={} brk={} beep={}",
                        m_num,
                        eeprom[EEPROM_OFF_MOTOR_POLES],
                        eeprom[EEPROM_OFF_PWM_FREQ],
                        eeprom[EEPROM_OFF_STARTUP_POWER],
                        eeprom[EEPROM_OFF_USE_SINE_START],
                        eeprom[EEPROM_OFF_BRAKE_ON_STOP],
                        eeprom[EEPROM_OFF_BEEP_VOLUME]
                    );
                    report(6, l2.as_str());
                }
                Am32ParamJob::Write { offset, value, .. } => {
                    let off = offset as usize;
                    if !(5..AM32_EEPROM_LEN).contains(&off) {
                        let mut line: String<64> = String::new();
                        let _ = write!(line, "AM32 M{}: rejected offset {}", m_num, off);
                        report(4, line.as_str());
                        bl_exit_bootloader(mp, bit_cycles);
                        Timer::after_millis(10).await;
                        pin_mode_output(mp, false);
                        continue;
                    }
                    let old_val = eeprom[off];
                    let new_val = match value {
                        Some(v) => v,
                        None => u8::from(old_val == 0),
                    };

                    if old_val == new_val {
                        let mut line: String<64> = String::new();
                        let _ = write!(
                            line,
                            "AM32 M{}: off={} already {} (no write)",
                            m_num, off, old_val
                        );
                        report(6, line.as_str());
                    } else {
                        eeprom[off] = new_val;
                        let mut readback = [0u8; AM32_EEPROM_LEN];
                        let first_ok = bl_write_flash(mp, eeprom_addr, &eeprom, bit_cycles)
                            && bl_read_flash(mp, eeprom_addr, &mut readback, bit_cycles).is_ok()
                            && readback == eeprom;
                        let verified = first_ok
                            || (bl_erase_page(mp, eeprom_addr, bit_cycles)
                                && bl_write_flash(mp, eeprom_addr, &eeprom, bit_cycles)
                                && bl_read_flash(mp, eeprom_addr, &mut readback, bit_cycles)
                                    .is_ok()
                                && readback == eeprom);

                        let mut line: String<64> = String::new();
                        if verified {
                            let _ = write!(
                                line,
                                "AM32 M{}: off={} {}->{} verified OK",
                                m_num, off, old_val, new_val
                            );
                            report(6, line.as_str());
                        } else {
                            let _ = write!(
                                line,
                                "AM32 M{}: off={} write/verify FAILED (got {})",
                                m_num, off, readback[off]
                            );
                            report(4, line.as_str());
                        }
                    }
                }
            }

            // 当前电调读写完毕立刻跳回 AM32 主程序并拉低引脚，防止等待超时
            bl_exit_bootloader(mp, bit_cycles);
            Timer::after_millis(10).await;
            pin_mode_output(mp, false);
        }

        // 3. 等待全部电调完成复位初始化，再恢复 TIM5 DShot/PWM 输出并释放 P1
        Timer::after_millis(250).await;
        restore_all_pins(&saved_pins);
        request_passthrough(false);
        report(6, "AM32 EEPROM: done, DShot resumed");
    }
}
#[cfg(feature = "stm32h743")]
pub use hw::*;
