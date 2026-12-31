//! AM32 EEPROM 参数任务：请求类型与完整的读/写流程。

#[cfg(feature = "stm32h743")]
use core::fmt::Write as FmtWrite;

#[cfg(feature = "stm32h743")]
use embassy_stm32::pac;
#[cfg(feature = "stm32h743")]
use embassy_time::{Instant, Timer};
#[cfg(feature = "stm32h743")]
use heapless::String;

#[cfg(feature = "stm32h743")]
use super::{
    bootloader::{
        bl_connect, bl_erase_page, bl_exit_bootloader, bl_read_flash, bl_read_flash_slice,
        bl_write_flash,
    },
    eeprom::{
        read_verified_eeprom, AM32_EEPROM_LEN, EEPROM_OFF_BEEP_VOLUME, EEPROM_OFF_BI_DIRECTION,
        EEPROM_OFF_BRAKE_ON_STOP, EEPROM_OFF_DIR_REVERSED, EEPROM_OFF_FW_MAJOR,
        EEPROM_OFF_FW_MINOR, EEPROM_OFF_MOTOR_POLES, EEPROM_OFF_PWM_FREQ, EEPROM_OFF_STARTUP_POWER,
        EEPROM_OFF_USE_SINE_START, EEPROM_OFF_VERSION,
    },
    hw::{
        cyccnt, enable_dwt_cyccnt, pin_mode_input_pull, pin_mode_input_pullup, pin_mode_output,
        pin_read, restore_all_pins, save_all_pins, spin_until, BIT_CYCLES, MOTOR_PINS,
    },
    uart::probe_rx_edges,
};

/// AM32 EEPROM 参数配置任务请求。
#[derive(Copy, Clone, Debug)]
#[cfg_attr(not(feature = "stm32h743"), derive(PartialEq, Eq))]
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

#[cfg(feature = "stm32h743")]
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
                            && bl_read_flash(mp, eeprom_addr, &mut readback, bit_cycles).is_ok()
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
