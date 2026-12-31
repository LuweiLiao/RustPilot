//! 板载 I2C3 磁罗盘（IST8310 @ 0x0E / QMC5883L @ 0x0D，50 Hz）与多来源磁数据仲裁。

use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};

use embassy_stm32::i2c::I2c;
use embassy_stm32::mode::Blocking;
use embassy_time::{Instant, Timer};
use rp_drivers::ext_sensors::{ist8310, qmc5883l};
use rp_drivers::SensorRotation;

use super::COMPASS_I2C_KIND;
use crate::rt_loop;

static EXT_MAG_SOURCE: AtomicU8 = AtomicU8::new(0);
static EXT_MAG_TIMESTAMP_US: AtomicU32 = AtomicU32::new(0);

/// 外部磁罗盘优先级 Can > I2C3 > SPI2，旧数据超过 1 秒后允许低优先级源接管。
pub(super) fn publish_ext_mag_priority(
    source: u8,
    mag_ut: [f32; 3],
    mag_mgauss: [i16; 3],
    timestamp_us: u64,
) {
    let old_source = EXT_MAG_SOURCE.load(Ordering::Acquire);
    let old_ts = EXT_MAG_TIMESTAMP_US.load(Ordering::Acquire);
    let age_us = (timestamp_us as u32).wrapping_sub(old_ts);
    if old_source != 0 && age_us < 1_000_000 && source < old_source {
        return;
    }
    EXT_MAG_SOURCE.store(source, Ordering::Release);
    EXT_MAG_TIMESTAMP_US.store(timestamp_us as u32, Ordering::Release);
    rt_loop::publish_ext_mag(mag_ut, mag_mgauss, timestamp_us);
}

#[derive(Copy, Clone, PartialEq, Eq)]
pub enum I2cCompassKind {
    None,
    Ist8310,
    Qmc5883l,
}

impl I2cCompassKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::None => "NONE",
            Self::Ist8310 => "IST8310@0x0E",
            Self::Qmc5883l => "QMC5883L@0x0D",
        }
    }
}

pub fn probe_i2c_compass(
    i2c: &mut I2c<'static, Blocking, embassy_stm32::i2c::Master>,
) -> I2cCompassKind {
    // 1. 探测 CUAV X7+ 板载默认 IST8310 (0x0E, WHO_AM_I = 0x10)
    let mut id = [0u8; 1];
    if i2c
        .blocking_write_read(ist8310::I2C_ADDR, &[ist8310::REG_WAI], &mut id)
        .is_ok()
        && id[0] == ist8310::WHO_AM_I_EXPECTED
    {
        for cmd in ist8310::INIT_SEQ {
            let _ = i2c.blocking_write(ist8310::I2C_ADDR, &[cmd.reg, cmd.val]);
        }
        COMPASS_I2C_KIND.store(1, Ordering::Relaxed);
        return I2cCompassKind::Ist8310;
    }

    // 2. 备选探测 QMC5883L (0x0D, CHIP_ID = 0xFF)
    if i2c
        .blocking_write_read(qmc5883l::I2C_ADDR, &[qmc5883l::REG_CHIP_ID], &mut id)
        .is_ok()
        && id[0] == qmc5883l::CHIP_ID_EXPECTED
    {
        for cmd in qmc5883l::INIT_SEQ_8G_100HZ {
            let _ = i2c.blocking_write(qmc5883l::I2C_ADDR, &[cmd.reg, cmd.val]);
        }
        COMPASS_I2C_KIND.store(2, Ordering::Relaxed);
        return I2cCompassKind::Qmc5883l;
    }

    COMPASS_I2C_KIND.store(0, Ordering::Relaxed);
    I2cCompassKind::None
}

#[embassy_executor::task]
pub async fn i2c3_compass_task(
    mut i2c: I2c<'static, Blocking, embassy_stm32::i2c::Master>,
    kind: I2cCompassKind,
) {
    if kind == I2cCompassKind::None {
        core::future::pending::<()>().await;
    }
    let mut raw6 = [0u8; 6];
    loop {
        match kind {
            I2cCompassKind::Ist8310 => {
                // 触发单次采样后等待 12 ms 读出（50 Hz 周期）
                let _ = i2c.blocking_write(
                    ist8310::I2C_ADDR,
                    &[ist8310::REG_CNTL1, ist8310::CNTL1_MODE_SINGLE],
                );
                Timer::after_millis(12).await;
                if i2c
                    .blocking_write_read(ist8310::I2C_ADDR, &[ist8310::REG_DATAXL], &mut raw6)
                    .is_ok()
                {
                    let ut = ist8310::parse_raw_6_ut(&raw6, SensorRotation::Roll180Yaw90);
                    let mg = ist8310::parse_raw_6_mgauss(&raw6, SensorRotation::Roll180Yaw90);
                    publish_ext_mag_priority(
                        2,
                        ut,
                        [mg[0] as i16, mg[1] as i16, mg[2] as i16],
                        Instant::now().as_micros(),
                    );
                }
                Timer::after_millis(8).await;
            }
            I2cCompassKind::Qmc5883l => {
                if i2c
                    .blocking_write_read(qmc5883l::I2C_ADDR, &[qmc5883l::REG_DATA_X_LSB], &mut raw6)
                    .is_ok()
                {
                    let ut = qmc5883l::parse_raw_6_ut(
                        &raw6,
                        qmc5883l::Qmc5883lRange::Gauss8,
                        SensorRotation::None,
                    );
                    let mg = qmc5883l::parse_raw_6_mgauss(
                        &raw6,
                        qmc5883l::Qmc5883lRange::Gauss8,
                        SensorRotation::None,
                    );
                    publish_ext_mag_priority(
                        2,
                        ut,
                        [mg[0] as i16, mg[1] as i16, mg[2] as i16],
                        Instant::now().as_micros(),
                    );
                }
                Timer::after_millis(20).await;
            }
            I2cCompassKind::None => break,
        }
    }
}
