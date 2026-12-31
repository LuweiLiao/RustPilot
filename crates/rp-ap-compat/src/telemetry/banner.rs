//! 连接时的启动横幅（STATUSTEXT）。

use super::oneshot::send;
use super::TelemetryBoardInfo;
use crate::mavlink_ext::MAV_SEVERITY_INFO;
use core::fmt;
use core::fmt::Write;
use rp_params::CoreParams;

struct FmtBuf {
    bytes: [u8; 50],
    len: usize,
}

impl FmtBuf {
    fn new() -> Self {
        Self {
            bytes: [0; 50],
            len: 0,
        }
    }
    fn clear(&mut self) {
        self.len = 0;
    }
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("")
    }
}

impl Write for FmtBuf {
    fn write_str(&mut self, value: &str) -> fmt::Result {
        let bytes = value.as_bytes();
        if self.len + bytes.len() > self.bytes.len() {
            return Err(fmt::Error);
        }
        self.bytes[self.len..self.len + bytes.len()].copy_from_slice(bytes);
        self.len += bytes.len();
        Ok(())
    }
}

pub const fn frame_class_banner(frame_class: u8) -> &'static str {
    match frame_class {
        1 => "QUAD/X",
        2 => "HEXA/X",
        3 => "OCTA/X",
        4 => "OCTAQUAD",
        5 => "Y6",
        7 => "TRI/TILT",
        10 => "PLANE",
        11 => "ROVER",
        12 => "BOAT",
        13 => "SUB",
        14 => "HELI",
        15 => "QUADPLANE",
        _ => "CUSTOM",
    }
}

pub fn emit_ardupilot_banner<F: FnMut(&[u8])>(
    board: &TelemetryBoardInfo,
    params: &CoreParams,
    sys_id: u8,
    seq: &mut u8,
    mut emit: F,
) {
    let mut out = [0u8; 280];
    let mut line = FmtBuf::new();
    let mut emit_text = |text: &str| {
        let n = crate::mavlink_ext::encode_statustext(
            sys_id,
            1,
            *seq,
            MAV_SEVERITY_INFO,
            text,
            &mut out,
        );
        send(seq, &mut emit, &out, n);
    };
    emit_text(board.fw_banner);
    emit_text(board.platform_banner);
    line.clear();
    let _ = write!(
        line,
        "{} {:08X} {:08X} {:08X}",
        board.board_name, board.uid_words.0, board.uid_words.1, board.uid_words.2
    );
    emit_text(line.as_str());
    line.clear();
    let rate = if board.renode_sim {
        "P1=200Hz P2=100Hz ESKF"
    } else {
        "P1=4kHz P2=500Hz ESKF"
    };
    let _ = write!(
        line,
        "Frame: {} | {}",
        frame_class_banner(params.frame_class),
        rate
    );
    emit_text(line.as_str());
    emit_text("RCOut: PWM400:1-4 PWM50:5-8");
    line.clear();
    let _ = write!(
        line,
        "IMU0:{} IMU1:{} IMU2:{}",
        if board.icm42688_ok {
            "ICM42688P"
        } else {
            "NONE"
        },
        if board.icm20689_1_ok {
            "ICM20689"
        } else {
            "NONE"
        },
        if board.icm20689_2_ok {
            "ICM20689"
        } else {
            "NONE"
        }
    );
    emit_text(line.as_str());
    let baro_count = board.baro1_ok as u8 + board.baro2_ok as u8;
    let mag = if board.rm3100_spi1_ok {
        "RM3100(SPI1)"
    } else if board.rm3100_spi2_ok {
        "RM3100(SPI2)"
    } else if board.i2c_mag_kind == 1 {
        "IST8310(I2C3)"
    } else if board.i2c_mag_kind == 2 {
        "QMC5883L(I2C3)"
    } else {
        "NONE"
    };
    line.clear();
    let _ = write!(
        line,
        "BARO:{}xMS5611 MAG:{} FRAM:{}",
        baro_count,
        mag,
        if board.fram_ok { "32KiB" } else { "ERR" }
    );
    emit_text(line.as_str());
    emit_text(if board.sd_card_ok {
        "SD: FAT32 /APM/LOGS/00000000.BIN"
    } else if board.renode_sim {
        "SD: RAM Blackbox (Renode STM32H743 Co-Sim)"
    } else {
        "SD: Initializing SDMMC1 FAT32..."
    });
}
