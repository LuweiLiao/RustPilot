//! 纯 `no_std` MSP DisplayPort OSD 渲染器（零堆分配，兼容 DJI O3 / Walksnail / HDZero）。
//!
//! 编码标准 MSP v1 帧（`$M< <len> <cmd=182> <payload...> <xor_crc>`）用于 `MSP_DISPLAYPORT (182)`，
//! 支持全部核心子命令：
//! - `HEARTBEAT (0)`
//! - `RELEASE (1)`
//! - `CLEAR_SCREEN (2)`
//! - `WRITE_STRING (3, row, col, attr, text)`
//! - `DRAW_SCREEN (4)`
//! - `OPTIONS (5, font, mode)`

mod canvas;
mod displayport;
#[cfg(test)]
mod tests;
mod text;

pub use canvas::{render_displayport_frame, OsdCanvas, OsdTelemetry};
pub use displayport::{
    encode_dp_clear_screen, encode_dp_draw_screen, encode_dp_heartbeat, encode_dp_options,
    encode_dp_release, encode_dp_write_string, encode_msp_v1_frame, msp_v1_checksum,
};

/// MSP v1 帧魔数前导（飞控发往图传/OSD 端）
pub const MSP_V1_HEADER: [u8; 3] = *b"$M<";

/// MSP DisplayPort 指令 ID（Betaflight / ArduPilot / DJI O3 / Walksnail / HDZero）
pub const MSP_DISPLAYPORT: u8 = 182;

/// DisplayPort 子命令码
pub const DP_SUBCMD_HEARTBEAT: u8 = 0;

pub const DP_SUBCMD_RELEASE: u8 = 1;

pub const DP_SUBCMD_CLEAR_SCREEN: u8 = 2;

pub const DP_SUBCMD_WRITE_STRING: u8 = 3;

pub const DP_SUBCMD_DRAW_SCREEN: u8 = 4;

pub const DP_SUBCMD_OPTIONS: u8 = 5;

/// 默认兼容画布尺寸（30 列 x 16 行，兼容 SD 与 HD DisplayPort 眼镜）
pub const OSD_DEFAULT_COLS: u8 = 30;

pub const OSD_DEFAULT_ROWS: u8 = 16;

/// `OPTIONS` 模式常量
pub const DP_OPTION_SD_30X16: u8 = 0;

pub const DP_OPTION_HD_50X18: u8 = 1;

pub const DP_OPTION_HD_30X16: u8 = 2;

pub const DP_OPTION_HD_60X22: u8 = 3;

/// DisplayPort 字符串属性标志
pub const DP_ATTR_NORMAL: u8 = 0;

pub const DP_ATTR_BLINK: u8 = 1 << 7;
