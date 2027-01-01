//! 原生 ArduPilot DataFlash `.bin` 编码器（纯 `no_std`，零堆分配）。
//!
//! 兼容 Mission Planner / PlotJuggler / pymavlink `DFReader` / `replay-bench`，
//! 覆盖自描述头 `FMT` 以及 `PARM` / `ATT` / `IMU` / `RCOU` / `BARO` / `MAG` / `MSG` /
//! `GPS` / `MODE` / `EV` / `VIBE` / `XKF1` 共 13 种标准记录格式；
//! 另有扩展记录 `ISBH` / `ISBD` / `RPKI` / `RPKO`（见 `DF_EXTENDED_FMTS`）。

mod encode;
mod ext;
mod spec;
#[cfg(test)]
mod tests;

pub use encode::{
    df_encode_att, df_encode_baro, df_encode_ev, df_encode_fmt, df_encode_fmt_spec, df_encode_gps,
    df_encode_imu, df_encode_mag, df_encode_mode, df_encode_msg, df_encode_parm, df_encode_rcou,
    df_encode_vibe, df_encode_xkf1, df_format_char_size, df_format_total_len,
};
pub use ext::*;
pub use spec::{
    DfFmtSpec, DF_EV_ARMED, DF_EV_AUTO_ARMED, DF_EV_DISARMED, DF_EV_EKF_ALT_RESET,
    DF_EV_LAND_COMPLETE, DF_EV_LAND_COMPLETE_MAYBE, DF_EV_NOT_LANDED, DF_EV_SET_HOME, DF_HEAD1,
    DF_HEAD2, DF_LEN_ATT, DF_LEN_BARO, DF_LEN_EV, DF_LEN_FMT, DF_LEN_GPS, DF_LEN_IMU, DF_LEN_MAG,
    DF_LEN_MODE, DF_LEN_MSG, DF_LEN_PARM, DF_LEN_RCOU, DF_LEN_VIBE, DF_LEN_XKF1, DF_MSG_ATT,
    DF_MSG_BARO, DF_MSG_EV, DF_MSG_FMT, DF_MSG_GPS, DF_MSG_IMU, DF_MSG_MAG, DF_MSG_MODE,
    DF_MSG_MSG, DF_MSG_PARM, DF_MSG_RCOU, DF_MSG_VIBE, DF_MSG_XKF1, DF_STANDARD_FMTS,
};
