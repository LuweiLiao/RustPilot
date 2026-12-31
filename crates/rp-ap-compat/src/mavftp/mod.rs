//! 纯 `no_std` MAVLink FTP (`MAVFTP`) 服务端状态机（零堆分配）。
//!
//! 严格对齐官方 MAVLink `FILE_TRANSFER_PROTOCOL` (msg 110) 子协议及 ArduPilot `GCS_FTP.cpp`：
//! - 12 字节头：`seq_number(u16), session(u8), opcode(u8), size(u8), req_opcode(u8),
//!   burst_complete(u8), padding(u8), offset(u32)` + 至多 239 字节数据
//! - `reply.seq_number = req.seq_number.wrapping_add(1)`（匹配 Mission Planner / QGC / MAVProxy）
//! - `ListDirectory (3)` 输出标准 `D<dir>\0` / `F<name>\t<size>\0` 条目格式
//! - 支持 `TerminateSession (1)`、`ResetSessions (2)`、`ListDirectory (3)`、
//!   `OpenFileRO (4)`、`ReadFile (5)`、`CreateFile (6)`、`WriteFile (7)`、`RemoveFile (8)`、
//!   `OpenFileWO (11)`、`TruncateFile (12)`、`CalcFileCRC32 (14)`、`BurstReadFile (15)`

mod protocol;
mod server;
#[cfg(test)]
mod tests;
mod vfs;

pub use protocol::{
    FtpPacket, FTP_OP_ACK, FTP_OP_BURST_READ_FILE, FTP_OP_CALC_FILE_CRC32, FTP_OP_CREATE_DIRECTORY,
    FTP_OP_CREATE_FILE, FTP_OP_LIST_DIRECTORY, FTP_OP_NAK, FTP_OP_NONE, FTP_OP_OPEN_FILE_RO,
    FTP_OP_OPEN_FILE_WO, FTP_OP_READ_FILE, FTP_OP_REMOVE_DIRECTORY, FTP_OP_REMOVE_FILE,
    FTP_OP_RENAME, FTP_OP_RESET_SESSIONS, FTP_OP_TERMINATE_SESSION, FTP_OP_TRUNCATE_FILE,
    FTP_OP_WRITE_FILE, MAV_FTP_HEADER_LEN, MAV_FTP_MAX_DATA_LEN, MAV_FTP_PAYLOAD_LEN,
};
pub use server::MavFtpServer;
pub use vfs::{DirEntry, FtpError, VirtualFs};
