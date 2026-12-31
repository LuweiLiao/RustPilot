//! MAVLink 坐标系与任务指令常量。

// --- MAVLink 坐标系常量 ---
pub const MAV_FRAME_GLOBAL: u8 = 0;
pub const MAV_FRAME_LOCAL_NED: u8 = 1;
pub const MAV_FRAME_GLOBAL_RELATIVE_ALT: u8 = 3;

// --- MAVLink 任务指令常量（对齐 ArduPilot Mission Planner / QGC） ---
pub const MAV_CMD_NAV_WAYPOINT: u16 = 16;
pub const MAV_CMD_NAV_LOITER_UNLIM: u16 = 17;
pub const MAV_CMD_NAV_LOITER_TURNS: u16 = 18;
pub const MAV_CMD_NAV_LOITER_TIME: u16 = 19;
pub const MAV_CMD_NAV_RETURN_TO_LAUNCH: u16 = 20;
pub const MAV_CMD_NAV_LAND: u16 = 21;
pub const MAV_CMD_NAV_TAKEOFF: u16 = 22;
pub const MAV_CMD_DO_JUMP: u16 = 177;
pub const MAV_CMD_DO_SET_SERVO: u16 = 183;
pub const MAV_CMD_DO_VTOL_TRANSITION: u16 = 3000;
