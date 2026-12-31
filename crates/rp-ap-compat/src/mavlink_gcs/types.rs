//! GCS 协议扩展的消息结构体定义。

use super::RUSTPILOT_CAPABILITIES;

// AUTOPILOT_VERSION (msg 148, CRC_EXTRA=178, 60B 基础 + 18B uid2 = 78B)
/// `AUTOPILOT_VERSION` (msg 148) 载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct AutopilotVersion {
    pub capabilities: u64,
    pub flight_sw_version: u32,
    pub middleware_sw_version: u32,
    pub os_sw_version: u32,
    pub board_version: u32,
    pub flight_custom_version: [u8; 8],
    pub middleware_custom_version: [u8; 8],
    pub os_custom_version: [u8; 8],
    pub vendor_id: u16,
    pub product_id: u16,
    pub uid: u64,
    /// MAVLink v2 扩展字段 `uid2[18]`（全零时自动尾零截断至基础 60 字节内）
    pub uid2: [u8; 18],
}

impl AutopilotVersion {
    /// 构造标准 RustPilot 固件版本描述（ArduPilot 版本编码格式：`major<<24 | minor<<16 | patch<<8 | type`）
    pub const fn rustpilot(
        major: u8,
        minor: u8,
        patch: u8,
        vendor_id: u16,
        product_id: u16,
        uid: u64,
    ) -> Self {
        let sw = ((major as u32) << 24) | ((minor as u32) << 16) | ((patch as u32) << 8) | 255; // FIRMWARE_VERSION_TYPE_OFFICIAL
        Self {
            capabilities: RUSTPILOT_CAPABILITIES,
            flight_sw_version: sw,
            middleware_sw_version: sw,
            os_sw_version: 0,
            board_version: 0,
            flight_custom_version: *b"rustpilo",
            middleware_custom_version: [0u8; 8],
            os_custom_version: [0u8; 8],
            vendor_id,
            product_id,
            uid,
            uid2: [0u8; 18],
        }
    }

    /// 填充 ArduPilot 标准板型 `APJ_BOARD_ID`（置于 `board_version` 高 16 位）与 96-bit MCU `uid2`
    pub const fn with_board_and_uid2(
        mut self,
        apj_board_id: u16,
        uid_words: (u32, u32, u32),
    ) -> Self {
        self.board_version = (apj_board_id as u32) << 16;
        let b0 = uid_words.0.to_le_bytes();
        let b1 = uid_words.1.to_le_bytes();
        let b2 = uid_words.2.to_le_bytes();
        self.uid2[0] = b0[0];
        self.uid2[1] = b0[1];
        self.uid2[2] = b0[2];
        self.uid2[3] = b0[3];
        self.uid2[4] = b1[0];
        self.uid2[5] = b1[1];
        self.uid2[6] = b1[2];
        self.uid2[7] = b1[3];
        self.uid2[8] = b2[0];
        self.uid2[9] = b2[1];
        self.uid2[10] = b2[2];
        self.uid2[11] = b2[3];
        self
    }
}

// GLOBAL_POSITION_INT (msg 33, CRC_EXTRA=104, 28B)
/// `GLOBAL_POSITION_INT` (msg 33) 载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct GlobalPositionInt {
    pub time_boot_ms: u32,
    /// 纬度（degE7）
    pub lat: i32,
    /// 经度（degE7）
    pub lon: i32,
    /// 海拔高度 MSL（mm）
    pub alt: i32,
    /// 相对起飞点高度 AGL（mm）
    pub relative_alt: i32,
    /// 北向速度（cm/s）
    pub vx: i16,
    /// 东向速度（cm/s）
    pub vy: i16,
    /// 地向速度（cm/s）
    pub vz: i16,
    /// 航向角（cdeg = 0.01 deg，0..=35999，`u16::MAX` 表示未知）
    pub hdg: u16,
}

// VFR_HUD (msg 74, CRC_EXTRA=20, 20B)
/// `VFR_HUD` (msg 74) 载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct VfrHud {
    /// 指示空速（m/s）
    pub airspeed: f32,
    /// 地速（m/s）
    pub groundspeed: f32,
    /// 海拔高度 MSL（m）
    pub alt: f32,
    /// 爬升率（m/s）
    pub climb: f32,
    /// 航向（deg，0..=360）
    pub heading: i16,
    /// 油门百分比（0..=100）
    pub throttle: u16,
}

// GPS_RAW_INT (msg 24, CRC_EXTRA=24, 30B base)
/// `GPS_RAW_INT` (msg 24) 基础 30 字节载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct GpsRawInt {
    pub time_usec: u64,
    /// 纬度（degE7）
    pub lat: i32,
    /// 经度（degE7）
    pub lon: i32,
    /// 海拔高度 MSL（mm）
    pub alt: i32,
    /// 水平精度因子 HDOP * 100（`u16::MAX` 表示未知）
    pub eph: u16,
    /// 垂直精度因子 VDOP * 100（`u16::MAX` 表示未知）
    pub epv: u16,
    /// 地速（cm/s，`u16::MAX` 表示未知）
    pub vel: u16,
    /// 航迹角 COG（cdeg，`u16::MAX` 表示未知）
    pub cog: u16,
    /// 定位类型（`GPS_FIX_TYPE_*`）
    pub fix_type: u8,
    /// 可见卫星数（`u8::MAX` 表示未知）
    pub satellites_visible: u8,
}

// RC_CHANNELS (msg 65, CRC_EXTRA=118, 42B)
/// `RC_CHANNELS` (msg 65) 42 字节载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RcChannels {
    pub time_boot_ms: u32,
    /// 18 路遥控通道 PWM 值（µs，`u16::MAX` 表示未使用）
    pub chan_raw: [u16; 18],
    /// 有效通道数量
    pub chancount: u8,
    /// 接收机信号强度（0..=100 或 0..=254，255 表示未知）
    pub rssi: u8,
}

// EKF_STATUS_REPORT (msg 193, CRC_EXTRA=71, 22B)
/// `EKF_STATUS_REPORT` (msg 193, `ardupilotmega.xml`) 22 字节基础载荷数据
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct EkfStatusReport {
    pub velocity_variance: f32,
    pub pos_horiz_variance: f32,
    pub pos_vert_variance: f32,
    pub compass_variance: f32,
    pub terrain_alt_variance: f32,
    /// `EKF_*` 状态位掩码
    pub flags: u16,
}

// SET_MODE (msg 11, CRC_EXTRA=89, 6B)
/// 解码后的 `SET_MODE` (msg 11)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct SetMode {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub custom_mode: u32,
    pub target_system: u8,
    pub base_mode: u8,
}

// PARAM_REQUEST_READ (msg 20, CRC_EXTRA=214, 20B)
/// 解码后的 `PARAM_REQUEST_READ` (msg 20)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ParamRequestRead {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    /// 参数索引（`-1` 表示按 `param_id` 名称查找）
    pub param_index: i16,
    pub target_system: u8,
    pub target_component: u8,
    pub param_id: [u8; 16],
    pub param_id_len: usize,
}

impl ParamRequestRead {
    /// 返回不含尾部 NUL 的参数名字节切片
    pub fn param_id_bytes(&self) -> &[u8] {
        &self.param_id[..self.param_id_len]
    }

    /// 尝试以 UTF-8/ASCII 字符串切片返回参数名
    pub fn param_id_str(&self) -> Option<&str> {
        core::str::from_utf8(self.param_id_bytes()).ok()
    }
}

// Mission Protocol (v2 INT): 42 / 43 / 44 / 45 / 47 / 51 / 73
/// `MISSION_REQUEST_LIST` (msg 43, CRC_EXTRA=132, 2B 基础 + 1B `mission_type`)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MissionRequestList {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
}

/// `MISSION_COUNT` (msg 44, CRC_EXTRA=221, 4B 基础 + 1B `mission_type`)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MissionCount {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub count: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
}

/// `MISSION_CLEAR_ALL` (msg 45, CRC_EXTRA=232, 2B 基础 + 1B `mission_type`)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MissionClearAll {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
}

/// `MISSION_REQUEST_INT` (msg 51, CRC_EXTRA=196, 4B 基础 + 1B `mission_type`)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MissionRequestInt {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub seq: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub mission_type: u8,
}

/// `MISSION_ITEM_INT` (msg 73, CRC_EXTRA=38, 37B 基础 + 1B `mission_type` = 38B)
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct MissionItemInt {
    pub src_sys_id: u8,
    pub src_comp_id: u8,
    pub param1: f32,
    pub param2: f32,
    pub param3: f32,
    pub param4: f32,
    /// 纬度（degE7）或局部 X（m * 1e4）
    pub x: i32,
    /// 经度（degE7）或局部 Y（m * 1e4）
    pub y: i32,
    /// 高度（m）
    pub z: f32,
    pub seq: u16,
    pub command: u16,
    pub target_system: u8,
    pub target_component: u8,
    pub frame: u8,
    pub current: u8,
    pub autocontinue: u8,
    pub mission_type: u8,
}

/// `MISSION_ACK` (msg 47, CRC_EXTRA=153, 3B 基础 + 1B `mission_type`)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct MissionAck {
    pub target_system: u8,
    pub target_component: u8,
    pub ack_type: u8,
    pub mission_type: u8,
}

// v0.4 供电遥测、磁罗盘校准进度/报告与高层命令解析
/// `POWER_STATUS` (msg 125, CRC_EXTRA=203, 6B) 供电轨遥测数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct PowerStatus {
    /// 5V 飞控核心供电轨电压（mV）
    pub vcc_mv: u16,
    /// 舵机电源轨电压（mV）
    pub vservo_mv: u16,
    /// `MAV_POWER_STATUS_*` 供电状态位掩码
    pub flags: u16,
}

/// `MAG_CAL_PROGRESS` (msg 191, CRC_EXTRA=92, 27B) 磁罗盘校准实时进度
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct MagCalProgress {
    pub direction_x: f32,
    pub direction_y: f32,
    pub direction_z: f32,
    pub compass_id: u8,
    pub cal_mask: u8,
    pub cal_status: u8,
    pub attempt: u8,
    pub completion_pct: u8,
    pub completion_mask: [u8; 10],
}

/// `MAG_CAL_REPORT` (msg 192, CRC_EXTRA=36, 44B 基础载荷) 磁罗盘校准结果报告
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct MagCalReport {
    pub fitness: f32,
    pub ofs_x: f32,
    pub ofs_y: f32,
    pub ofs_z: f32,
    pub diag_x: f32,
    pub diag_y: f32,
    pub diag_z: f32,
    pub offdiag_x: f32,
    pub offdiag_y: f32,
    pub offdiag_z: f32,
    pub compass_id: u8,
    pub cal_mask: u8,
    pub cal_status: u8,
    pub autosaved: u8,
}
