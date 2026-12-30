#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 双层参数系统：SI 强类型内核 + ArduPilot 兼容命名/单位映射层。
//!
//! - 地面站看到标准 ≤16 字节 ArduPilot 参数名及惯用单位（如 `WPNAV_SPEED` 为 cm/s）
//! - 飞控内核热路径直接读取强类型 SI 国际单位字段（零字符串查找、零堆分配）
//! - 内置 CRC32 校验帧格式，供内部 Flash A/B 双区与 FRAM 掉电安全持久化

pub mod journal;

/// ArduPilot `AP_HAL::Device::DeviceId` 24-bit 传感器硬件标识（HWID / DEVID）编解码工具。
///
/// 位域与官方 `libraries/AP_HAL/Device.h`、`Tools/scripts/decode_devid.py` 及 Mission Planner 严格一致：
/// - `bits  0..=2`：`bus_type`（`1=I2C`, `2=SPI`, `3=UAVCAN/DroneCAN`, `4=SITL`, `5=SERIAL`）
/// - `bits  3..=7`：`bus`（物理总线编号 `0..=31`）
/// - `bits 8..=15`：`address`（I2C 7-bit 地址或 SPI 片选/实例序号 `0..=255`）
/// - `bits 16..=23`：`devtype`（ArduPilot 官方驱动芯片类型枚举，如 `0x34=ICM42688`, `0x11=RM3100`, `0x0B=MS5611`）
pub mod devid {
    pub const BUS_TYPE_UNKNOWN: u8 = 0;
    pub const BUS_TYPE_I2C: u8 = 1;
    pub const BUS_TYPE_SPI: u8 = 2;
    pub const BUS_TYPE_UAVCAN: u8 = 3;
    pub const BUS_TYPE_SITL: u8 = 4;
    pub const BUS_TYPE_SERIAL: u8 = 5;

    /// ArduPilot 官方 `APJ_BOARD_ID`（`Tools/AP_Bootloader/board_types.txt`）
    pub const AP_HW_CUAV_X7_PRO: u16 = 1010;

    /// ArduPilot 官方 IMU `DEVTYPE_INS_*`（`AP_InertialSensor_Backend.h`）
    pub const DEVTYPE_INS_ICM20689: u8 = 0x28;
    pub const DEVTYPE_INS_ICM42688: u8 = 0x34;

    /// ArduPilot 官方罗盘 `DEVTYPE_*`（`AP_Compass_Backend.h`）
    pub const DEVTYPE_IST8310: u8 = 0x0A;
    pub const DEVTYPE_QMC5883L: u8 = 0x0D;
    pub const DEVTYPE_RM3100: u8 = 0x11;

    /// ArduPilot 官方气压计 `DEVTYPE_BARO_*`（`AP_Baro_Backend.h`）
    pub const DEVTYPE_BARO_MS5611: u8 = 0x0B;

    /// 组装 24-bit ArduPilot `DeviceId`（精确落在 IEEE-754 `f32` 无损整数范围内 `0..=16_777_215`）
    #[inline]
    pub const fn make_devid(bus_type: u8, bus: u8, address: u8, devtype: u8) -> u32 {
        ((bus_type as u32) & 0x07)
            | (((bus as u32) & 0x1F) << 3)
            | ((address as u32) << 8)
            | ((devtype as u32) << 16)
    }

    /// 拆解 24-bit ArduPilot `DeviceId` 为 `(bus_type, bus, address, devtype)`
    #[inline]
    pub const fn decode_devid(id: u32) -> (u8, u8, u8, u8) {
        (
            (id & 0x07) as u8,
            ((id >> 3) & 0x1F) as u8,
            ((id >> 8) & 0xFF) as u8,
            ((id >> 16) & 0xFF) as u8,
        )
    }
}

/// 参数描述元数据（同时供运行时表与 `tools/param-meta-gen` 生成 `apm.pdef.xml`）
#[derive(Copy, Clone, Debug)]
pub struct ParamMeta {
    /// ArduPilot 兼容参数名（最长 16 ASCII 字节）
    pub ap_name: &'static str,
    /// 参数分组名（用于 `apm.pdef.xml` 归类）
    pub group: &'static str,
    /// 参数说明文本
    pub description: &'static str,
    /// 地面站展示单位（如 `"cm/s"`, `"Hz"`, `""`）
    pub ap_units: &'static str,
    /// 地面站侧最小值
    pub min: f32,
    /// 地面站侧最大值
    pub max: f32,
    /// 地面站侧默认值
    pub default_ap: f32,
    /// 地面站数值乘以 `scale_to_si` 得到内核 SI 单位数值
    pub scale_to_si: f32,
}

impl ParamMeta {
    #[inline(always)]
    pub fn ap_to_si(&self, ap_val: f32) -> f32 {
        ap_val * self.scale_to_si
    }

    #[inline(always)]
    pub fn si_to_ap(&self, si_val: f32) -> f32 {
        if self.scale_to_si != 0.0 {
            si_val / self.scale_to_si
        } else {
            si_val
        }
    }
}

/// 飞控内核强类型 SI 参数快照（热路径直接 O(1) 内存读取，共 86 项 ArduPilot 兼容参数）
#[derive(Copy, Clone, Debug)]
pub struct CoreParams {
    // --- 0..20: 核心姿态/导航/滤波/构型/脚本/电池（严格保持既有字段与索引顺序） ---
    // --- 姿态与角速率内环 (ATC_*) ---
    pub roll_rate_kp: f32,
    pub roll_rate_ki: f32,
    pub roll_rate_kd: f32,
    pub pitch_rate_kp: f32,
    pub pitch_rate_ki: f32,
    pub pitch_rate_kd: f32,
    pub yaw_rate_kp: f32,
    pub roll_angle_kp: f32,
    pub pitch_angle_kp: f32,

    // --- 导航参数 (WPNAV_*)，内核统一使用 m/s 与 m ---
    pub wpnav_speed_mps: f32,
    pub wpnav_radius_m: f32,

    // --- 传感与滤波 (INS_*) ---
    pub gyro_lpf_hz: f32,
    pub harmonic_notch_enable: bool,

    // --- 机型与控制分配 (FRAME_* / ALLOC_*) ---
    pub frame_class: u8,
    pub alloc_mode: u8,

    // --- 纯 Rust 脚本沙箱配置 (SCR_*) ---
    pub scr_enable: bool,
    pub scr_heap_size: u32,
    pub scr_vm_i_count: u32,

    // --- 电池保护 (BATT_*) ---
    pub batt_low_volt: f32,
    pub batt_crt_volt: f32,

    // --- 20..25: 偏航角速率/角度与油门混控 (ATC_* / MOT_*) ---
    pub yaw_rate_ki: f32,
    pub yaw_rate_kd: f32,
    pub yaw_angle_kp: f32,
    pub atc_thr_mix_man: f32,
    pub mot_thst_hover: f32,

    // --- 25..35: 位置/高度/航线/返航/降落/悬停 (WPNAV_* / PSC_* / RTL_* / LAND_* / LOIT_*) ---
    pub wpnav_speed_up_mps: f32,
    pub wpnav_speed_dn_mps: f32,
    pub wpnav_accel_mps2: f32,
    pub psc_posz_p: f32,
    pub psc_velz_p: f32,
    pub psc_posxy_p: f32,
    pub psc_velxy_p: f32,
    pub rtl_alt_m: f32,
    pub land_speed_mps: f32,
    pub loit_speed_mps: f32,

    // --- 35..45: 固定翼 L1/TECS/空速与垂起 QuadPlane/VTOL (NAVL1_* / TECS_* / ARSPD_* / Q_*) ---
    pub navl1_period_s: f32,
    pub navl1_damping: f32,
    pub tecs_cruise_thr: f32,
    pub tecs_clmb_max_mps: f32,
    pub tecs_sink_max_mps: f32,
    pub arspd_fbw_min_mps: f32,
    pub arspd_fbw_max_mps: f32,
    pub q_enable: bool,
    pub q_transition_s: f32,
    pub q_assist_speed_mps: f32,

    // --- 45..51: 电子围栏与集结点 (FENCE_* / RALLY_*) ---
    pub fence_enable: bool,
    pub fence_type: u8,
    pub fence_action: u8,
    pub fence_alt_max_m: f32,
    pub fence_radius_m: f32,
    pub rally_limit_m: f32,

    // --- 51..58: 动态谐波陷波与 AHRS/EKF3 (INS_HNTCH_* / AHRS_* / EK3_*) ---
    pub ins_hntch_freq_hz: f32,
    pub ins_hntch_bw_hz: f32,
    pub ins_hntch_hmncs: u8,
    pub ins_hntch_att_db: f32,
    pub ahrs_trim_x_rad: f32,
    pub ahrs_trim_y_rad: f32,
    pub ek3_enable: bool,

    // --- 58..64: 外设 / 遥控 / GPS / CAN / 安全门禁 ---
    pub frame_type: u8,
    pub rc_protocols: u16,
    pub gps_type: u8,
    pub can_p1_driver: u8,
    pub fs_thr_enable: u8,
    pub arming_check: u32,

    // --- 64..79: 传感器校准参数（FRAM 掉电持久化） ---
    pub ins_accoffs_x: f32,
    pub ins_accoffs_y: f32,
    pub ins_accoffs_z: f32,
    pub ins_accscal_x: f32,
    pub ins_accscal_y: f32,
    pub ins_accscal_z: f32,
    pub ins_gyroffs_x: f32,
    pub ins_gyroffs_y: f32,
    pub ins_gyroffs_z: f32,
    pub compass_ofs_x: f32,
    pub compass_ofs_y: f32,
    pub compass_ofs_z: f32,
    pub compass_dia_x: f32,
    pub compass_dia_y: f32,
    pub compass_dia_z: f32,

    // --- 79..83: 电源 / 电池 ADC 监测 (BATT_*) ---
    pub batt_monitor: u8,
    pub batt_volt_mult: f32,
    pub batt_amp_pervlt: f32,
    pub batt_amp_offset: f32,

    // --- 83..86: 安全开关 / 蜂鸣器 / 电机 PWM & DShot (BRD_* / NTF_* / MOT_*) ---
    pub brd_safety_deflt: bool,
    pub ntf_buzz_types: u8,
    pub mot_pwm_type: u8,

    // --- 86..108: 系统/板级标识、传感器 24-bit HWID/DEVID 与 4 kHz 内环微调 (v0.7) ---
    pub sysid_thismav: u8,
    pub sysid_mygcs: u8,
    pub brd_type: u16,
    pub brd_serial_num: u32,
    pub stat_bootcnt: u32,
    pub ins_acc_id: u32,
    pub ins_gyr_id: u32,
    pub ins_acc2_id: u32,
    pub ins_gyr2_id: u32,
    pub ins_acc3_id: u32,
    pub ins_gyr3_id: u32,
    pub compass_dev_id: u32,
    pub compass_dev_id2: u32,
    pub compass_dev_id3: u32,
    pub compass_prio1_id: u32,
    pub compass_use: bool,
    pub baro1_devid: u32,
    pub baro2_devid: u32,
    pub mot_spin_arm: f32,
    pub mot_spin_min: f32,
    pub atc_rat_rll_fltd: f32,
    pub log_backend_type: u8,
}

impl CoreParams {
    /// 编译期常量默认构造（供嵌入式固件 `static SHARED_PARAMS: Mutex<..., CoreParams>` 零开销静态初始化）
    pub const fn const_default() -> Self {
        Self {
            // 0..20
            roll_rate_kp: 0.135,
            roll_rate_ki: 0.135,
            roll_rate_kd: 0.0036,
            pitch_rate_kp: 0.135,
            pitch_rate_ki: 0.135,
            pitch_rate_kd: 0.0036,
            yaw_rate_kp: 0.180,
            roll_angle_kp: 4.5,
            pitch_angle_kp: 4.5,
            wpnav_speed_mps: 5.0,
            wpnav_radius_m: 2.0,
            gyro_lpf_hz: 40.0,
            harmonic_notch_enable: true,
            frame_class: 1, // 1 = Quad, 7 = Tri/Tilt, 100+ = Custom
            alloc_mode: 0,  // 0 = Matrix, 1 = DynamicTilt, 2 = QP
            scr_enable: true,
            scr_heap_size: 262_144,
            scr_vm_i_count: 10_000,
            batt_low_volt: 21.6,
            batt_crt_volt: 20.4,
            // 20..25 Attitude/Yaw & Throttle Mix
            yaw_rate_ki: 0.018,
            yaw_rate_kd: 0.0,
            yaw_angle_kp: 4.5,
            atc_thr_mix_man: 0.5,
            mot_thst_hover: 0.35,
            // 25..35 Position/Alt/Nav
            wpnav_speed_up_mps: 2.5,
            wpnav_speed_dn_mps: 1.5,
            wpnav_accel_mps2: 2.5,
            psc_posz_p: 1.0,
            psc_velz_p: 5.0,
            psc_posxy_p: 1.0,
            psc_velxy_p: 2.0,
            rtl_alt_m: 15.0,
            land_speed_mps: 0.5,
            loit_speed_mps: 12.5,
            // 35..45 Fixed-Wing & VTOL
            navl1_period_s: 17.0,
            navl1_damping: 0.75,
            tecs_cruise_thr: 0.45,
            tecs_clmb_max_mps: 5.0,
            tecs_sink_max_mps: 5.0,
            arspd_fbw_min_mps: 9.0,
            arspd_fbw_max_mps: 22.0,
            q_enable: false,
            q_transition_s: 5.0,
            q_assist_speed_mps: 12.0,
            // 45..51 GeoFence & Rally
            fence_enable: false,
            fence_type: 7,
            fence_action: 1,
            fence_alt_max_m: 100.0,
            fence_radius_m: 300.0,
            rally_limit_m: 5000.0,
            // 51..58 Harmonic Notch & AHRS/EKF
            ins_hntch_freq_hz: 80.0,
            ins_hntch_bw_hz: 40.0,
            ins_hntch_hmncs: 1,
            ins_hntch_att_db: 40.0,
            ahrs_trim_x_rad: 0.0,
            ahrs_trim_y_rad: 0.0,
            ek3_enable: true,
            // 58..64 Peripherals / RC / GPS / CAN / Safety
            frame_type: 1,
            rc_protocols: 1,
            gps_type: 1,
            can_p1_driver: 1,
            fs_thr_enable: 1,
            arming_check: 1,
            // 64..79 Sensor Calibration (FRAM-persisted)
            ins_accoffs_x: 0.0,
            ins_accoffs_y: 0.0,
            ins_accoffs_z: 0.0,
            ins_accscal_x: 1.0,
            ins_accscal_y: 1.0,
            ins_accscal_z: 1.0,
            ins_gyroffs_x: 0.0,
            ins_gyroffs_y: 0.0,
            ins_gyroffs_z: 0.0,
            compass_ofs_x: 0.0,
            compass_ofs_y: 0.0,
            compass_ofs_z: 0.0,
            compass_dia_x: 1.0,
            compass_dia_y: 1.0,
            compass_dia_z: 1.0,
            // 79..83 Power / Battery ADC Monitor
            batt_monitor: 4,
            batt_volt_mult: 18.0,
            batt_amp_pervlt: 24.0,
            batt_amp_offset: 0.0,
            // 83..86 Safety Switch / Buzzer / DShot Motor Output
            brd_safety_deflt: false,
            ntf_buzz_types: 1,
            mot_pwm_type: 0,
            // 86..108 System/Board ID, Sensor 24-bit DEVID/HWID & 4kHz Inner-Loop Tuning
            sysid_thismav: 1,
            sysid_mygcs: 255,
            brd_type: devid::AP_HW_CUAV_X7_PRO,
            brd_serial_num: 0,
            stat_bootcnt: 0,
            ins_acc_id: 0,
            ins_gyr_id: 0,
            ins_acc2_id: 0,
            ins_gyr2_id: 0,
            ins_acc3_id: 0,
            ins_gyr3_id: 0,
            compass_dev_id: 0,
            compass_dev_id2: 0,
            compass_dev_id3: 0,
            compass_prio1_id: 0,
            compass_use: true,
            baro1_devid: 0,
            baro2_devid: 0,
            mot_spin_arm: 0.08,
            mot_spin_min: 0.12,
            atc_rat_rll_fltd: 20.0,
            log_backend_type: 1,
        }
    }
}

impl Default for CoreParams {
    fn default() -> Self {
        Self::const_default()
    }
}

/// 静态 ArduPilot 兼容参数元数据表（86 项，按索引一一对应 MAVLink PARAM 协议）
pub const PARAM_TABLE: &[ParamMeta] = &[
    // --- 0..20: 既有核心参数（严格保持索引与字段顺序不变） ---
    ParamMeta {
        ap_name: "ATC_RAT_RLL_P",
        group: "ATC",
        description: "Roll axis rate controller P gain",
        ap_units: "",
        min: 0.01,
        max: 1.0,
        default_ap: 0.135,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_RLL_I",
        group: "ATC",
        description: "Roll axis rate controller I gain",
        ap_units: "",
        min: 0.0,
        max: 2.0,
        default_ap: 0.135,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_RLL_D",
        group: "ATC",
        description: "Roll axis rate controller D gain",
        ap_units: "",
        min: 0.0,
        max: 0.05,
        default_ap: 0.0036,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_PIT_P",
        group: "ATC",
        description: "Pitch axis rate controller P gain",
        ap_units: "",
        min: 0.01,
        max: 1.0,
        default_ap: 0.135,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_PIT_I",
        group: "ATC",
        description: "Pitch axis rate controller I gain",
        ap_units: "",
        min: 0.0,
        max: 2.0,
        default_ap: 0.135,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_PIT_D",
        group: "ATC",
        description: "Pitch axis rate controller D gain",
        ap_units: "",
        min: 0.0,
        max: 0.05,
        default_ap: 0.0036,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_YAW_P",
        group: "ATC",
        description: "Yaw axis rate controller P gain",
        ap_units: "",
        min: 0.01,
        max: 2.0,
        default_ap: 0.180,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_ANG_RLL_P",
        group: "ATC",
        description: "Roll axis angle controller P gain",
        ap_units: "",
        min: 1.0,
        max: 12.0,
        default_ap: 4.5,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_ANG_PIT_P",
        group: "ATC",
        description: "Pitch axis angle controller P gain",
        ap_units: "",
        min: 1.0,
        max: 12.0,
        default_ap: 4.5,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "WPNAV_SPEED",
        group: "WPNAV",
        description: "Horizontal waypoint navigation speed (ArduPilot cm/s -> SI m/s)",
        ap_units: "cm/s",
        min: 20.0,
        max: 2500.0,
        default_ap: 500.0,
        scale_to_si: 0.01,
    },
    ParamMeta {
        ap_name: "WPNAV_RADIUS",
        group: "WPNAV",
        description: "Waypoint acceptance radius (ArduPilot cm -> SI m)",
        ap_units: "cm",
        min: 5.0,
        max: 1000.0,
        default_ap: 200.0,
        scale_to_si: 0.01,
    },
    ParamMeta {
        ap_name: "INS_GYRO_FILTER",
        group: "INS",
        description: "Gyro lowpass filter cutoff frequency",
        ap_units: "Hz",
        min: 5.0,
        max: 256.0,
        default_ap: 40.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_HNTCH_ENABLE",
        group: "INS",
        description: "Enable dynamic harmonic notch filter",
        ap_units: "",
        min: 0.0,
        max: 1.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "FRAME_CLASS",
        group: "FRAME",
        description: "Vehicle frame class (1=Quad, 7=Tri/Tilt, 100=Custom)",
        ap_units: "",
        min: 0.0,
        max: 255.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ALLOC_MODE",
        group: "ALLOC",
        description: "RustPilot control allocator mode (0=Matrix, 1=DynamicTilt, 2=QP)",
        ap_units: "",
        min: 0.0,
        max: 2.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "SCR_ENABLE",
        group: "SCR",
        description: "Enable pure-Rust sandboxed scripting engine (wasmi/piccolo)",
        ap_units: "",
        min: 0.0,
        max: 1.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "SCR_HEAP_SIZE",
        group: "SCR",
        description: "Static arena memory pool for pure-Rust script sandbox",
        ap_units: "B",
        min: 65536.0,
        max: 2097152.0,
        default_ap: 262144.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "SCR_VM_I_COUNT",
        group: "SCR",
        description: "Per-cycle instruction fuel quota for script sandbox",
        ap_units: "",
        min: 1000.0,
        max: 500000.0,
        default_ap: 10000.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "BATT_LOW_VOLT",
        group: "BATT",
        description: "Low battery failsafe voltage threshold",
        ap_units: "V",
        min: 0.0,
        max: 100.0,
        default_ap: 21.6,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "BATT_CRT_VOLT",
        group: "BATT",
        description: "Critical battery failsafe voltage threshold",
        ap_units: "V",
        min: 0.0,
        max: 100.0,
        default_ap: 20.4,
        scale_to_si: 1.0,
    },
    // --- 20..25: Attitude/Yaw & Throttle Mix ---
    ParamMeta {
        ap_name: "ATC_RAT_YAW_I",
        group: "ATC",
        description: "Yaw axis rate controller I gain",
        ap_units: "",
        min: 0.0,
        max: 1.0,
        default_ap: 0.018,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_YAW_D",
        group: "ATC",
        description: "Yaw axis rate controller D gain",
        ap_units: "",
        min: 0.0,
        max: 0.05,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_ANG_YAW_P",
        group: "ATC",
        description: "Yaw axis angle controller P gain",
        ap_units: "",
        min: 1.0,
        max: 12.0,
        default_ap: 4.5,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_THR_MIX_MAN",
        group: "ATC",
        description: "Throttle vs attitude control prioritisation in manual modes",
        ap_units: "",
        min: 0.1,
        max: 0.9,
        default_ap: 0.5,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "MOT_THST_HOVER",
        group: "MOT",
        description: "Motor thrust hover estimate (normalized throttle)",
        ap_units: "",
        min: 0.125,
        max: 0.8,
        default_ap: 0.35,
        scale_to_si: 1.0,
    },
    // --- 25..35: Position/Alt/Nav ---
    ParamMeta {
        ap_name: "WPNAV_SPEED_UP",
        group: "WPNAV",
        description: "Vertical climb speed in auto/guided (ArduPilot cm/s -> SI m/s)",
        ap_units: "cm/s",
        min: 10.0,
        max: 1000.0,
        default_ap: 250.0,
        scale_to_si: 0.01,
    },
    ParamMeta {
        ap_name: "WPNAV_SPEED_DN",
        group: "WPNAV",
        description: "Vertical descent speed in auto/guided (ArduPilot cm/s -> SI m/s)",
        ap_units: "cm/s",
        min: 10.0,
        max: 500.0,
        default_ap: 150.0,
        scale_to_si: 0.01,
    },
    ParamMeta {
        ap_name: "WPNAV_ACCEL",
        group: "WPNAV",
        description: "Horizontal waypoint acceleration (ArduPilot cm/s^2 -> SI m/s^2)",
        ap_units: "cm/s/s",
        min: 50.0,
        max: 1000.0,
        default_ap: 250.0,
        scale_to_si: 0.01,
    },
    ParamMeta {
        ap_name: "PSC_POSZ_P",
        group: "PSC",
        description: "Vertical position controller P gain",
        ap_units: "1/s",
        min: 0.1,
        max: 5.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "PSC_VELZ_P",
        group: "PSC",
        description: "Vertical velocity controller P gain",
        ap_units: "",
        min: 1.0,
        max: 10.0,
        default_ap: 5.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "PSC_POSXY_P",
        group: "PSC",
        description: "Horizontal position controller P gain",
        ap_units: "1/s",
        min: 0.1,
        max: 5.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "PSC_VELXY_P",
        group: "PSC",
        description: "Horizontal velocity controller P gain",
        ap_units: "",
        min: 0.1,
        max: 6.0,
        default_ap: 2.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "RTL_ALT",
        group: "RTL",
        description: "Return-to-launch minimum altitude (ArduPilot cm -> SI m)",
        ap_units: "cm",
        min: 0.0,
        max: 80000.0,
        default_ap: 1500.0,
        scale_to_si: 0.01,
    },
    ParamMeta {
        ap_name: "LAND_SPEED",
        group: "LAND",
        description: "Final descent speed during landing (ArduPilot cm/s -> SI m/s)",
        ap_units: "cm/s",
        min: 20.0,
        max: 200.0,
        default_ap: 50.0,
        scale_to_si: 0.01,
    },
    ParamMeta {
        ap_name: "LOIT_SPEED",
        group: "LOIT",
        description: "Maximum horizontal speed in Loiter mode (ArduPilot cm/s -> SI m/s)",
        ap_units: "cm/s",
        min: 20.0,
        max: 3500.0,
        default_ap: 1250.0,
        scale_to_si: 0.01,
    },
    // --- 35..45: Fixed-Wing & VTOL ---
    ParamMeta {
        ap_name: "NAVL1_PERIOD",
        group: "NAVL1",
        description: "L1 lateral navigation controller period",
        ap_units: "s",
        min: 1.0,
        max: 60.0,
        default_ap: 17.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "NAVL1_DAMPING",
        group: "NAVL1",
        description: "L1 lateral navigation controller damping ratio",
        ap_units: "",
        min: 0.5,
        max: 1.0,
        default_ap: 0.75,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "TECS_CRUISE_THR",
        group: "TECS",
        description: "TECS cruise throttle percentage (ArduPilot % -> SI 0..1)",
        ap_units: "%",
        min: 0.0,
        max: 100.0,
        default_ap: 45.0,
        scale_to_si: 0.01,
    },
    ParamMeta {
        ap_name: "TECS_CLMB_MAX",
        group: "TECS",
        description: "TECS maximum climb rate",
        ap_units: "m/s",
        min: 0.1,
        max: 20.0,
        default_ap: 5.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "TECS_SINK_MAX",
        group: "TECS",
        description: "TECS maximum sink rate",
        ap_units: "m/s",
        min: 0.1,
        max: 20.0,
        default_ap: 5.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ARSPD_FBW_MIN",
        group: "ARSPD",
        description: "Minimum airspeed in fly-by-wire and autonomous modes",
        ap_units: "m/s",
        min: 3.0,
        max: 100.0,
        default_ap: 9.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ARSPD_FBW_MAX",
        group: "ARSPD",
        description: "Maximum airspeed in fly-by-wire and autonomous modes",
        ap_units: "m/s",
        min: 5.0,
        max: 150.0,
        default_ap: 22.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "Q_ENABLE",
        group: "Q",
        description: "Enable QuadPlane / VTOL hybrid flight controller",
        ap_units: "",
        min: 0.0,
        max: 1.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "Q_TRANSITION_MS",
        group: "Q",
        description: "VTOL forward transition duration (ArduPilot ms -> SI s)",
        ap_units: "ms",
        min: 0.0,
        max: 30000.0,
        default_ap: 5000.0,
        scale_to_si: 0.001,
    },
    ParamMeta {
        ap_name: "Q_ASSIST_SPEED",
        group: "Q",
        description: "Airspeed threshold below which VTOL rotors assist fixed-wing flight",
        ap_units: "m/s",
        min: 0.0,
        max: 100.0,
        default_ap: 12.0,
        scale_to_si: 1.0,
    },
    // --- 45..51: GeoFence & Rally ---
    ParamMeta {
        ap_name: "FENCE_ENABLE",
        group: "FENCE",
        description: "Enable GeoFence safety boundary checking",
        ap_units: "",
        min: 0.0,
        max: 1.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "FENCE_TYPE",
        group: "FENCE",
        description: "Enabled GeoFence types bitmask (1=AltMax, 2=Circle, 4=Polygon, 8=AltMin)",
        ap_units: "",
        min: 0.0,
        max: 15.0,
        default_ap: 7.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "FENCE_ACTION",
        group: "FENCE",
        description: "Action on GeoFence breach (0=Report, 1=RTL/Land, 2=Land, 3=SmartRTL, 4=Brake)",
        ap_units: "",
        min: 0.0,
        max: 4.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "FENCE_ALT_MAX",
        group: "FENCE",
        description: "Maximum altitude allowed by GeoFence",
        ap_units: "m",
        min: 10.0,
        max: 1000.0,
        default_ap: 100.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "FENCE_RADIUS",
        group: "FENCE",
        description: "Circular GeoFence radius around home",
        ap_units: "m",
        min: 30.0,
        max: 10000.0,
        default_ap: 300.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "RALLY_LIMIT_KM",
        group: "RALLY",
        description: "Maximum distance to rally point (ArduPilot km -> SI m)",
        ap_units: "km",
        min: 0.0,
        max: 100.0,
        default_ap: 5.0,
        scale_to_si: 1000.0,
    },
    // --- 51..58: Harmonic Notch & AHRS/EKF ---
    ParamMeta {
        ap_name: "INS_HNTCH_FREQ",
        group: "INS",
        description: "Dynamic harmonic notch base center frequency",
        ap_units: "Hz",
        min: 10.0,
        max: 500.0,
        default_ap: 80.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_HNTCH_BW",
        group: "INS",
        description: "Dynamic harmonic notch filter bandwidth",
        ap_units: "Hz",
        min: 5.0,
        max: 250.0,
        default_ap: 40.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_HNTCH_HMNCS",
        group: "INS",
        description: "Harmonic notch filter harmonics bitmask",
        ap_units: "",
        min: 1.0,
        max: 255.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_HNTCH_ATT",
        group: "INS",
        description: "Harmonic notch filter attenuation",
        ap_units: "dB",
        min: 5.0,
        max: 60.0,
        default_ap: 40.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "AHRS_TRIM_X",
        group: "AHRS",
        description: "Board roll trim angle",
        ap_units: "rad",
        min: -0.1745,
        max: 0.1745,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "AHRS_TRIM_Y",
        group: "AHRS",
        description: "Board pitch trim angle",
        ap_units: "rad",
        min: -0.1745,
        max: 0.1745,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "EK3_ENABLE",
        group: "EK3",
        description: "Enable 24-state Extended Kalman Filter (EKF3)",
        ap_units: "",
        min: 0.0,
        max: 1.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    // --- 58..64: Peripherals / RC / GPS / CAN / Safety ---
    ParamMeta {
        ap_name: "FRAME_TYPE",
        group: "FRAME",
        description: "Vehicle frame subtype (0=Plus, 1=X, 2=V, 3=H, 12=BetaFlightX)",
        ap_units: "",
        min: 0.0,
        max: 31.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "RC_PROTOCOLS",
        group: "RC",
        description: "Enabled RC receiver protocol bitmask (1=All, SBUS/CRSF/PPM/DSM)",
        ap_units: "",
        min: 0.0,
        max: 65535.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "GPS_TYPE",
        group: "GPS",
        description: "Primary GNSS receiver driver type (0=None, 1=Auto, 2=uBlox, 9=DroneCAN)",
        ap_units: "",
        min: 0.0,
        max: 26.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "CAN_P1_DRIVER",
        group: "CAN",
        description: "CAN bus port 1 driver assignment (0=Disabled, 1=DroneCAN1, 2=DroneCAN2)",
        ap_units: "",
        min: 0.0,
        max: 2.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "FS_THR_ENABLE",
        group: "FS",
        description: "Throttle RC failsafe action (0=Disabled, 1=Always RTL, 2=Continue Auto, 3=Always Land)",
        ap_units: "",
        min: 0.0,
        max: 5.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ARMING_CHECK",
        group: "ARMING",
        description: "Pre-arm safety checks bitmask (0=Disabled, 1=All checks)",
        ap_units: "",
        min: 0.0,
        max: 16777215.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    // --- 64..79: Sensor Calibration (FRAM-persisted) ---
    ParamMeta {
        ap_name: "INS_ACCOFFS_X",
        group: "INS",
        description: "Accelerometer X-axis zero offset",
        ap_units: "m/s/s",
        min: -10.0,
        max: 10.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_ACCOFFS_Y",
        group: "INS",
        description: "Accelerometer Y-axis zero offset",
        ap_units: "m/s/s",
        min: -10.0,
        max: 10.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_ACCOFFS_Z",
        group: "INS",
        description: "Accelerometer Z-axis zero offset",
        ap_units: "m/s/s",
        min: -10.0,
        max: 10.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_ACCSCAL_X",
        group: "INS",
        description: "Accelerometer X-axis scale factor",
        ap_units: "",
        min: 0.7,
        max: 1.3,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_ACCSCAL_Y",
        group: "INS",
        description: "Accelerometer Y-axis scale factor",
        ap_units: "",
        min: 0.7,
        max: 1.3,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_ACCSCAL_Z",
        group: "INS",
        description: "Accelerometer Z-axis scale factor",
        ap_units: "",
        min: 0.7,
        max: 1.3,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_GYROFFS_X",
        group: "INS",
        description: "Gyroscope X-axis zero offset",
        ap_units: "rad/s",
        min: -1.0,
        max: 1.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_GYROFFS_Y",
        group: "INS",
        description: "Gyroscope Y-axis zero offset",
        ap_units: "rad/s",
        min: -1.0,
        max: 1.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_GYROFFS_Z",
        group: "INS",
        description: "Gyroscope Z-axis zero offset",
        ap_units: "rad/s",
        min: -1.0,
        max: 1.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "COMPASS_OFS_X",
        group: "COMPASS",
        description: "Compass X-axis hard-iron offset",
        ap_units: "mGauss",
        min: -1500.0,
        max: 1500.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "COMPASS_OFS_Y",
        group: "COMPASS",
        description: "Compass Y-axis hard-iron offset",
        ap_units: "mGauss",
        min: -1500.0,
        max: 1500.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "COMPASS_OFS_Z",
        group: "COMPASS",
        description: "Compass Z-axis hard-iron offset",
        ap_units: "mGauss",
        min: -1500.0,
        max: 1500.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "COMPASS_DIA_X",
        group: "COMPASS",
        description: "Compass X-axis soft-iron diagonal scale",
        ap_units: "",
        min: 0.7,
        max: 1.3,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "COMPASS_DIA_Y",
        group: "COMPASS",
        description: "Compass Y-axis soft-iron diagonal scale",
        ap_units: "",
        min: 0.7,
        max: 1.3,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "COMPASS_DIA_Z",
        group: "COMPASS",
        description: "Compass Z-axis soft-iron diagonal scale",
        ap_units: "",
        min: 0.7,
        max: 1.3,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    // --- 79..83: Power / Battery ADC Monitor ---
    ParamMeta {
        ap_name: "BATT_MONITOR",
        group: "BATT",
        description: "Battery monitor type (0=Disabled, 4=Analog Voltage and Current)",
        ap_units: "",
        min: 0.0,
        max: 25.0,
        default_ap: 4.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "BATT_VOLT_MULT",
        group: "BATT",
        description: "Battery voltage sensing multiplier (CUAV HV_PM standard)",
        ap_units: "V/V",
        min: 1.0,
        max: 50.0,
        default_ap: 18.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "BATT_AMP_PERVLT",
        group: "BATT",
        description: "Battery current sensing amps per volt",
        ap_units: "A/V",
        min: 1.0,
        max: 150.0,
        default_ap: 24.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "BATT_AMP_OFFSET",
        group: "BATT",
        description: "Battery current sensor zero-current voltage offset",
        ap_units: "V",
        min: -1.0,
        max: 1.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    // --- 83..86: Safety Switch, Buzzer & DShot Motor Output ---
    ParamMeta {
        ap_name: "BRD_SAFETY_DEFLT",
        group: "BRD",
        description: "Hardware safety switch state on boot (0=Disabled, 1=Safety engaged)",
        ap_units: "",
        min: 0.0,
        max: 1.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "NTF_BUZZ_TYPES",
        group: "NTF",
        description: "Buzzer types bitmask (1=Built-in PWM buzzer enabled)",
        ap_units: "",
        min: 0.0,
        max: 255.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "MOT_PWM_TYPE",
        group: "MOT",
        description: "Motor output protocol (0=Normal PWM, 4=DShot150, 5=DShot300, 6=DShot600)",
        ap_units: "",
        min: 0.0,
        max: 8.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    // --- 86..91: System & Board Identity ---
    ParamMeta {
        ap_name: "SYSID_THISMAV",
        group: "SYSID",
        description: "MAVLink system ID of this vehicle",
        ap_units: "",
        min: 1.0,
        max: 255.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "SYSID_MYGCS",
        group: "SYSID",
        description: "My ground station MAVLink system ID",
        ap_units: "",
        min: 1.0,
        max: 255.0,
        default_ap: 255.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "BRD_TYPE",
        group: "BRD",
        description: "Hardware board type ID (1010=CUAV-X7 / X7+)",
        ap_units: "",
        min: 0.0,
        max: 2000.0,
        default_ap: 1010.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "BRD_SERIAL_NUM",
        group: "BRD",
        description: "User-assigned or hardware 24-bit board serial number",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "STAT_BOOTCNT",
        group: "STAT",
        description: "Number of times board has been booted",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    // --- 91..97: IMU Hardware Device IDs (ArduPilot 24-bit DEVID) ---
    ParamMeta {
        ap_name: "INS_ACC_ID",
        group: "INS",
        description: "IMU0 accelerometer 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_GYR_ID",
        group: "INS",
        description: "IMU0 gyroscope 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_ACC2_ID",
        group: "INS",
        description: "IMU1 accelerometer 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_GYR2_ID",
        group: "INS",
        description: "IMU1 gyroscope 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_ACC3_ID",
        group: "INS",
        description: "IMU2 accelerometer 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "INS_GYR3_ID",
        group: "INS",
        description: "IMU2 gyroscope 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    // --- 97..102: Compass Hardware Device IDs & Selection ---
    ParamMeta {
        ap_name: "COMPASS_DEV_ID",
        group: "COMPASS",
        description: "Primary compass 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "COMPASS_DEV_ID2",
        group: "COMPASS",
        description: "Secondary compass 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "COMPASS_DEV_ID3",
        group: "COMPASS",
        description: "Tertiary compass 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "COMPASS_PRIO1_ID",
        group: "COMPASS",
        description: "Highest-priority compass hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "COMPASS_USE",
        group: "COMPASS",
        description: "Enable primary compass for heading fusion",
        ap_units: "",
        min: 0.0,
        max: 1.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
    // --- 102..104: Barometer Hardware Device IDs ---
    ParamMeta {
        ap_name: "BARO1_DEVID",
        group: "BARO",
        description: "Primary barometer 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "BARO2_DEVID",
        group: "BARO",
        description: "Secondary barometer 24-bit hardware device ID",
        ap_units: "",
        min: 0.0,
        max: 16_777_215.0,
        default_ap: 0.0,
        scale_to_si: 1.0,
    },
    // --- 104..108: Motor Idle / 4kHz D-term LPF / Logging Backend ---
    ParamMeta {
        ap_name: "MOT_SPIN_ARM",
        group: "MOT",
        description: "Motor spin when armed at ground idle throttle",
        ap_units: "",
        min: 0.0,
        max: 0.30,
        default_ap: 0.08,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "MOT_SPIN_MIN",
        group: "MOT",
        description: "Minimum motor spin while airborne",
        ap_units: "",
        min: 0.0,
        max: 0.35,
        default_ap: 0.12,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "ATC_RAT_RLL_FLTD",
        group: "ATC",
        description: "Rate controller D-term low-pass filter cutoff frequency",
        ap_units: "Hz",
        min: 5.0,
        max: 200.0,
        default_ap: 20.0,
        scale_to_si: 1.0,
    },
    ParamMeta {
        ap_name: "LOG_BACKEND_TYPE",
        group: "LOG",
        description: "DataFlash logging backend (0=None, 1=FAT32 File, 2=MAVLink, 3=Both)",
        ap_units: "",
        min: 0.0,
        max: 3.0,
        default_ap: 1.0,
        scale_to_si: 1.0,
    },
];

/// 编译期校验参数表条目数恒为 108
const _: () = assert!(PARAM_TABLE.len() == 108);

/// 参数访问错误
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ParamError {
    NotFound,
    OutOfRange,
    NonFinite,
}

impl CoreParams {
    pub const fn param_count() -> usize {
        PARAM_TABLE.len()
    }

    /// 加速度计三轴零偏 `[x, y, z]`（m/s²）
    #[inline]
    pub const fn accel_offsets(&self) -> [f32; 3] {
        [self.ins_accoffs_x, self.ins_accoffs_y, self.ins_accoffs_z]
    }

    /// 加速度计三轴比例系数 `[x, y, z]`
    #[inline]
    pub const fn accel_scales(&self) -> [f32; 3] {
        [self.ins_accscal_x, self.ins_accscal_y, self.ins_accscal_z]
    }

    /// 陀螺仪三轴零偏 `[x, y, z]`（rad/s）
    #[inline]
    pub const fn gyro_offsets(&self) -> [f32; 3] {
        [self.ins_gyroffs_x, self.ins_gyroffs_y, self.ins_gyroffs_z]
    }

    /// 磁力计三轴硬铁零偏 `[x, y, z]`（mGauss）
    #[inline]
    pub const fn compass_offsets(&self) -> [f32; 3] {
        [self.compass_ofs_x, self.compass_ofs_y, self.compass_ofs_z]
    }

    /// 磁力计三轴软铁对角比例 `[x, y, z]`
    #[inline]
    pub const fn compass_diagonals(&self) -> [f32; 3] {
        [self.compass_dia_x, self.compass_dia_y, self.compass_dia_z]
    }

    pub fn find_index(ap_name: &str) -> Option<usize> {
        PARAM_TABLE.iter().position(|p| p.ap_name == ap_name)
    }

    /// 按索引读取 ArduPilot 兼容单位下的数值（用于 MAVLink PARAM_VALUE）
    pub fn get_ap_by_index(&self, idx: usize) -> Option<(&'static ParamMeta, f32)> {
        let meta = PARAM_TABLE.get(idx)?;
        let si = match idx {
            0 => self.roll_rate_kp,
            1 => self.roll_rate_ki,
            2 => self.roll_rate_kd,
            3 => self.pitch_rate_kp,
            4 => self.pitch_rate_ki,
            5 => self.pitch_rate_kd,
            6 => self.yaw_rate_kp,
            7 => self.roll_angle_kp,
            8 => self.pitch_angle_kp,
            9 => self.wpnav_speed_mps,
            10 => self.wpnav_radius_m,
            11 => self.gyro_lpf_hz,
            12 => if self.harmonic_notch_enable { 1.0 } else { 0.0 },
            13 => self.frame_class as f32,
            14 => self.alloc_mode as f32,
            15 => if self.scr_enable { 1.0 } else { 0.0 },
            16 => self.scr_heap_size as f32,
            17 => self.scr_vm_i_count as f32,
            18 => self.batt_low_volt,
            19 => self.batt_crt_volt,
            // 20..25 Attitude/Yaw
            20 => self.yaw_rate_ki,
            21 => self.yaw_rate_kd,
            22 => self.yaw_angle_kp,
            23 => self.atc_thr_mix_man,
            24 => self.mot_thst_hover,
            // 25..35 Position/Alt/Nav
            25 => self.wpnav_speed_up_mps,
            26 => self.wpnav_speed_dn_mps,
            27 => self.wpnav_accel_mps2,
            28 => self.psc_posz_p,
            29 => self.psc_velz_p,
            30 => self.psc_posxy_p,
            31 => self.psc_velxy_p,
            32 => self.rtl_alt_m,
            33 => self.land_speed_mps,
            34 => self.loit_speed_mps,
            // 35..45 Fixed-Wing & VTOL
            35 => self.navl1_period_s,
            36 => self.navl1_damping,
            37 => self.tecs_cruise_thr,
            38 => self.tecs_clmb_max_mps,
            39 => self.tecs_sink_max_mps,
            40 => self.arspd_fbw_min_mps,
            41 => self.arspd_fbw_max_mps,
            42 => if self.q_enable { 1.0 } else { 0.0 },
            43 => self.q_transition_s,
            44 => self.q_assist_speed_mps,
            // 45..51 GeoFence & Rally
            45 => if self.fence_enable { 1.0 } else { 0.0 },
            46 => self.fence_type as f32,
            47 => self.fence_action as f32,
            48 => self.fence_alt_max_m,
            49 => self.fence_radius_m,
            50 => self.rally_limit_m,
            // 51..58 Harmonic Notch & AHRS/EKF
            51 => self.ins_hntch_freq_hz,
            52 => self.ins_hntch_bw_hz,
            53 => self.ins_hntch_hmncs as f32,
            54 => self.ins_hntch_att_db,
            55 => self.ahrs_trim_x_rad,
            56 => self.ahrs_trim_y_rad,
            57 => if self.ek3_enable { 1.0 } else { 0.0 },
            // 58..64 Peripherals / RC / GPS / CAN / Safety
            58 => self.frame_type as f32,
            59 => self.rc_protocols as f32,
            60 => self.gps_type as f32,
            61 => self.can_p1_driver as f32,
            62 => self.fs_thr_enable as f32,
            63 => self.arming_check as f32,
            // 64..79 Sensor Calibration
            64 => self.ins_accoffs_x,
            65 => self.ins_accoffs_y,
            66 => self.ins_accoffs_z,
            67 => self.ins_accscal_x,
            68 => self.ins_accscal_y,
            69 => self.ins_accscal_z,
            70 => self.ins_gyroffs_x,
            71 => self.ins_gyroffs_y,
            72 => self.ins_gyroffs_z,
            73 => self.compass_ofs_x,
            74 => self.compass_ofs_y,
            75 => self.compass_ofs_z,
            76 => self.compass_dia_x,
            77 => self.compass_dia_y,
            78 => self.compass_dia_z,
            // 79..83 Power / Battery ADC Monitor
            79 => self.batt_monitor as f32,
            80 => self.batt_volt_mult,
            81 => self.batt_amp_pervlt,
            82 => self.batt_amp_offset,
            // 83..86 Safety Switch, Buzzer & DShot Motor Output
            83 => if self.brd_safety_deflt { 1.0 } else { 0.0 },
            84 => self.ntf_buzz_types as f32,
            85 => self.mot_pwm_type as f32,
            // 86..108 System/Board ID, Sensor 24-bit DEVID/HWID & 4kHz Tuning
            86 => self.sysid_thismav as f32,
            87 => self.sysid_mygcs as f32,
            88 => self.brd_type as f32,
            89 => self.brd_serial_num as f32,
            90 => self.stat_bootcnt as f32,
            91 => self.ins_acc_id as f32,
            92 => self.ins_gyr_id as f32,
            93 => self.ins_acc2_id as f32,
            94 => self.ins_gyr2_id as f32,
            95 => self.ins_acc3_id as f32,
            96 => self.ins_gyr3_id as f32,
            97 => self.compass_dev_id as f32,
            98 => self.compass_dev_id2 as f32,
            99 => self.compass_dev_id3 as f32,
            100 => self.compass_prio1_id as f32,
            101 => if self.compass_use { 1.0 } else { 0.0 },
            102 => self.baro1_devid as f32,
            103 => self.baro2_devid as f32,
            104 => self.mot_spin_arm,
            105 => self.mot_spin_min,
            106 => self.atc_rat_rll_fltd,
            107 => self.log_backend_type as f32,
            _ => return None,
        };
        Some((meta, meta.si_to_ap(si)))
    }

    /// 按 ArduPilot 参数名写入（自动执行有限性检查、边界校验与 SI 单位转换）
    pub fn set_ap_by_name(&mut self, ap_name: &str, ap_val: f32) -> Result<usize, ParamError> {
        if !ap_val.is_finite() {
            return Err(ParamError::NonFinite);
        }
        let idx = Self::find_index(ap_name).ok_or(ParamError::NotFound)?;
        let meta = &PARAM_TABLE[idx];
        if ap_val < meta.min || ap_val > meta.max {
            return Err(ParamError::OutOfRange);
        }
        let si = meta.ap_to_si(ap_val);
        match idx {
            0 => self.roll_rate_kp = si,
            1 => self.roll_rate_ki = si,
            2 => self.roll_rate_kd = si,
            3 => self.pitch_rate_kp = si,
            4 => self.pitch_rate_ki = si,
            5 => self.pitch_rate_kd = si,
            6 => self.yaw_rate_kp = si,
            7 => self.roll_angle_kp = si,
            8 => self.pitch_angle_kp = si,
            9 => self.wpnav_speed_mps = si,
            10 => self.wpnav_radius_m = si,
            11 => self.gyro_lpf_hz = si,
            12 => self.harmonic_notch_enable = si >= 0.5,
            13 => self.frame_class = si as u8,
            14 => self.alloc_mode = si as u8,
            15 => self.scr_enable = si >= 0.5,
            16 => self.scr_heap_size = si as u32,
            17 => self.scr_vm_i_count = si as u32,
            18 => self.batt_low_volt = si,
            19 => self.batt_crt_volt = si,
            // 20..25 Attitude/Yaw
            20 => self.yaw_rate_ki = si,
            21 => self.yaw_rate_kd = si,
            22 => self.yaw_angle_kp = si,
            23 => self.atc_thr_mix_man = si,
            24 => self.mot_thst_hover = si,
            // 25..35 Position/Alt/Nav
            25 => self.wpnav_speed_up_mps = si,
            26 => self.wpnav_speed_dn_mps = si,
            27 => self.wpnav_accel_mps2 = si,
            28 => self.psc_posz_p = si,
            29 => self.psc_velz_p = si,
            30 => self.psc_posxy_p = si,
            31 => self.psc_velxy_p = si,
            32 => self.rtl_alt_m = si,
            33 => self.land_speed_mps = si,
            34 => self.loit_speed_mps = si,
            // 35..45 Fixed-Wing & VTOL
            35 => self.navl1_period_s = si,
            36 => self.navl1_damping = si,
            37 => self.tecs_cruise_thr = si,
            38 => self.tecs_clmb_max_mps = si,
            39 => self.tecs_sink_max_mps = si,
            40 => self.arspd_fbw_min_mps = si,
            41 => self.arspd_fbw_max_mps = si,
            42 => self.q_enable = si >= 0.5,
            43 => self.q_transition_s = si,
            44 => self.q_assist_speed_mps = si,
            // 45..51 GeoFence & Rally
            45 => self.fence_enable = si >= 0.5,
            46 => self.fence_type = si as u8,
            47 => self.fence_action = si as u8,
            48 => self.fence_alt_max_m = si,
            49 => self.fence_radius_m = si,
            50 => self.rally_limit_m = si,
            // 51..58 Harmonic Notch & AHRS/EKF
            51 => self.ins_hntch_freq_hz = si,
            52 => self.ins_hntch_bw_hz = si,
            53 => self.ins_hntch_hmncs = si as u8,
            54 => self.ins_hntch_att_db = si,
            55 => self.ahrs_trim_x_rad = si,
            56 => self.ahrs_trim_y_rad = si,
            57 => self.ek3_enable = si >= 0.5,
            // 58..64 Peripherals / RC / GPS / CAN / Safety
            58 => self.frame_type = si as u8,
            59 => self.rc_protocols = si as u16,
            60 => self.gps_type = si as u8,
            61 => self.can_p1_driver = si as u8,
            62 => self.fs_thr_enable = si as u8,
            63 => self.arming_check = si as u32,
            // 64..79 Sensor Calibration
            64 => self.ins_accoffs_x = si,
            65 => self.ins_accoffs_y = si,
            66 => self.ins_accoffs_z = si,
            67 => self.ins_accscal_x = si,
            68 => self.ins_accscal_y = si,
            69 => self.ins_accscal_z = si,
            70 => self.ins_gyroffs_x = si,
            71 => self.ins_gyroffs_y = si,
            72 => self.ins_gyroffs_z = si,
            73 => self.compass_ofs_x = si,
            74 => self.compass_ofs_y = si,
            75 => self.compass_ofs_z = si,
            76 => self.compass_dia_x = si,
            77 => self.compass_dia_y = si,
            78 => self.compass_dia_z = si,
            // 79..83 Power / Battery ADC Monitor
            79 => self.batt_monitor = si as u8,
            80 => self.batt_volt_mult = si,
            81 => self.batt_amp_pervlt = si,
            82 => self.batt_amp_offset = si,
            // 83..86 Safety Switch, Buzzer & DShot Motor Output
            83 => self.brd_safety_deflt = si >= 0.5,
            84 => self.ntf_buzz_types = si as u8,
            85 => self.mot_pwm_type = si as u8,
            // 86..108 System/Board ID, Sensor 24-bit DEVID/HWID & 4kHz Tuning
            86 => self.sysid_thismav = si as u8,
            87 => self.sysid_mygcs = si as u8,
            88 => self.brd_type = si as u16,
            89 => self.brd_serial_num = si as u32,
            90 => self.stat_bootcnt = si as u32,
            91 => self.ins_acc_id = si as u32,
            92 => self.ins_gyr_id = si as u32,
            93 => self.ins_acc2_id = si as u32,
            94 => self.ins_gyr2_id = si as u32,
            95 => self.ins_acc3_id = si as u32,
            96 => self.ins_gyr3_id = si as u32,
            97 => self.compass_dev_id = si as u32,
            98 => self.compass_dev_id2 = si as u32,
            99 => self.compass_dev_id3 = si as u32,
            100 => self.compass_prio1_id = si as u32,
            101 => self.compass_use = si >= 0.5,
            102 => self.baro1_devid = si as u32,
            103 => self.baro2_devid = si as u32,
            104 => self.mot_spin_arm = si,
            105 => self.mot_spin_min = si,
            106 => self.atc_rat_rll_fltd = si,
            107 => self.log_backend_type = si as u8,
            _ => return Err(ParamError::NotFound),
        }
        Ok(idx)
    }
}

/// 增量更新 IEEE CRC32 内部状态（初始状态 `0xFFFF_FFFF`，最终校验值需按位取反 `!state`）
pub fn crc32_ieee_update(mut state: u32, bytes: &[u8]) -> u32 {
    for &b in bytes {
        state ^= b as u32;
        for _ in 0..8 {
            let mask = (state & 1).wrapping_neg();
            state = (state >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    state
}

/// 标准 IEEE CRC32（供掉电安全参数日志校验）
pub fn crc32_ieee(bytes: &[u8]) -> u32 {
    !crc32_ieee_update(0xFFFF_FFFF, bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn param_table_has_exact_108_unique_entries_and_preserves_first_86() {
        assert_eq!(CoreParams::param_count(), 108);
        assert_eq!(PARAM_TABLE.len(), 108);

        let expected_first_64 = [
            "ATC_RAT_RLL_P",
            "ATC_RAT_RLL_I",
            "ATC_RAT_RLL_D",
            "ATC_RAT_PIT_P",
            "ATC_RAT_PIT_I",
            "ATC_RAT_PIT_D",
            "ATC_RAT_YAW_P",
            "ATC_ANG_RLL_P",
            "ATC_ANG_PIT_P",
            "WPNAV_SPEED",
            "WPNAV_RADIUS",
            "INS_GYRO_FILTER",
            "INS_HNTCH_ENABLE",
            "FRAME_CLASS",
            "ALLOC_MODE",
            "SCR_ENABLE",
            "SCR_HEAP_SIZE",
            "SCR_VM_I_COUNT",
            "BATT_LOW_VOLT",
            "BATT_CRT_VOLT",
            "ATC_RAT_YAW_I",
            "ATC_RAT_YAW_D",
            "ATC_ANG_YAW_P",
            "ATC_THR_MIX_MAN",
            "MOT_THST_HOVER",
            "WPNAV_SPEED_UP",
            "WPNAV_SPEED_DN",
            "WPNAV_ACCEL",
            "PSC_POSZ_P",
            "PSC_VELZ_P",
            "PSC_POSXY_P",
            "PSC_VELXY_P",
            "RTL_ALT",
            "LAND_SPEED",
            "LOIT_SPEED",
            "NAVL1_PERIOD",
            "NAVL1_DAMPING",
            "TECS_CRUISE_THR",
            "TECS_CLMB_MAX",
            "TECS_SINK_MAX",
            "ARSPD_FBW_MIN",
            "ARSPD_FBW_MAX",
            "Q_ENABLE",
            "Q_TRANSITION_MS",
            "Q_ASSIST_SPEED",
            "FENCE_ENABLE",
            "FENCE_TYPE",
            "FENCE_ACTION",
            "FENCE_ALT_MAX",
            "FENCE_RADIUS",
            "RALLY_LIMIT_KM",
            "INS_HNTCH_FREQ",
            "INS_HNTCH_BW",
            "INS_HNTCH_HMNCS",
            "INS_HNTCH_ATT",
            "AHRS_TRIM_X",
            "AHRS_TRIM_Y",
            "EK3_ENABLE",
            "FRAME_TYPE",
            "RC_PROTOCOLS",
            "GPS_TYPE",
            "CAN_P1_DRIVER",
            "FS_THR_ENABLE",
            "ARMING_CHECK",
        ];
        for (i, &name) in expected_first_64.iter().enumerate() {
            assert_eq!(PARAM_TABLE[i].ap_name, name, "index {i} changed");
        }

        let expected_v04_22 = [
            "INS_ACCOFFS_X",
            "INS_ACCOFFS_Y",
            "INS_ACCOFFS_Z",
            "INS_ACCSCAL_X",
            "INS_ACCSCAL_Y",
            "INS_ACCSCAL_Z",
            "INS_GYROFFS_X",
            "INS_GYROFFS_Y",
            "INS_GYROFFS_Z",
            "COMPASS_OFS_X",
            "COMPASS_OFS_Y",
            "COMPASS_OFS_Z",
            "COMPASS_DIA_X",
            "COMPASS_DIA_Y",
            "COMPASS_DIA_Z",
            "BATT_MONITOR",
            "BATT_VOLT_MULT",
            "BATT_AMP_PERVLT",
            "BATT_AMP_OFFSET",
            "BRD_SAFETY_DEFLT",
            "NTF_BUZZ_TYPES",
            "MOT_PWM_TYPE",
        ];
        for (offset, &name) in expected_v04_22.iter().enumerate() {
            assert_eq!(
                PARAM_TABLE[64 + offset].ap_name,
                name,
                "v0.4 param index {} mismatch",
                64 + offset
            );
        }

        // 无重名检查
        for (i, a) in PARAM_TABLE.iter().enumerate() {
            for (j, b) in PARAM_TABLE.iter().enumerate().skip(i + 1) {
                assert_ne!(a.ap_name, b.ap_name, "duplicate param at {i} and {j}");
            }
        }
    }

    #[test]
    fn const_default_matches_all_86_table_defaults() {
        const STATIC_DEFAULTS: CoreParams = CoreParams::const_default();
        let dyn_defaults = CoreParams::default();

        for idx in 0..CoreParams::param_count() {
            let (meta_c, val_c) = STATIC_DEFAULTS.get_ap_by_index(idx).unwrap();
            let (_, val_d) = dyn_defaults.get_ap_by_index(idx).unwrap();
            assert!((val_c - val_d).abs() < 1e-6, "const vs default mismatch at {idx}");
            assert!(
                (val_c - meta_c.default_ap).abs() <= 1e-3 * meta_c.default_ap.abs().max(1.0),
                "param {} default mismatch: got {}, expected {}",
                meta_c.ap_name,
                val_c,
                meta_c.default_ap
            );
            assert!(
                meta_c.default_ap >= meta_c.min && meta_c.default_ap <= meta_c.max,
                "param {} default {} outside [{}, {}]",
                meta_c.ap_name,
                meta_c.default_ap,
                meta_c.min,
                meta_c.max
            );
        }
    }

    #[test]
    fn ap_unit_conversion_keeps_kernel_pure_si() {
        let mut p = CoreParams::default();
        assert!((p.wpnav_speed_mps - 5.0).abs() < 1e-6);
        let idx = p.set_ap_by_name("WPNAV_SPEED", 850.0).unwrap();
        assert!((p.wpnav_speed_mps - 8.5).abs() < 1e-6);
        let (_, ap_val) = p.get_ap_by_index(idx).unwrap();
        assert!((ap_val - 850.0).abs() < 1e-4);

        // 验证新增参数的 cm/s, cm/s^2, cm, %, ms, km -> SI 换算
        p.set_ap_by_name("WPNAV_SPEED_UP", 350.0).unwrap();
        assert!((p.wpnav_speed_up_mps - 3.5).abs() < 1e-6);

        p.set_ap_by_name("WPNAV_SPEED_DN", 220.0).unwrap();
        assert!((p.wpnav_speed_dn_mps - 2.2).abs() < 1e-6);

        p.set_ap_by_name("WPNAV_ACCEL", 400.0).unwrap();
        assert!((p.wpnav_accel_mps2 - 4.0).abs() < 1e-6);

        p.set_ap_by_name("RTL_ALT", 3500.0).unwrap();
        assert!((p.rtl_alt_m - 35.0).abs() < 1e-5);

        p.set_ap_by_name("LAND_SPEED", 75.0).unwrap();
        assert!((p.land_speed_mps - 0.75).abs() < 1e-6);

        p.set_ap_by_name("LOIT_SPEED", 1800.0).unwrap();
        assert!((p.loit_speed_mps - 18.0).abs() < 1e-5);

        p.set_ap_by_name("TECS_CRUISE_THR", 60.0).unwrap();
        assert!((p.tecs_cruise_thr - 0.60).abs() < 1e-6);

        p.set_ap_by_name("Q_TRANSITION_MS", 7500.0).unwrap();
        assert!((p.q_transition_s - 7.5).abs() < 1e-5);

        p.set_ap_by_name("RALLY_LIMIT_KM", 12.5).unwrap();
        assert!((p.rally_limit_m - 12500.0).abs() < 1e-3);
    }

    #[test]
    fn all_86_params_roundtrip_and_range_checks() {
        let mut p = CoreParams::default();
        for (idx, meta) in PARAM_TABLE.iter().enumerate() {
            // 越界拒绝
            let below = meta.min - 1.0;
            assert_eq!(
                p.set_ap_by_name(meta.ap_name, below),
                Err(ParamError::OutOfRange),
                "param {} should reject below min {}",
                meta.ap_name,
                below
            );
            let above = meta.max + 1.0;
            assert_eq!(
                p.set_ap_by_name(meta.ap_name, above),
                Err(ParamError::OutOfRange),
                "param {} should reject above max {}",
                meta.ap_name,
                above
            );
            // 写入边界 min 与 max 均应成功回读
            for &target in &[meta.min, meta.max] {
                let written_idx = p.set_ap_by_name(meta.ap_name, target).unwrap();
                assert_eq!(written_idx, idx);
                let (_, got) = p.get_ap_by_index(idx).unwrap();
                let tol = 1e-3 * target.abs().max(1.0);
                assert!(
                    (got - target).abs() <= tol,
                    "param {} roundtrip failed: wrote {}, got {}",
                    meta.ap_name,
                    target,
                    got
                );
            }
        }
    }

    #[test]
    fn ap_names_respect_mavlink_16_byte_limit() {
        for meta in PARAM_TABLE {
            assert!(
                !meta.ap_name.is_empty() && meta.ap_name.len() <= 16,
                "param {} violates 1..=16 byte limit",
                meta.ap_name
            );
            assert!(meta.ap_name.is_ascii(), "param {} must be ASCII", meta.ap_name);
        }
    }

    #[test]
    fn rejects_nan_and_out_of_range() {
        let mut p = CoreParams::default();
        assert_eq!(
            p.set_ap_by_name("ATC_RAT_RLL_P", f32::NAN),
            Err(ParamError::NonFinite)
        );
        assert_eq!(
            p.set_ap_by_name("FENCE_ALT_MAX", f32::INFINITY),
            Err(ParamError::NonFinite)
        );
        assert_eq!(
            p.set_ap_by_name("ATC_RAT_RLL_P", 5.0),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(
            p.set_ap_by_name("NO_SUCH_PARAM", 1.0),
            Err(ParamError::NotFound)
        );
    }

    #[test]
    fn v04_calibration_power_safety_and_dshot_params_work() {
        let mut p = CoreParams::const_default();
        assert_eq!(p.accel_offsets(), [0.0, 0.0, 0.0]);
        assert_eq!(p.accel_scales(), [1.0, 1.0, 1.0]);
        assert_eq!(p.gyro_offsets(), [0.0, 0.0, 0.0]);
        assert_eq!(p.compass_offsets(), [0.0, 0.0, 0.0]);
        assert_eq!(p.compass_diagonals(), [1.0, 1.0, 1.0]);
        assert_eq!(p.batt_monitor, 4);
        assert!((p.batt_volt_mult - 18.0).abs() < 1e-6);
        assert!((p.batt_amp_pervlt - 24.0).abs() < 1e-6);
        assert!((p.batt_amp_offset - 0.0).abs() < 1e-6);
        assert!(!p.brd_safety_deflt);
        assert_eq!(p.ntf_buzz_types, 1);
        assert_eq!(p.mot_pwm_type, 0);

        // 写入传感器校准参数
        assert_eq!(p.set_ap_by_name("INS_ACCOFFS_X", -0.15).unwrap(), 64);
        assert_eq!(p.set_ap_by_name("INS_ACCOFFS_Y", 0.22).unwrap(), 65);
        assert_eq!(p.set_ap_by_name("INS_ACCOFFS_Z", -0.08).unwrap(), 66);
        assert_eq!(p.set_ap_by_name("INS_ACCSCAL_X", 1.012).unwrap(), 67);
        assert_eq!(p.set_ap_by_name("INS_ACCSCAL_Y", 0.991).unwrap(), 68);
        assert_eq!(p.set_ap_by_name("INS_ACCSCAL_Z", 1.005).unwrap(), 69);
        assert_eq!(p.set_ap_by_name("INS_GYROFFS_X", 0.004).unwrap(), 70);
        assert_eq!(p.set_ap_by_name("INS_GYROFFS_Y", -0.003).unwrap(), 71);
        assert_eq!(p.set_ap_by_name("INS_GYROFFS_Z", 0.002).unwrap(), 72);
        assert_eq!(p.set_ap_by_name("COMPASS_OFS_X", 145.5).unwrap(), 73);
        assert_eq!(p.set_ap_by_name("COMPASS_OFS_Y", -82.0).unwrap(), 74);
        assert_eq!(p.set_ap_by_name("COMPASS_OFS_Z", 310.25).unwrap(), 75);
        assert_eq!(p.set_ap_by_name("COMPASS_DIA_X", 1.04).unwrap(), 76);
        assert_eq!(p.set_ap_by_name("COMPASS_DIA_Y", 0.96).unwrap(), 77);
        assert_eq!(p.set_ap_by_name("COMPASS_DIA_Z", 1.02).unwrap(), 78);

        assert!((p.accel_offsets()[0] - (-0.15)).abs() < 1e-6);
        assert!((p.accel_scales()[2] - 1.005).abs() < 1e-6);
        assert!((p.gyro_offsets()[1] - (-0.003)).abs() < 1e-6);
        assert!((p.compass_offsets()[2] - 310.25).abs() < 1e-4);
        assert!((p.compass_diagonals()[0] - 1.04).abs() < 1e-6);

        // 电源监测 / 安全开关 / 蜂鸣器 / DShot
        assert_eq!(p.set_ap_by_name("BATT_MONITOR", 4.0).unwrap(), 79);
        assert_eq!(p.set_ap_by_name("BATT_VOLT_MULT", 18.18).unwrap(), 80);
        assert_eq!(p.set_ap_by_name("BATT_AMP_PERVLT", 36.36).unwrap(), 81);
        assert_eq!(p.set_ap_by_name("BATT_AMP_OFFSET", -0.05).unwrap(), 82);
        assert_eq!(p.set_ap_by_name("BRD_SAFETY_DEFLT", 1.0).unwrap(), 83);
        assert_eq!(p.set_ap_by_name("NTF_BUZZ_TYPES", 3.0).unwrap(), 84);
        assert_eq!(p.set_ap_by_name("MOT_PWM_TYPE", 6.0).unwrap(), 85);

        assert_eq!(p.batt_monitor, 4);
        assert!((p.batt_volt_mult - 18.18).abs() < 1e-5);
        assert!((p.batt_amp_pervlt - 36.36).abs() < 1e-5);
        assert!((p.batt_amp_offset - (-0.05)).abs() < 1e-6);
        assert!(p.brd_safety_deflt);
        assert_eq!(p.ntf_buzz_types, 3);
        assert_eq!(p.mot_pwm_type, 6);
    }

    #[test]
    fn crc32_matches_standard_test_vector() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn ardupilot_devid_encoding_matches_official_decode_devid_vectors() {
        // 官方 decode_devid.py 实测样例：
        // INS_ACC_ID:     SPI(2), bus=1, addr=1, devtype=0x34(ICM42688) => 3408138
        let icm = devid::make_devid(devid::BUS_TYPE_SPI, 1, 1, devid::DEVTYPE_INS_ICM42688);
        assert_eq!(icm, 3_408_138);
        assert_eq!(devid::decode_devid(icm), (2, 1, 1, 0x34));

        // COMPASS_DEV_ID: I2C(1), bus=0, addr=0x0D, devtype=0x0D(QMC5883L) => 855297
        let qmc = devid::make_devid(devid::BUS_TYPE_I2C, 0, 0x0D, devid::DEVTYPE_QMC5883L);
        assert_eq!(qmc, 855_297);
        assert_eq!(devid::decode_devid(qmc), (1, 0, 0x0D, 0x0D));

        // 所有 24-bit DEVID 经 CoreParams f32 参数往返后必须零精度损失
        let mut p = CoreParams::const_default();
        let rm = devid::make_devid(devid::BUS_TYPE_SPI, 2, 1, devid::DEVTYPE_RM3100);
        let idx = p.set_ap_by_name("COMPASS_DEV_ID", rm as f32).unwrap();
        let (_, back) = p.get_ap_by_index(idx).unwrap();
        assert_eq!(back as u32, rm);
    }
}
