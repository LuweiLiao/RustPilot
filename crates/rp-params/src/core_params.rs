//! `CoreParams` 结构体定义、RCx_OPTION 常量与只读访问器。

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

    // --- 108..248: Mission Planner 全页面参数（RC 校准、舵机输出、6 段模式、罗盘、失控、扩展调参、串口）(v0.8) ---
    pub rcmap: [u8; 4],
    pub rc_options: u16,
    pub rc_min: [u16; 8],
    pub rc_trim: [u16; 8],
    pub rc_max: [u16; 8],
    pub rc_rev: [u8; 8],
    pub servo_func: [i16; 8],
    pub servo_min: [u16; 8],
    pub servo_trim: [u16; 8],
    pub servo_max: [u16; 8],
    pub servo_rev: [u8; 8],
    pub fltmode_ch: u8,
    pub fltmode: [u8; 6],
    pub simple_modes: u8,
    pub super_simple: u8,
    pub compass_enable: bool,
    pub compass_use2: bool,
    pub compass_use3: bool,
    pub compass_prio2_id: u32,
    pub compass_prio3_id: u32,
    pub compass_extern: [u8; 3],
    pub compass_orient: [u8; 3],
    pub compass_autodec: bool,
    pub compass_dec_rad: f32,
    pub compass_learn: u8,
    pub compass_cal_fit: f32,
    pub fs_thr_value: u16,
    pub fs_gcs_enable: u8,
    pub fs_ekf_action: u8,
    pub fs_ekf_thresh: f32,
    pub batt_fs_low_act: u8,
    pub batt_fs_crt_act: u8,
    pub batt_capacity_mah: u32,
    pub batt_arm_volt: f32,
    pub batt_volt_pin: i8,
    pub batt_curr_pin: i8,
    pub log_bitmask: u32,
    pub angle_max_deg: f32,
    pub pilot_speed_up_mps: f32,
    pub pilot_accel_z_mps2: f32,
    pub pilot_y_rate_dps: f32,
    pub atc_rat_rll_imax: f32,
    pub atc_rat_rll_fltt: f32,
    pub atc_rat_pit_imax: f32,
    pub atc_rat_pit_fltt: f32,
    pub atc_rat_pit_fltd: f32,
    pub atc_rat_yaw_imax: f32,
    pub atc_rat_yaw_flte: f32,
    pub psc_accz_p: f32,
    pub psc_accz_i: f32,
    pub psc_accz_d: f32,
    pub mot_spin_max: f32,
    pub mot_yaw_headroom: u16,
    pub ins_use: [bool; 3],
    pub serial0_protocol: i8,
    pub serial0_baud: u16,
    pub serial1_protocol: i8,
    pub serial1_baud: u16,
    pub serial3_protocol: i8,
    pub serial3_baud: u16,
    pub serial4_protocol: i8,
    pub serial5_protocol: i8,
    pub osd_type: u8,
    /// Auxiliary switch options for RC5..RC8 (ArduPilot RCx_OPTION values).
    pub rc5_option: u16,
    pub rc6_option: u16,
    pub rc7_option: u16,
    pub rc8_option: u16,
}

pub const RC_OPTION_DO_NOTHING: u16 = 0;
pub const RC_OPTION_MOTOR_ESTOP: u16 = 31;
pub const RC_OPTION_MOTOR_INTERLOCK: u16 = 32;
pub const RC_OPTION_ARM_DISARM: u16 = 41;
pub const RC_OPTION_ARM_DISARM_AIRMODE: u16 = 153;

impl CoreParams {
    pub const fn rc_aux_option(&self, channel: usize) -> u16 {
        match channel {
            5 => self.rc5_option,
            6 => self.rc6_option,
            7 => self.rc7_option,
            8 => self.rc8_option,
            _ => RC_OPTION_DO_NOTHING,
        }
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
}
