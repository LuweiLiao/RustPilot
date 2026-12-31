//! 按 ArduPilot 参数名写入 `CoreParams` 字段（校验后换算为 SI 单位）。

use crate::{CoreParams, ParamError, PARAM_TABLE};

impl CoreParams {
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
            // 108..113 RC Mapping & Options
            108..=111 => self.rcmap[idx - 108] = si as u8,
            112 => self.rc_options = si as u16,
            // 113..145 RC1..RC8 Calibration
            113..=144 => {
                let ch = (idx - 113) / 4;
                match (idx - 113) % 4 {
                    0 => self.rc_min[ch] = si as u16,
                    1 => self.rc_trim[ch] = si as u16,
                    2 => self.rc_max[ch] = si as u16,
                    _ => self.rc_rev[ch] = if si >= 0.5 { 1 } else { 0 },
                }
            }
            // 145..185 SERVO1..SERVO8 Output Table
            145..=184 => {
                let ch = (idx - 145) / 5;
                match (idx - 145) % 5 {
                    0 => self.servo_func[ch] = si as i16,
                    1 => self.servo_min[ch] = si as u16,
                    2 => self.servo_trim[ch] = si as u16,
                    3 => self.servo_max[ch] = si as u16,
                    _ => self.servo_rev[ch] = if si >= 0.5 { 1 } else { 0 },
                }
            }
            // 185..194 Flight Modes
            185 => self.fltmode_ch = si as u8,
            186..=191 => self.fltmode[idx - 186] = si as u8,
            192 => self.simple_modes = si as u8,
            193 => self.super_simple = si as u8,
            // 194..209 Compass Full Cards
            194 => self.compass_enable = si >= 0.5,
            195 => self.compass_use2 = si >= 0.5,
            196 => self.compass_use3 = si >= 0.5,
            197 => self.compass_prio2_id = si as u32,
            198 => self.compass_prio3_id = si as u32,
            199..=201 => self.compass_extern[idx - 199] = if si >= 0.5 { 1 } else { 0 },
            202..=204 => self.compass_orient[idx - 202] = si as u8,
            205 => self.compass_autodec = si >= 0.5,
            206 => self.compass_dec_rad = si,
            207 => self.compass_learn = si as u8,
            208 => self.compass_cal_fit = si,
            // 209..220 FailSafe, Battery & Logging
            209 => self.fs_thr_value = si as u16,
            210 => self.fs_gcs_enable = si as u8,
            211 => self.fs_ekf_action = si as u8,
            212 => self.fs_ekf_thresh = si,
            213 => self.batt_fs_low_act = si as u8,
            214 => self.batt_fs_crt_act = si as u8,
            215 => self.batt_capacity_mah = si as u32,
            216 => self.batt_arm_volt = si,
            217 => self.batt_volt_pin = si as i8,
            218 => self.batt_curr_pin = si as i8,
            219 => self.log_bitmask = si as u32,
            // 220..248 Extended Tuning, INS & Serial/OSD
            220 => self.angle_max_deg = si,
            221 => self.pilot_speed_up_mps = si,
            222 => self.pilot_accel_z_mps2 = si,
            223 => self.pilot_y_rate_dps = si,
            224 => self.atc_rat_rll_imax = si,
            225 => self.atc_rat_rll_fltt = si,
            226 => self.atc_rat_pit_imax = si,
            227 => self.atc_rat_pit_fltt = si,
            228 => self.atc_rat_pit_fltd = si,
            229 => self.atc_rat_yaw_imax = si,
            230 => self.atc_rat_yaw_flte = si,
            231 => self.psc_accz_p = si,
            232 => self.psc_accz_i = si,
            233 => self.psc_accz_d = si,
            234 => self.mot_spin_max = si,
            235 => self.mot_yaw_headroom = si as u16,
            236..=238 => self.ins_use[idx - 236] = si >= 0.5,
            239 => self.serial0_protocol = si as i8,
            240 => self.serial0_baud = si as u16,
            241 => self.serial1_protocol = si as i8,
            242 => self.serial1_baud = si as u16,
            243 => self.serial3_protocol = si as i8,
            244 => self.serial3_baud = si as u16,
            245 => self.serial4_protocol = si as i8,
            246 => self.serial5_protocol = si as i8,
            247 => self.osd_type = si as u8,
            248 => self.rc5_option = si as u16,
            249 => self.rc6_option = si as u16,
            250 => self.rc7_option = si as u16,
            251 => self.rc8_option = si as u16,
            _ => return Err(ParamError::NotFound),
        }
        Ok(idx)
    }
}
