//! 按索引读取 `CoreParams` 字段，并换算为 ArduPilot 单位。

use crate::{CoreParams, ParamMeta, PARAM_TABLE};

impl CoreParams {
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
            12 => {
                if self.harmonic_notch_enable {
                    1.0
                } else {
                    0.0
                }
            }
            13 => self.frame_class as f32,
            14 => self.alloc_mode as f32,
            15 => {
                if self.scr_enable {
                    1.0
                } else {
                    0.0
                }
            }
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
            42 => {
                if self.q_enable {
                    1.0
                } else {
                    0.0
                }
            }
            43 => self.q_transition_s,
            44 => self.q_assist_speed_mps,
            // 45..51 GeoFence & Rally
            45 => {
                if self.fence_enable {
                    1.0
                } else {
                    0.0
                }
            }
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
            57 => {
                if self.ek3_enable {
                    1.0
                } else {
                    0.0
                }
            }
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
            83 => {
                if self.brd_safety_deflt {
                    1.0
                } else {
                    0.0
                }
            }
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
            101 => {
                if self.compass_use {
                    1.0
                } else {
                    0.0
                }
            }
            102 => self.baro1_devid as f32,
            103 => self.baro2_devid as f32,
            104 => self.mot_spin_arm,
            105 => self.mot_spin_min,
            106 => self.atc_rat_rll_fltd,
            107 => self.log_backend_type as f32,
            // 108..113 RC Mapping & Options
            108..=111 => self.rcmap[idx - 108] as f32,
            112 => self.rc_options as f32,
            // 113..145 RC1..RC8 Calibration
            113..=144 => {
                let ch = (idx - 113) / 4;
                match (idx - 113) % 4 {
                    0 => self.rc_min[ch] as f32,
                    1 => self.rc_trim[ch] as f32,
                    2 => self.rc_max[ch] as f32,
                    _ => self.rc_rev[ch] as f32,
                }
            }
            // 145..185 SERVO1..SERVO8 Output Table
            145..=184 => {
                let ch = (idx - 145) / 5;
                match (idx - 145) % 5 {
                    0 => self.servo_func[ch] as f32,
                    1 => self.servo_min[ch] as f32,
                    2 => self.servo_trim[ch] as f32,
                    3 => self.servo_max[ch] as f32,
                    _ => self.servo_rev[ch] as f32,
                }
            }
            // 185..194 Flight Modes
            185 => self.fltmode_ch as f32,
            186..=191 => self.fltmode[idx - 186] as f32,
            192 => self.simple_modes as f32,
            193 => self.super_simple as f32,
            // 194..209 Compass Full Cards
            194 => {
                if self.compass_enable {
                    1.0
                } else {
                    0.0
                }
            }
            195 => {
                if self.compass_use2 {
                    1.0
                } else {
                    0.0
                }
            }
            196 => {
                if self.compass_use3 {
                    1.0
                } else {
                    0.0
                }
            }
            197 => self.compass_prio2_id as f32,
            198 => self.compass_prio3_id as f32,
            199..=201 => self.compass_extern[idx - 199] as f32,
            202..=204 => self.compass_orient[idx - 202] as f32,
            205 => {
                if self.compass_autodec {
                    1.0
                } else {
                    0.0
                }
            }
            206 => self.compass_dec_rad,
            207 => self.compass_learn as f32,
            208 => self.compass_cal_fit,
            // 209..220 FailSafe, Battery & Logging
            209 => self.fs_thr_value as f32,
            210 => self.fs_gcs_enable as f32,
            211 => self.fs_ekf_action as f32,
            212 => self.fs_ekf_thresh,
            213 => self.batt_fs_low_act as f32,
            214 => self.batt_fs_crt_act as f32,
            215 => self.batt_capacity_mah as f32,
            216 => self.batt_arm_volt,
            217 => self.batt_volt_pin as f32,
            218 => self.batt_curr_pin as f32,
            219 => self.log_bitmask as f32,
            // 220..248 Extended Tuning, INS & Serial/OSD
            220 => self.angle_max_deg,
            221 => self.pilot_speed_up_mps,
            222 => self.pilot_accel_z_mps2,
            223 => self.pilot_y_rate_dps,
            224 => self.atc_rat_rll_imax,
            225 => self.atc_rat_rll_fltt,
            226 => self.atc_rat_pit_imax,
            227 => self.atc_rat_pit_fltt,
            228 => self.atc_rat_pit_fltd,
            229 => self.atc_rat_yaw_imax,
            230 => self.atc_rat_yaw_flte,
            231 => self.psc_accz_p,
            232 => self.psc_accz_i,
            233 => self.psc_accz_d,
            234 => self.mot_spin_max,
            235 => self.mot_yaw_headroom as f32,
            236..=238 => {
                if self.ins_use[idx - 236] {
                    1.0
                } else {
                    0.0
                }
            }
            239 => self.serial0_protocol as f32,
            240 => self.serial0_baud as f32,
            241 => self.serial1_protocol as f32,
            242 => self.serial1_baud as f32,
            243 => self.serial3_protocol as f32,
            244 => self.serial3_baud as f32,
            245 => self.serial4_protocol as f32,
            246 => self.serial5_protocol as f32,
            247 => self.osd_type as f32,
            248 => self.rc5_option as f32,
            249 => self.rc6_option as f32,
            250 => self.rc7_option as f32,
            251 => self.rc8_option as f32,
            _ => return None,
        };
        Some((meta, meta.si_to_ap(si)))
    }
}
