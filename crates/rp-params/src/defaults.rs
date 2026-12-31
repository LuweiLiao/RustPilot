//! `CoreParams` 出厂默认值与“恢复默认但保留硬件标识”。

use crate::{devid, CoreParams, RC_OPTION_DO_NOTHING};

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
            brd_safety_deflt: true,
            ntf_buzz_types: 1,
            mot_pwm_type: 6,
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
            // 108..248 Mission Planner full UI parameters (v0.8)
            rcmap: [1, 2, 3, 4],
            rc_options: 0,
            rc_min: [1000; 8],
            rc_trim: [1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500],
            rc_max: [2000; 8],
            rc_rev: [0; 8],
            servo_func: [33, 34, 35, 36, 0, 0, 0, 0],
            servo_min: [1100; 8],
            servo_trim: [1500; 8],
            servo_max: [1900; 8],
            servo_rev: [0; 8],
            fltmode_ch: 5,
            fltmode: [0, 2, 5, 6, 9, 3],
            simple_modes: 0,
            super_simple: 0,
            compass_enable: true,
            compass_use2: false,
            compass_use3: false,
            compass_prio2_id: 0,
            compass_prio3_id: 0,
            compass_extern: [0; 3],
            compass_orient: [0; 3],
            compass_autodec: true,
            compass_dec_rad: 0.0,
            compass_learn: 0,
            compass_cal_fit: 16.0,
            fs_thr_value: 975,
            fs_gcs_enable: 0,
            fs_ekf_action: 1,
            fs_ekf_thresh: 0.8,
            batt_fs_low_act: 2,
            batt_fs_crt_act: 1,
            batt_capacity_mah: 5200,
            batt_arm_volt: 0.0,
            batt_volt_pin: 14,
            batt_curr_pin: 15,
            log_bitmask: 176_126,
            angle_max_deg: 45.0,
            pilot_speed_up_mps: 2.5,
            pilot_accel_z_mps2: 2.5,
            pilot_y_rate_dps: 200.0,
            atc_rat_rll_imax: 0.5,
            atc_rat_rll_fltt: 20.0,
            atc_rat_pit_imax: 0.5,
            atc_rat_pit_fltt: 20.0,
            atc_rat_pit_fltd: 20.0,
            atc_rat_yaw_imax: 0.5,
            atc_rat_yaw_flte: 2.5,
            psc_accz_p: 0.5,
            psc_accz_i: 1.0,
            psc_accz_d: 0.0,
            mot_spin_max: 0.95,
            mot_yaw_headroom: 200,
            ins_use: [true, true, true],
            serial0_protocol: 2,
            serial0_baud: 115,
            serial1_protocol: 2,
            serial1_baud: 57,
            serial3_protocol: 5,
            serial3_baud: 115,
            serial4_protocol: 33,
            serial5_protocol: 23,
            osd_type: 5,
            rc5_option: RC_OPTION_DO_NOTHING,
            rc6_option: RC_OPTION_DO_NOTHING,
            rc7_option: RC_OPTION_DO_NOTHING,
            rc8_option: RC_OPTION_DO_NOTHING,
        }
    }

    /// 恢复出厂默认可调参数，同时保留硬件自动探测的 24-bit DEVID、板型与启动计数（对应 MP Reset to Default）
    pub fn reset_preserving_hw_ids(&mut self) {
        let mut fresh = Self::const_default();
        fresh.brd_type = self.brd_type;
        fresh.brd_serial_num = self.brd_serial_num;
        fresh.stat_bootcnt = self.stat_bootcnt;
        fresh.ins_acc_id = self.ins_acc_id;
        fresh.ins_gyr_id = self.ins_gyr_id;
        fresh.ins_acc2_id = self.ins_acc2_id;
        fresh.ins_gyr2_id = self.ins_gyr2_id;
        fresh.ins_acc3_id = self.ins_acc3_id;
        fresh.ins_gyr3_id = self.ins_gyr3_id;
        fresh.compass_dev_id = self.compass_dev_id;
        fresh.compass_dev_id2 = self.compass_dev_id2;
        fresh.compass_dev_id3 = self.compass_dev_id3;
        fresh.compass_prio1_id = self.compass_prio1_id;
        fresh.compass_prio2_id = self.compass_prio2_id;
        fresh.compass_prio3_id = self.compass_prio3_id;
        fresh.baro1_devid = self.baro1_devid;
        fresh.baro2_devid = self.baro2_devid;
        *self = fresh;
    }
}

impl Default for CoreParams {
    fn default() -> Self {
        Self::const_default()
    }
}
