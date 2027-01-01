//! 单一职责：写入开机头（`FMT` / `PARM`）与各类型化 DataFlash 记录。

use rp_ap_compat::dataflash::{
    df_encode_att, df_encode_baro, df_encode_ev, df_encode_fmt_spec, df_encode_gps, df_encode_imu,
    df_encode_mag, df_encode_mode, df_encode_msg, df_encode_parm, df_encode_rcou, df_encode_vibe,
    df_encode_xkf1, DF_EXTENDED_FMTS, DF_LEN_ATT, DF_LEN_BARO, DF_LEN_EV, DF_LEN_FMT, DF_LEN_GPS,
    DF_LEN_IMU, DF_LEN_MAG, DF_LEN_MODE, DF_LEN_MSG, DF_LEN_PARM, DF_LEN_RCOU, DF_LEN_VIBE,
    DF_LEN_XKF1, DF_STANDARD_FMTS,
};
use rp_params::CoreParams;

use super::BlackboxStore;
use crate::DataFlashRing;

impl<const RAM_CAP: usize> BlackboxStore<RAM_CAP> {
    /// 写入标准 ArduPilot DataFlash 开机头（全量 `FMT` 表 + 全量 `PARM` + 启动 `MSG`）
    ///
    /// 调用时会重置当前会话的片上 RAM 视图与 SD 暂存环，确保文件首字节恒为 `0xA3 0x95 0x80`。
    pub fn write_boot_header(&mut self, params: &CoreParams, msg: &str) {
        self.write_boot_header_at(0, params, msg);
    }

    /// 带指定时间戳（微秒）写入开机头
    pub fn write_boot_header_at(&mut self, time_us: u64, params: &CoreParams, msg: &str) {
        self.sd_stage = DataFlashRing::new();
        self.ram_len = 0;
        self.ram_dropped_bytes = 0;
        self.total_records = 0;
        self.isb_seq = 0;

        let mut fmt = [0u8; DF_LEN_FMT];
        for spec in DF_STANDARD_FMTS.iter().chain(DF_EXTENDED_FMTS) {
            df_encode_fmt_spec(spec, &mut fmt);
            self.push_record(&fmt);
        }

        let mut parm = [0u8; DF_LEN_PARM];
        for i in 0..CoreParams::param_count() {
            if let Some((meta, val)) = params.get_ap_by_index(i) {
                df_encode_parm(time_us, meta.ap_name, val, &mut parm);
                self.push_record(&parm);
            }
        }

        if !msg.is_empty() {
            self.log_msg(time_us, msg);
        }
    }

    /// 记录 `IMU`（格式 `QffffffI`，角速度 rad/s，加速度 m/s²，传感器实例号 `instance`）
    pub fn log_imu(
        &mut self,
        time_us: u64,
        gyr_rad_s: [f32; 3],
        acc_mps2: [f32; 3],
        instance: u32,
    ) -> bool {
        let mut rec = [0u8; DF_LEN_IMU];
        df_encode_imu(
            time_us,
            gyr_rad_s[0],
            gyr_rad_s[1],
            gyr_rad_s[2],
            acc_mps2[0],
            acc_mps2[1],
            acc_mps2[2],
            instance,
            &mut rec,
        );
        self.push_record(&rec)
    }

    /// 记录 `BARO`（格式 `Qffh`，海拔 m，绝对气压 Pa，温度 cdegC）
    pub fn log_baro(&mut self, time_us: u64, alt_m: f32, press_pa: f32, temp_cdegc: i16) -> bool {
        let mut rec = [0u8; DF_LEN_BARO];
        df_encode_baro(time_us, alt_m, press_pa, temp_cdegc, &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `MAG`（格式 `Qhhh`，磁场 mGauss）
    pub fn log_mag(&mut self, time_us: u64, mag_mgauss: [i16; 3]) -> bool {
        let mut rec = [0u8; DF_LEN_MAG];
        df_encode_mag(
            time_us,
            mag_mgauss[0],
            mag_mgauss[1],
            mag_mgauss[2],
            &mut rec,
        );
        self.push_record(&rec)
    }

    /// 记录 `ATT`（格式 `Qffffff`，目标与当前欧拉角，单位度）
    #[allow(clippy::too_many_arguments)]
    pub fn log_att(
        &mut self,
        time_us: u64,
        des_roll_deg: f32,
        roll_deg: f32,
        des_pitch_deg: f32,
        pitch_deg: f32,
        des_yaw_deg: f32,
        yaw_deg: f32,
    ) -> bool {
        let mut rec = [0u8; DF_LEN_ATT];
        df_encode_att(
            time_us,
            des_roll_deg,
            roll_deg,
            des_pitch_deg,
            pitch_deg,
            des_yaw_deg,
            yaw_deg,
            &mut rec,
        );
        self.push_record(&rec)
    }

    /// 记录 `RCOU`（格式 `QHHHH`，4 通道 PWM 输出）
    pub fn log_rcou(&mut self, time_us: u64, pwm: &[u16; 16]) -> bool {
        let mut rec = [0u8; DF_LEN_RCOU];
        df_encode_rcou(time_us, pwm[0], pwm[1], pwm[2], pwm[3], &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `MSG`（格式 `QZ`，最多 64 字节文本消息）
    pub fn log_msg(&mut self, time_us: u64, msg: &str) -> bool {
        let mut rec = [0u8; DF_LEN_MSG];
        df_encode_msg(time_us, msg, &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `GPS`（格式 `QBBBfiiiff`，定位状态、星数、Fix、HDOP、degE7 经纬度、mm 高度、地速与垂速）
    #[allow(clippy::too_many_arguments)]
    pub fn log_gps(
        &mut self,
        time_us: u64,
        status: u8,
        nsats: u8,
        fix: u8,
        hdop: f32,
        lat_e7: i32,
        lng_e7: i32,
        alt_mm: i32,
        spd_mps: f32,
        vz_mps: f32,
    ) -> bool {
        let mut rec = [0u8; DF_LEN_GPS];
        df_encode_gps(
            time_us, status, nsats, fix, hdop, lat_e7, lng_e7, alt_mm, spd_mps, vz_mps, &mut rec,
        );
        self.push_record(&rec)
    }

    /// 记录 `MODE`（格式 `QBB`，飞行模式与切换原因）
    pub fn log_mode(&mut self, time_us: u64, mode: u8, reason: u8) -> bool {
        let mut rec = [0u8; DF_LEN_MODE];
        df_encode_mode(time_us, mode, reason, &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `EV`（格式 `QB`，离散飞行事件 ID）
    pub fn log_ev(&mut self, time_us: u64, id: u8) -> bool {
        let mut rec = [0u8; DF_LEN_EV];
        df_encode_ev(time_us, id, &mut rec);
        self.push_record(&rec)
    }

    /// 记录 `VIBE`（格式 `QfffI`，三轴振动加速度 m/s² 与削波计数）
    pub fn log_vibe(&mut self, time_us: u64, vibe_mps2: [f32; 3], clip: u32) -> bool {
        let mut rec = [0u8; DF_LEN_VIBE];
        df_encode_vibe(
            time_us,
            vibe_mps2[0],
            vibe_mps2[1],
            vibe_mps2[2],
            clip,
            &mut rec,
        );
        self.push_record(&rec)
    }

    /// 记录 `XKF1`（格式 `Qffffff`，ESKF 欧拉角 deg 与 NED 速度 m/s）
    pub fn log_xkf1(&mut self, time_us: u64, rpy_deg: [f32; 3], vel_ned_mps: [f32; 3]) -> bool {
        let mut rec = [0u8; DF_LEN_XKF1];
        df_encode_xkf1(
            time_us,
            rpy_deg[0],
            rpy_deg[1],
            rpy_deg[2],
            vel_ned_mps[0],
            vel_ned_mps[1],
            vel_ned_mps[2],
            &mut rec,
        );
        self.push_record(&rec)
    }
}
