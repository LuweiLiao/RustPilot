//! 固定翼总能量控制系统（TECS）：比总能驱动油门，比能平衡驱动俯仰角。

use super::GRAVITY_MPS2;
use rp_math::clamp_f32;

/// TECS 配置参数
#[derive(Copy, Clone, Debug)]
pub struct TecsConfig {
    pub cruise_airspeed_mps: f32,
    pub min_airspeed_mps: f32,
    pub max_airspeed_mps: f32,
    pub cruise_throttle: f32,
    pub min_throttle: f32,
    pub max_throttle: f32,
    pub min_pitch_rad: f32,
    pub max_pitch_rad: f32,
    pub max_climb_mps: f32,
    pub max_sink_mps: f32,
    pub time_const_s: f32,
    pub throttle_damping: f32,
    pub pitch_damping: f32,
    pub integrator_gain: f32,
    /// 速度-高度权重 `[0.0..=2.0]`（0=纯高度优先，1=均衡，2=纯空速优先）
    pub speed_weight: f32,
}

impl Default for TecsConfig {
    fn default() -> Self {
        Self {
            cruise_airspeed_mps: 16.0,
            min_airspeed_mps: 10.0,
            max_airspeed_mps: 26.0,
            cruise_throttle: 0.55,
            min_throttle: 0.0,
            max_throttle: 1.0,
            min_pitch_rad: -0.35,
            max_pitch_rad: 0.40,
            max_climb_mps: 5.0,
            max_sink_mps: 4.0,
            time_const_s: 5.0,
            throttle_damping: 0.45,
            pitch_damping: 0.30,
            integrator_gain: 0.12,
            speed_weight: 1.0,
        }
    }
}

/// TECS 单步输出（含比总能 E 与比能平衡 B 诊断量）
#[derive(Copy, Clone, Debug, Default)]
pub struct TecsOutput {
    pub throttle: f32,
    pub pitch_rad: f32,
    pub spe_err: f32,
    pub ske_err: f32,
    pub ste_err: f32,
    pub seb_err: f32,
}

/// 总能量控制系统（比总能 $E = gh + \frac{1}{2}V^2$ 驱动油门，比能平衡 $B = w_h gh - w_v \frac{1}{2}V^2$ 驱动俯仰角）
#[derive(Copy, Clone, Debug)]
pub struct TecsController {
    pub config: TecsConfig,
    thr_int: f32,
    pitch_int: f32,
    prev_airspeed: f32,
    initialized: bool,
}

impl Default for TecsController {
    fn default() -> Self {
        Self::new(TecsConfig::default())
    }
}

impl TecsController {
    pub const fn new(config: TecsConfig) -> Self {
        Self {
            config,
            thr_int: 0.0,
            pitch_int: 0.0,
            prev_airspeed: config.cruise_airspeed_mps,
            initialized: false,
        }
    }

    pub fn reset(&mut self) {
        self.thr_int = 0.0;
        self.pitch_int = 0.0;
        self.prev_airspeed = self.config.cruise_airspeed_mps;
        self.initialized = false;
    }

    /// 执行一步 TECS 能量分配更新（`alt_m`、`climb_mps` 均以向上为正）
    pub fn update(
        &mut self,
        dt_s: f32,
        dem_alt_m: f32,
        dem_airspeed_mps: f32,
        alt_m: f32,
        climb_mps: f32,
        airspeed_mps: f32,
    ) -> TecsOutput {
        let dt = clamp_f32(dt_s, 1e-4, 0.2);
        let tc = self.config.time_const_s.max(0.5);

        let v_dem = clamp_f32(
            dem_airspeed_mps,
            self.config.min_airspeed_mps,
            self.config.max_airspeed_mps,
        );
        let v_cur = clamp_f32(airspeed_mps, 1.0, self.config.max_airspeed_mps * 2.0);
        let v_dot = if self.initialized {
            clamp_f32((v_cur - self.prev_airspeed) / dt, -10.0, 10.0)
        } else {
            0.0
        };
        self.prev_airspeed = v_cur;
        self.initialized = true;

        // 1. 比势能 (SPE = g*h) 与 比动能 (SKE = 0.5*V^2) 及其变化率
        let spe_err = GRAVITY_MPS2 * (dem_alt_m - alt_m);
        let ske_err = 0.5 * (v_dem * v_dem - v_cur * v_cur);

        let climb_dem = clamp_f32(
            (dem_alt_m - alt_m) / tc,
            -self.config.max_sink_mps,
            self.config.max_climb_mps,
        );
        let v_dot_dem = clamp_f32((v_dem - v_cur) / tc, -3.5, 3.5);

        let spe_dot_dem = GRAVITY_MPS2 * climb_dem;
        let ske_dot_dem = v_cur * v_dot_dem;
        let spe_dot = GRAVITY_MPS2 * climb_mps;
        let ske_dot = v_cur * v_dot;

        // 2. 比总能 (STE) -> 油门控制
        let ste_err = spe_err + ske_err;
        let ste_dot_dem = spe_dot_dem + ske_dot_dem;
        let ste_dot_err = ste_dot_dem - (spe_dot + ske_dot);
        let ste_rate_max = (GRAVITY_MPS2 * self.config.max_climb_mps).max(10.0);

        let thr_ff = self.config.cruise_throttle + ste_dot_dem / (2.0 * ste_rate_max);
        let thr_p = 0.5 * ste_err / (tc * ste_rate_max);
        let thr_d = self.config.throttle_damping * ste_dot_err / ste_rate_max;
        let thr_raw = thr_ff + thr_p + thr_d + self.thr_int;
        let throttle = clamp_f32(thr_raw, self.config.min_throttle, self.config.max_throttle);

        // 抗积分饱和
        let thr_sat_hi = thr_raw > self.config.max_throttle && ste_err > 0.0;
        let thr_sat_lo = thr_raw < self.config.min_throttle && ste_err < 0.0;
        if !thr_sat_hi && !thr_sat_lo {
            self.thr_int = clamp_f32(
                self.thr_int + (ste_err / (tc * ste_rate_max)) * self.config.integrator_gain * dt,
                -0.4,
                0.4,
            );
        }

        // 3. 比能平衡 (SEB) -> 俯仰角控制（含低空速失速保护：欠速时优先低头增速）
        let (ske_w, spe_w) = if v_cur < self.config.min_airspeed_mps * 1.05 {
            (2.0, 0.0)
        } else {
            let sw = clamp_f32(self.config.speed_weight, 0.0, 2.0);
            (sw, 2.0 - sw)
        };

        let seb_err = spe_w * spe_err - ske_w * ske_err;
        let seb_dot_err =
            (spe_w * spe_dot_dem - ske_w * ske_dot_dem) - (spe_w * spe_dot - ske_w * ske_dot);
        let energy_to_rad = (v_cur.max(self.config.min_airspeed_mps) * GRAVITY_MPS2).max(20.0);

        let pitch_p = seb_err / (tc * energy_to_rad);
        let pitch_d = self.config.pitch_damping * seb_dot_err / energy_to_rad;
        let pitch_raw = pitch_p + pitch_d + self.pitch_int;
        let pitch_rad = clamp_f32(
            pitch_raw,
            self.config.min_pitch_rad,
            self.config.max_pitch_rad,
        );

        let pitch_sat_hi = pitch_raw > self.config.max_pitch_rad && seb_err > 0.0;
        let pitch_sat_lo = pitch_raw < self.config.min_pitch_rad && seb_err < 0.0;
        if !pitch_sat_hi && !pitch_sat_lo {
            self.pitch_int = clamp_f32(
                self.pitch_int
                    + (seb_err / (tc * energy_to_rad)) * self.config.integrator_gain * dt,
                -0.25,
                0.25,
            );
        }

        TecsOutput {
            throttle,
            pitch_rad,
            spe_err,
            ske_err,
            ste_err,
            seb_err,
        }
    }
}
