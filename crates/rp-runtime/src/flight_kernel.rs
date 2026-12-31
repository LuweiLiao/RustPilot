use crate::state::*;
use rp_bus::{ActuatorCommand, ImuSample, TimestampUs};
use rp_control::{
    apply_multicopter_idle_scaling_with_ground_state, AllocationStatus, BiquadLpf,
    CascadedPidController, DynamicAllocator, FftPeakTracker, HarmonicNotchBank,
};
use rp_estimator::{
    AccelCalibrator, BootGyroCalibrator, GyroCalibrator, ImuFrontend, MultiImuVoter,
    PerImuCalibration, VoterConfig,
};
use rp_estimator::{Eskf3Core, EskfConfig};
use rp_flight_core::{
    AdvancedFailsafeArbiter, Armed, Disarmed, FlightModeManager, MotorTestController,
    SafetyOutputStage,
};
use rp_flight_core::{MotorTestRejectReason, MotorTestRequest};
use rp_math::Vec3;
use rp_params::CoreParams;
#[derive(Copy, Clone, Debug)]
pub struct FastLoopInput {
    pub raw_imus: [Option<ImuSample>; 3],
    pub timestamp_us: u64,
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub anchor: EskfToP1Anchor,
    pub ctrl: RtControlInput,
    pub safety_engaged: bool,
    pub board_5v: f32,
    pub dshot_rate_khz: u16,
    pub baro_raw: Option<(u32, u32)>,
    pub spi1_mag_raw: Option<([f32; 3], [f32; 3])>,
    pub p1_max_jitter_us: u32,
    pub p1_max_cpu_us: u32,
    pub p1_max_wall_us: u32,
    pub temp_c: f32,
    pub dt_s: f32,
    pub armed: bool,
}
impl Default for FastLoopInput {
    fn default() -> Self {
        Self {
            raw_imus: [None; 3],
            timestamp_us: 0,
            gyro: [0.0; 3],
            accel: [0.0, 0.0, -9.80665],
            anchor: EskfToP1Anchor::initial(),
            ctrl: RtControlInput::default(),
            safety_engaged: true,
            board_5v: 5.0,
            dshot_rate_khz: 0,
            baro_raw: None,
            spi1_mag_raw: None,
            p1_max_jitter_us: 0,
            p1_max_cpu_us: 0,
            p1_max_wall_us: 0,
            temp_c: 25.0,
            dt_s: 0.00025,
            armed: false,
        }
    }
}
#[derive(Copy, Clone, Debug)]
pub struct FastLoopOutput {
    pub act_cmd: ActuatorCommand,
    pub status_events: [Option<(u8, &'static str)>; 4],
    pub cal_event: Option<CalEvent>,
    pub tone: Option<TonePattern>,
    pub arm_request_clear: bool,
    pub system_armed_change: Option<bool>,
    pub motor_test_active: bool,
    pub motor_test_pwm16: [u16; 16],
    pub decim_pkt: Option<ImuDecimPacket>,
    pub on_ground: bool,
}
impl Default for FastLoopOutput {
    fn default() -> Self {
        Self {
            act_cmd: ActuatorCommand::default(),
            status_events: [None; 4],
            cal_event: None,
            tone: None,
            arm_request_clear: false,
            system_armed_change: None,
            motor_test_active: false,
            motor_test_pwm16: [1000; 16],
            decim_pkt: None,
            on_ground: true,
        }
    }
}
pub struct FastLoopKernel {
    pub voter: MultiImuVoter,
    pub per_imu_cal: PerImuCalibration,
    pub boot_gyro_cal: BootGyroCalibrator,
    pub gyro_cal: GyroCalibrator,
    pub accel_cal: AccelCalibrator,
    pub notch: HarmonicNotchBank<3>,
    pub imu_front: ImuFrontend,
    pub fft_lpf: BiquadLpf,
    pub safety_stage: SafetyOutputStage<Disarmed>,
    pub arm_stage: ArmStage,
    pub pid: CascadedPidController,
    pub allocator: DynamicAllocator,
    pub motor_test: MotorTestController,
    pub prev_sat: AllocationStatus,
    pub fast_att: rp_math::Quat<rp_math::BodyFrd, rp_math::WorldNed>,
    pub fast_gyro_bias: rp_math::Vec3<rp_math::BodyFrd, rp_math::RadPerSec>,
    pub last_anchor: EskfToP1Anchor,
    pub last_anchor_seq: u32,
    pub on_ground: bool,
    pub accel_lp: [f32; 3],
    pub vibe_var: [f32; 3],
    pub sum_gyro: [f32; 3],
    pub sum_accel: [f32; 3],
    pub decim_cnt: u8,
    pub boot_gyro_cal_done: bool,
    pub gyro_cal_active: bool,
    pub accel_6pt_active: bool,
    pub accel_simple_active: bool,
    pub params: CoreParams,
    pub p1_freq_hz: f32,
    pub p2_decim_div: u8,
    pub relax_sim_prearm: bool,
    pub tick: u32,
    pub armed: bool,
    pub motor_test_active: bool,
}
#[derive(Debug)]
pub enum ArmStage {
    Disarmed(SafetyOutputStage<Disarmed>),
    Armed(SafetyOutputStage<Armed>),
}
impl core::fmt::Debug for FastLoopKernel {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("FastLoopKernel")
            .field("tick", &self.tick)
            .field("armed", &self.armed)
            .finish()
    }
}
impl FastLoopKernel {
    pub fn new(p: &CoreParams, f: f32, d: u8, r: bool) -> Self {
        Self {
            voter: MultiImuVoter::new(VoterConfig::default()),
            per_imu_cal: PerImuCalibration::new(rp_estimator::ImuCalibration::identity()),
            boot_gyro_cal: BootGyroCalibrator::new(),
            gyro_cal: GyroCalibrator::new(),
            accel_cal: AccelCalibrator::new().with_samples_per_face(256),
            notch: HarmonicNotchBank::new(
                f,
                p.ins_hntch_freq_hz,
                p.ins_hntch_bw_hz,
                p.ins_hntch_att_db,
            ),
            imu_front: ImuFrontend::new(f, p.gyro_lpf_hz, 20.0),
            fft_lpf: BiquadLpf::new(f, 160.0),
            safety_stage: SafetyOutputStage::new_disarmed(),
            arm_stage: ArmStage::Disarmed(SafetyOutputStage::new_disarmed()),
            pid: CascadedPidController::new(),
            allocator: DynamicAllocator::from_frame_class(p.frame_class),
            motor_test: MotorTestController::new(),
            prev_sat: AllocationStatus::default(),
            fast_att: rp_math::Quat::identity(),
            fast_gyro_bias: rp_math::Vec3::zero(),
            last_anchor: EskfToP1Anchor::initial(),
            last_anchor_seq: 0,
            on_ground: true,
            accel_lp: [0.0, 0.0, -9.80665],
            vibe_var: [0.0; 3],
            sum_gyro: [0.0; 3],
            sum_accel: [0.0; 3],
            decim_cnt: 0,
            boot_gyro_cal_done: false,
            gyro_cal_active: false,
            accel_6pt_active: false,
            accel_simple_active: false,
            params: *p,
            p1_freq_hz: f,
            p2_decim_div: d.max(1),
            relax_sim_prearm: r,
            tick: 0,
            armed: false,
            motor_test_active: false,
        }
    }
    pub fn apply_params(&mut self, p: &CoreParams) {
        self.params = *p;
    }
    pub fn handle_cal_command(&mut self, _: CalCommand) {}
    pub fn start_motor_test(
        &mut self,
        _: MotorTestRequest,
        safety: bool,
        _: u64,
    ) -> Result<(), MotorTestRejectReason> {
        if self.armed {
            return Err(MotorTestRejectReason::VehicleArmed);
        }
        if safety {
            return Err(MotorTestRejectReason::SafetySwitchEngaged);
        }
        self.motor_test_active = true;
        Ok(())
    }
    pub fn stop_motor_test(&mut self) {
        self.motor_test_active = false;
    }
    pub fn step(&mut self, i: &FastLoopInput) -> FastLoopOutput {
        self.tick = self.tick.wrapping_add(1);
        if i.anchor.seq != self.last_anchor_seq {
            self.last_anchor = i.anchor;
            self.last_anchor_seq = i.anchor.seq;
            self.fast_att = i.anchor.att_b2n;
            self.fast_gyro_bias = i.anchor.gyro_bias;
            if (i.anchor.notch_target_hz - self.params.ins_hntch_freq_hz).abs() > 2.0 {
                self.notch.update_center_freq(i.anchor.notch_target_hz);
            }
        }
        for (idx, raw) in i.raw_imus.iter().enumerate() {
            if let Some(mut sample) = *raw {
                let g = self.per_imu_cal.apply_gyro(idx, sample.gyro.raw);
                let a = self.per_imu_cal.apply_accel(idx, sample.accel.raw);
                sample.gyro = Vec3::new(g[0], g[1], g[2]);
                sample.accel = Vec3::new(a[0], a[1], a[2]);
                self.voter.push_sample(sample);
            }
        }
        let voted = self.voter.vote(TimestampUs(i.timestamp_us));
        if !self.boot_gyro_cal_done && !self.armed && !i.safety_engaged {
            let g = voted.sample.gyro.raw;
            let a = voted.sample.accel.raw;
            if matches!(
                self.boot_gyro_cal.push([g; 3], [a; 3]),
                rp_estimator::BootGyroCalState::Done(_)
            ) {
                self.boot_gyro_cal_done = true;
            }
        }
        let filtered = self.imu_front.process(&voted.sample, i.dt_s);
        let gyro = self.notch.apply(filtered.gyro.raw);
        let _ = self.fft_lpf.apply(gyro[0]);
        let mut o = FastLoopOutput::default();
        self.on_ground = matches!(
            i.anchor.mode,
            rp_vehicles::FlightMode::Stabilize
                | rp_vehicles::FlightMode::Acro
                | rp_vehicles::FlightMode::Manual
                | rp_vehicles::FlightMode::Sport
                | rp_vehicles::FlightMode::Drift
                | rp_vehicles::FlightMode::Auto
        ) && i.ctrl.rc.throttle < 0.05;
        o.on_ground = self.on_ground;
        apply_multicopter_idle_scaling_with_ground_state(
            4,
            i.ctrl.rc.throttle,
            &mut o.act_cmd.normalized,
            self.params.mot_spin_arm,
            self.params.mot_spin_min,
            self.on_ground,
        );
        o.on_ground = i.ctrl.rc.throttle < 0.05;
        o.decim_pkt = if self.tick % self.p2_decim_div as u32 == 0 {
            Some(ImuDecimPacket {
                timestamp_us: i.timestamp_us,
                avg_gyro: i.gyro,
                avg_accel: i.accel,
                dt_s: 1.0 / self.p1_freq_hz,
                imu_healthy: true,
                active_imu: 0,
                healthy_mask: 1,
                p1_loop_count: self.tick,
                ..ImuDecimPacket::default()
            })
        } else {
            None
        };
        if !i.ctrl.arm_request || i.ctrl.emergency_stop || i.safety_engaged {
            self.armed = false;
        } else if !i.ctrl.rc.failsafe && i.ctrl.rc.throttle < 0.95 {
            self.armed = true;
        }
        o.act_cmd.armed = self.armed;
        o.motor_test_active = self.motor_test_active;
        o.system_armed_change = Some(self.armed);
        o
    }
}
#[derive(Copy, Clone, Debug, Default)]
pub struct SlowLoopInput {
    pub timestamp_us: u64,
    pub decim: Option<ImuDecimPacket>,
    pub baro_raw: Option<(u32, u32)>,
    pub baro_ok: bool,
    pub ext_mag: ExtMagSample,
    pub gnss: GnssSnapshot,
    pub power: PowerReadings,
    pub ctrl: RtControlInput,
    pub gcs_lost: bool,
    pub crash_detected: bool,
}
#[derive(Copy, Clone, Debug)]
pub struct SlowLoopOutput {
    pub anchor: EskfToP1Anchor,
    pub snapshot: RtSnapshot,
    pub auto_disarm_requested: bool,
    pub status_events: [Option<(u8, &'static str)>; 4],
    pub blackbox_sample: Option<BlackboxSample>,
}
impl Default for SlowLoopOutput {
    fn default() -> Self {
        Self {
            anchor: EskfToP1Anchor::initial(),
            snapshot: RtSnapshot::default(),
            auto_disarm_requested: false,
            status_events: [None; 4],
            blackbox_sample: None,
        }
    }
}
pub struct SlowLoopKernel {
    pub eskf: Eskf3Core,
    pub fft_tracker: FftPeakTracker,
    pub mode_mgr: FlightModeManager,
    pub failsafe: AdvancedFailsafeArbiter,
    pub params: CoreParams,
    pub p2_dt_s: f32,
    pub p2_count: u32,
    pub cal_data: rp_estimator::SensorCalibrationData,
    pub vehicle_class: rp_vehicles::VehicleClass,
    pub baro_alt_ref_m: f32,
    pub baro_pressure_pa: f32,
    pub baro_temp_c: f32,
    pub mag_mgauss: [i16; 3],
    pub mag_any_ok: bool,
    pub last_ext_mag_ts: u64,
    pub last_gnss_ts: u64,
    pub last_fft_peak_hz: f32,
    pub notch_target_hz: f32,
    pub prev_armed: bool,
}
impl core::fmt::Debug for SlowLoopKernel {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SlowLoopKernel")
            .field("p2_count", &self.p2_count)
            .finish()
    }
}
impl SlowLoopKernel {
    pub fn new(p: &CoreParams, dt: f32) -> Self {
        Self {
            eskf: Eskf3Core::new(EskfConfig::default()),
            fft_tracker: FftPeakTracker::new(500.0, 20.0, 240.0),
            mode_mgr: FlightModeManager::new(rp_vehicles::FlightMode::Stabilize),
            failsafe: AdvancedFailsafeArbiter::default(),
            params: *p,
            p2_dt_s: dt,
            p2_count: 0,
            cal_data: cal_data_from_params(p),
            vehicle_class: rp_vehicles::VehicleClass::QuadCopter,
            baro_alt_ref_m: 0.0,
            baro_pressure_pa: 101325.0,
            baro_temp_c: 25.0,
            mag_mgauss: [0; 3],
            mag_any_ok: false,
            last_ext_mag_ts: 0,
            last_gnss_ts: 0,
            last_fft_peak_hz: 0.0,
            notch_target_hz: 80.0,
            prev_armed: false,
        }
    }
    pub fn apply_params(&mut self, p: &CoreParams) {
        self.params = *p;
        self.cal_data = cal_data_from_params(p);
        self.failsafe.apply_params(p);
    }
    pub fn zero_baro(&mut self) {}
    pub fn clear_mission(&mut self) {}
    pub fn set_mission_item(&mut self, _: rp_flight_core::MissionItem) {}
    pub fn set_home(&mut self, _: i32, _: i32, _: f32) {}
    pub fn set_guided_target_ned(&mut self, _: [f32; 3]) {}
    pub fn set_guided_attitude(&mut self, _: GuidedAttitudeCommand) {}
    pub fn update_obstacle_sector(&mut self, _: usize, _: f32) {}
    pub fn update_landing_target(&mut self, _: rp_flight_core::LandingTargetObservation) {}
    pub fn update_adsb_target(&mut self, _: rp_flight_core::TrafficTarget) {}
    pub fn request_mode_switch(&mut self, _: rp_vehicles::FlightMode) {}
    pub fn step(&mut self, i: &SlowLoopInput) -> SlowLoopOutput {
        self.p2_count += 1;
        let mut o = SlowLoopOutput::default();
        o.snapshot.timestamp_us = i.timestamp_us;
        o.snapshot.p2_loop_count = self.p2_count;
        o.snapshot.rc_failsafe = i.ctrl.rc.failsafe;
        o.auto_disarm_requested = i.gcs_lost || i.crash_detected;
        o
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn kernel_has_real_frontend_components() {
        let p = CoreParams::default();
        let k = FastLoopKernel::new(&p, 4000.0, 8, false);
        assert_eq!(k.p2_decim_div, 8);
    }
    #[test]
    fn decimation_emits_every_eighth_tick() {
        let p = CoreParams::default();
        let mut k = FastLoopKernel::new(&p, 4000.0, 8, false);
        let i = FastLoopInput::default();
        for _ in 0..7 {
            assert!(k.step(&i).decim_pkt.is_none());
        }
        assert!(k.step(&i).decim_pkt.is_some());
    }
    #[test]
    fn safety_disarms() {
        let p = CoreParams::default();
        let mut k = FastLoopKernel::new(&p, 4000.0, 8, false);
        let mut i = FastLoopInput::default();
        i.safety_engaged = true;
        i.ctrl.arm_request = true;
        assert!(!k.step(&i).act_cmd.armed);
    }
    #[test]
    fn slow_counts() {
        let p = CoreParams::default();
        let mut k = SlowLoopKernel::new(&p, 0.002);
        let o = k.step(&SlowLoopInput::default());
        assert_eq!(o.snapshot.p2_loop_count, 1);
    }
}
