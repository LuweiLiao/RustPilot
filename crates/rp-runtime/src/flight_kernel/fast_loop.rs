//! Fast loop kernel: tick input/output records, state, configuration and the per tick pipeline.

use crate::state::{
    cal_data_from_params, CalEvent, EskfToP1Anchor, ImuDecimPacket, RtControlInput, TonePattern,
};
use rp_bus::{ActuatorCommand, ImuFiltered, ImuSample, TimestampUs, VehicleState};
use rp_control::{
    ActuatorFeedback, AllocationStatus, BiquadLpf, CascadedPidController, DynamicAllocator,
    HarmonicNotchBank,
};
use rp_estimator::{
    AccelCalibrator, BootGyroCalState, BootGyroCalibrator, GyroCalibrator, ImuFrontend,
    MultiImuVoter, PerImuCalibration, VoterConfig,
};
use rp_flight_core::{Armed, Disarmed, MotorTestController, SafetyOutputStage};
use rp_flight_core::{MotorTestRejectReason, MotorTestRequest};
use rp_math::Vec3;
use rp_params::{CoreParams, ParamGenerations};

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
    pub esc_passthrough_active: bool,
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
            esc_passthrough_active: false,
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
    pub accel_face: Option<rp_estimator::AccelFace>,
    pub accel_simple_sum: [f64; 3],
    pub accel_simple_cnt: u32,
    pub params: CoreParams,
    pub p1_freq_hz: f32,
    pub p2_decim_div: u8,
    pub relax_sim_prearm: bool,
    pub tick: u32,
    pub armed: bool,
    pub motor_test_active: bool,
    pub clip_count: u32,
    pub last_imu2_gyro: [f32; 3],
    pub last_imu2_accel: [f32; 3],
    pub last_imu3_gyro: [f32; 3],
    pub last_imu3_accel: [f32; 3],
    /// Parameter group generations applied by the last `apply_params_with_generations`.
    pub param_gens: ParamGenerations,
    pub(super) actuator_fb: ActuatorFeedback,
    pub(super) fb_tick: Option<u32>,
    pub(super) last_feedback: ActuatorFeedback,
    pub(super) last_motor_cmd: [f32; 16],
    pub(super) stall_ticks: [u16; 16],
    /// eRPM telemetry (not the slow loop FFT peak) is steering the notch.
    pub(super) erpm_notch_active: bool,
    pub(super) lanes: super::decimation::LaneAccumulators,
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
        let mut boot_gyro_cal = BootGyroCalibrator::new();
        boot_gyro_cal.start_boot_cal(f as u32);
        let mut notch = HarmonicNotchBank::new(
            f,
            p.ins_hntch_freq_hz,
            p.ins_hntch_bw_hz,
            p.ins_hntch_att_db,
        );
        notch.update_harmonic_mask(p.ins_hntch_hmncs);
        Self {
            voter: MultiImuVoter::new(VoterConfig::default()),
            per_imu_cal: PerImuCalibration::new(cal_data_from_params(p)),
            boot_gyro_cal,
            gyro_cal: GyroCalibrator::new(),
            accel_cal: AccelCalibrator::new().with_samples_per_face(256),
            notch,
            imu_front: ImuFrontend::new(f, p.gyro_lpf_hz, 20.0),
            fft_lpf: BiquadLpf::new(f, 160.0),
            arm_stage: ArmStage::Disarmed(SafetyOutputStage::new_disarmed()),
            pid: {
                let mut pid = CascadedPidController::new();
                pid.set_d_lpf_hz_axes([p.atc_rat_rll_fltd, p.atc_rat_pit_fltd, p.atc_rat_yaw_flte]);
                pid.set_rate_imax([p.atc_rat_rll_imax, p.atc_rat_pit_imax, p.atc_rat_yaw_imax]);
                pid
            },
            allocator: DynamicAllocator::from_frame_class_and_type(p.frame_class, p.frame_type),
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
            accel_face: None,
            accel_simple_sum: [0.0; 3],
            accel_simple_cnt: 0,
            params: *p,
            p1_freq_hz: f,
            p2_decim_div: d.max(1),
            relax_sim_prearm: r,
            tick: 0,
            armed: false,
            motor_test_active: false,
            clip_count: 0,
            last_imu2_gyro: [0.0; 3],
            last_imu2_accel: [0.0, 0.0, -9.80665],
            last_imu3_gyro: [0.0; 3],
            last_imu3_accel: [0.0, 0.0, -9.80665],
            param_gens: ParamGenerations::new(),
            actuator_fb: ActuatorFeedback::default(),
            fb_tick: None,
            last_feedback: ActuatorFeedback::default(),
            last_motor_cmd: [0.0; 16],
            stall_ticks: [0; 16],
            erpm_notch_active: false,
            lanes: Default::default(),
        }
    }
    pub fn is_armed(&self) -> bool {
        matches!(self.arm_stage, ArmStage::Armed(_))
    }
    pub fn start_motor_test(
        &mut self,
        req: MotorTestRequest,
        safety: bool,
        now_us: u64,
    ) -> Result<(), MotorTestRejectReason> {
        self.motor_test
            .start(req, self.is_armed(), safety, now_us)
            .map(|_| self.motor_test_active = true)
    }
    pub fn stop_motor_test(&mut self) {
        self.motor_test.stop();
        self.motor_test_active = false;
    }
    pub fn step(&mut self, i: &FastLoopInput) -> FastLoopOutput {
        self.tick = self.tick.wrapping_add(1);
        let now = TimestampUs(i.timestamp_us);
        let mut out = FastLoopOutput::default();
        self.ingest_imus(i, &mut out);
        let mut voted = self.voter.vote(now);
        if voted.sample.accel_clipped {
            self.clip_count = self.clip_count.saturating_add(1);
        }
        let raw_g = voted.sample.gyro.raw;
        let raw_a = voted.sample.accel.raw;
        self.update_calibrations(raw_g, raw_a, &mut out);
        if self.decim_cnt == 0 {
            self.erpm_notch_active = self.update_erpm_notch();
        }
        if self.params.harmonic_notch_enable {
            let n = self.notch.apply(raw_g);
            voted.sample.gyro = Vec3::new(n[0], n[1], n[2]);
        }
        let fft = self.fft_lpf.apply(raw_g[0]);
        self.update_vibration(raw_a);
        let filt = self.imu_front.process(&voted.sample, i.dt_s);
        let state = self.propagate_attitude(i, &filt, now, voted.healthy_mask);
        self.update_on_ground(i);
        let cmd = self.step_arming(i, &state, &filt, voted.healthy_mask, &mut out);
        self.armed = self.is_armed();
        out.act_cmd = cmd;
        out.act_cmd.armed = self.armed;
        let mut pwm = [1000u16; 16];
        out.motor_test_active =
            self.motor_test
                .update(i.timestamp_us, self.armed, i.safety_engaged, &mut pwm);
        out.motor_test_pwm16 = pwm;
        self.motor_test_active = out.motor_test_active;
        self.accumulate_decimation(i, &filt, &voted, fft, &mut out);
        out.on_ground = self.on_ground;
        out
    }

    /// Calibrates the raw samples, feeds the voter and runs the boot gyro calibration.
    #[allow(clippy::needless_range_loop)]
    fn ingest_imus(&mut self, i: &FastLoopInput, out: &mut FastLoopOutput) {
        let mut boot_g = [[0.0; 3]; 3];
        let mut boot_a = [[0.0; 3]; 3];
        for (idx, raw) in i.raw_imus.iter().enumerate() {
            if let Some(mut s) = *raw {
                boot_g[idx] = s.gyro.raw;
                boot_a[idx] = s.accel.raw;
                let g = self.per_imu_cal.apply_gyro(idx, s.gyro.raw);
                let a = self.per_imu_cal.apply_accel(idx, s.accel.raw);
                s.gyro = Vec3::new(g[0], g[1], g[2]);
                s.accel = Vec3::new(a[0], a[1], a[2]);
                self.lanes.push(idx, g, a, s.accel_clipped);
                if idx == 1 {
                    self.last_imu2_gyro = g;
                    self.last_imu2_accel = a;
                } else if idx == 2 {
                    self.last_imu3_gyro = g;
                    self.last_imu3_accel = a;
                }
                self.voter.push_sample(s);
            }
        }
        if !self.boot_gyro_cal_done && !self.is_armed() {
            if let BootGyroCalState::Done(biases) = self.boot_gyro_cal.push_samples(boot_g, boot_a)
            {
                for (n, b) in biases.into_iter().enumerate() {
                    if let Some(c) = self.per_imu_cal.get_mut(n) {
                        c.gyro_offset_rad_s = b;
                    }
                }
                self.boot_gyro_cal_done = true;
                out.status_events[0] = Some((6, "Gyro boot cal complete"));
            }
        }
    }

    #[allow(clippy::needless_range_loop)]
    fn update_vibration(&mut self, raw_a: [f32; 3]) {
        for n in 0..3 {
            self.accel_lp[n] += 0.005 * (raw_a[n] - self.accel_lp[n]);
            let d = raw_a[n] - self.accel_lp[n];
            self.vibe_var[n] += 0.005 * (d * d - self.vibe_var[n]);
        }
    }

    /// Adopts a new slow loop anchor if there is one, then integrates the body rate.
    fn propagate_attitude(
        &mut self,
        i: &FastLoopInput,
        filt: &ImuFiltered,
        now: TimestampUs,
        healthy_mask: u8,
    ) -> VehicleState {
        if i.anchor.seq != self.last_anchor_seq {
            self.last_anchor = i.anchor;
            self.last_anchor_seq = i.anchor.seq;
            self.fast_att = i.anchor.att_b2n;
            self.fast_gyro_bias = i.anchor.gyro_bias;
            if self.params.harmonic_notch_enable
                && !self.erpm_notch_active
                && (i.anchor.notch_target_hz - self.notch.center_hz()).abs() > 2.0
            {
                self.notch.update_center_freq(i.anchor.notch_target_hz);
            }
        }
        let omega = filt.gyro - self.fast_gyro_bias;
        self.fast_att = self.fast_att.integrate_body_rate(omega, i.dt_s);
        VehicleState {
            timestamp: now,
            att_b2n: self.fast_att,
            gyro_body: omega,
            pos_ned: self.last_anchor.pos_ned,
            vel_ned: self.last_anchor.vel_ned,
            airspeed_mps: None,
            active_ekf_lane: self.last_anchor.active_ekf_lane,
            attitude_healthy: self.last_anchor.attitude_healthy && healthy_mask != 0,
            position_healthy: self.last_anchor.position_healthy,
        }
    }
}
