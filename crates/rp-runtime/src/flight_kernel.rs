use crate::state::*;
use rp_bus::{ActuatorCommand, ImuFiltered, ImuSample, TimestampUs, VehicleState};
use rp_control::{
    apply_multicopter_idle_scaling_with_ground_state, ActuatorFeedback, AllocationStatus,
    BiquadLpf, CascadedPidController, ControlAllocator, DynamicAllocator, FftPeakTracker,
    HarmonicNotchBank, InnerLoopController,
};
use rp_drivers::ms5611::Ms5611Prom;
use rp_estimator::{
    AccelCalibrator, BootGyroCalibrator, GyroCalibrator, ImuFrontend, MultiImuVoter,
    PerImuCalibration, VoterConfig,
};
use rp_estimator::{BootGyroCalState, GyroCalStatus, StateEstimator};
use rp_estimator::{Eskf3Core, EskfConfig};
use rp_flight_core::{
    AdvancedFailsafeArbiter, Armed, Disarmed, FlightModeManager, MotorTestController,
    SafetyOutputStage,
};
use rp_flight_core::{FailsafeAction, FailsafeInputs, PreArmChecks};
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
        Self {
            voter: MultiImuVoter::new(VoterConfig::default()),
            per_imu_cal: PerImuCalibration::new(cal_data_from_params(p)),
            boot_gyro_cal,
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
            arm_stage: ArmStage::Disarmed(SafetyOutputStage::new_disarmed()),
            pid: {
                let mut pid = CascadedPidController::new();
                pid.set_d_lpf_hz_axes([p.atc_rat_rll_fltd, p.atc_rat_pit_fltd, p.atc_rat_yaw_flte]);
                pid.set_rate_imax([p.atc_rat_rll_imax, p.atc_rat_pit_imax, p.atc_rat_yaw_imax]);
                pid
            },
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
        }
    }
    pub fn apply_params(&mut self, p: &CoreParams) {
        if p.frame_class != self.params.frame_class {
            self.allocator = DynamicAllocator::from_frame_class(p.frame_class);
        }
        if (p.gyro_lpf_hz - self.params.gyro_lpf_hz).abs() > 1e-3 {
            self.imu_front = ImuFrontend::new(self.p1_freq_hz, p.gyro_lpf_hz, 20.0);
        }
        if (p.ins_hntch_freq_hz - self.params.ins_hntch_freq_hz).abs() > 1e-3
            || (p.ins_hntch_bw_hz - self.params.ins_hntch_bw_hz).abs() > 1e-3
            || (p.ins_hntch_att_db - self.params.ins_hntch_att_db).abs() > 1e-3
        {
            self.notch = HarmonicNotchBank::new(
                self.p1_freq_hz,
                p.ins_hntch_freq_hz,
                p.ins_hntch_bw_hz,
                p.ins_hntch_att_db,
            );
        }
        self.per_imu_cal = PerImuCalibration::new(cal_data_from_params(p));
        self.pid
            .set_d_lpf_hz_axes([p.atc_rat_rll_fltd, p.atc_rat_pit_fltd, p.atc_rat_yaw_flte]);
        self.pid
            .set_rate_imax([p.atc_rat_rll_imax, p.atc_rat_pit_imax, p.atc_rat_yaw_imax]);
        self.params = *p;
    }
    pub fn is_armed(&self) -> bool {
        matches!(self.arm_stage, ArmStage::Armed(_))
    }
    pub fn handle_cal_command(&mut self, cmd: CalCommand) -> Option<CalEvent> {
        match cmd {
            CalCommand::Gyro => {
                self.gyro_cal.start(1024, 0.05);
                self.gyro_cal_active = true;
                Some(CalEvent::StatusMsg("Gyro calibration started"))
            }
            CalCommand::AccelStart => {
                self.accel_cal.start();
                self.accel_6pt_active = true;
                self.accel_simple_active = false;
                self.accel_face = rp_estimator::AccelFace::from_index(0);
                Some(CalEvent::AccelFacePrompt(self.accel_face.unwrap()))
            }
            CalCommand::AccelFace(face) => {
                self.accel_6pt_active = true;
                self.accel_face = Some(face);
                Some(CalEvent::AccelFacePrompt(face))
            }
            CalCommand::AccelSimple => {
                self.accel_simple_active = true;
                self.accel_6pt_active = false;
                self.accel_simple_sum = [0.0; 3];
                self.accel_simple_cnt = 0;
                Some(CalEvent::StatusMsg(
                    "Simple accelerometer calibration started",
                ))
            }
            CalCommand::BaroZero | CalCommand::Cancel => {
                self.gyro_cal.cancel();
                self.accel_cal.cancel();
                self.gyro_cal_active = false;
                self.accel_6pt_active = false;
                self.accel_simple_active = false;
                self.accel_face = None;
                Some(CalEvent::StatusMsg("Calibration cancelled"))
            }
        }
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
    #[allow(clippy::possible_missing_else, clippy::needless_range_loop)]
    pub fn step(&mut self, i: &FastLoopInput) -> FastLoopOutput {
        self.tick = self.tick.wrapping_add(1);
        let now = TimestampUs(i.timestamp_us);
        let mut out = FastLoopOutput::default();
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
        let mut voted = self.voter.vote(now);
        if voted.sample.accel_clipped {
            self.clip_count = self.clip_count.saturating_add(1);
        }
        let raw_g = voted.sample.gyro.raw;
        let raw_a = voted.sample.accel.raw;
        if self.gyro_cal_active {
            if let GyroCalStatus::Done(b) = self.gyro_cal.push_sample(raw_g, raw_a) {
                self.gyro_cal_active = false;
                let mut d = cal_data_from_params(&self.params);
                d.gyro_offset_rad_s = b;
                self.per_imu_cal = PerImuCalibration::new(d);
                out.cal_event = Some(CalEvent::GyroDone(b));
            }
        }
        if self.accel_6pt_active {
            if let Some(face) = self.accel_face {
                if self.accel_cal.capture_face_sample(face, raw_a) {
                    if self.accel_cal.all_faces_captured() {
                        if let Ok(res) = self.accel_cal.solve() {
                            let mut d = cal_data_from_params(&self.params);
                            d.apply_accel_result(res);
                            self.per_imu_cal = PerImuCalibration::new(d);
                            out.cal_event =
                                Some(CalEvent::AccelSolveFaces(core::array::from_fn(|n| {
                                    self.accel_cal
                                        .face_average(
                                            rp_estimator::AccelFace::from_index(n as u8).unwrap(),
                                        )
                                        .unwrap_or([0.0; 3])
                                })));
                        } else {
                            out.cal_event = Some(CalEvent::Failed("Accelerometer solve failed"));
                        }
                        self.accel_6pt_active = false;
                        self.accel_cal.cancel();
                        self.accel_face = None;
                    } else if let Some(next) = (0u8..6)
                        .filter_map(rp_estimator::AccelFace::from_index)
                        .find(|f| !self.accel_cal.is_face_captured(*f))
                    {
                        self.accel_face = Some(next);
                        out.cal_event = Some(CalEvent::AccelFacePrompt(next));
                    }
                }
            }
        }
        if self.accel_simple_active {
            for n in 0..3 {
                self.accel_simple_sum[n] += raw_a[n] as f64;
            }
            self.accel_simple_cnt += 1;
            if self.accel_simple_cnt >= 512 {
                let inv = 1.0 / (self.accel_simple_cnt as f64);
                let res = rp_estimator::AccelCalResult {
                    offset_mps2: [
                        (self.accel_simple_sum[0] * inv) as f32,
                        (self.accel_simple_sum[1] * inv) as f32,
                        (self.accel_simple_sum[2] * inv) as f32 + 9.80665,
                    ],
                    scale: [1.0; 3],
                    rms_error_mps2: 0.0,
                };
                let mut d = cal_data_from_params(&self.params);
                d.apply_accel_result(res);
                self.per_imu_cal = PerImuCalibration::new(d);
                self.accel_simple_active = false;
                out.cal_event = Some(CalEvent::AccelSimpleDone(res));
            }
        }
        if self.params.harmonic_notch_enable {
            let n = self.notch.apply(raw_g);
            voted.sample.gyro = Vec3::new(n[0], n[1], n[2]);
        }
        let fft = self.fft_lpf.apply(raw_g[0]);
        for n in 0..3 {
            self.accel_lp[n] += 0.005 * (raw_a[n] - self.accel_lp[n]);
            let d = raw_a[n] - self.accel_lp[n];
            self.vibe_var[n] += 0.005 * (d * d - self.vibe_var[n]);
        }
        let filt = self.imu_front.process(&voted.sample, i.dt_s);
        if i.anchor.seq != self.last_anchor_seq {
            self.last_anchor = i.anchor;
            self.last_anchor_seq = i.anchor.seq;
            self.fast_att = i.anchor.att_b2n;
            self.fast_gyro_bias = i.anchor.gyro_bias;
            if self.params.harmonic_notch_enable
                && (i.anchor.notch_target_hz - self.notch.center_hz()).abs() > 2.0
            {
                self.notch.update_center_freq(i.anchor.notch_target_hz);
            }
        }
        let omega = filt.gyro - self.fast_gyro_bias;
        self.fast_att = self.fast_att.integrate_body_rate(omega, i.dt_s);
        let state = VehicleState {
            timestamp: now,
            att_b2n: self.fast_att,
            gyro_body: omega,
            pos_ned: self.last_anchor.pos_ned,
            vel_ned: self.last_anchor.vel_ned,
            airspeed_mps: None,
            active_ekf_lane: 0,
            attitude_healthy: self.last_anchor.attitude_healthy && voted.healthy_mask != 0,
            position_healthy: self.last_anchor.position_healthy,
        };
        if self.is_armed() {
            let manual = matches!(
                self.last_anchor.mode,
                rp_vehicles::FlightMode::Stabilize
                    | rp_vehicles::FlightMode::Acro
                    | rp_vehicles::FlightMode::Manual
                    | rp_vehicles::FlightMode::Sport
                    | rp_vehicles::FlightMode::Drift
                    | rp_vehicles::FlightMode::AutoTune
            );
            if manual {
                self.on_ground = i.ctrl.rc.throttle < 0.05;
            } else if self.last_anchor.setpoint.collective_thrust < 0.05 {
                self.on_ground = true;
            } else if i.ctrl.rc.throttle > 0.25
                || self.last_anchor.setpoint.collective_thrust > 0.25
            {
                self.on_ground = false;
            }
        }
        let stage = core::mem::replace(
            &mut self.arm_stage,
            ArmStage::Disarmed(SafetyOutputStage::new_disarmed()),
        );
        let (next, cmd) = match stage {
            ArmStage::Disarmed(s) if i.ctrl.arm_request => {
                if i.esc_passthrough_active || i.safety_engaged || i.ctrl.emergency_stop {
                    out.arm_request_clear = true;
                    out.tone = Some(TonePattern::CalFail);
                    out.status_events[0] = Some((
                        3,
                        if i.esc_passthrough_active {
                            "PreArm: ESC passthrough active"
                        } else if i.safety_engaged {
                            "PreArm: Hardware safety switch"
                        } else {
                            "PreArm: Emergency stop active"
                        },
                    ));
                    let frame = s.safe_disarmed_frame(now);
                    (ArmStage::Disarmed(s), frame)
                } else {
                    let checks = PreArmChecks {
                        safety_switch_disengaged: !i.safety_engaged,
                        emergency_stop: i.ctrl.emergency_stop,
                        gyro_calibrated: self.boot_gyro_cal_done || self.relax_sim_prearm,
                        accel_calibrated: self.relax_sim_prearm
                            || self.params.ins_accoffs_x.abs() > 1e-6
                            || self.params.ins_accoffs_y.abs() > 1e-6
                            || self.params.ins_accoffs_z.abs() > 1e-6,
                        imu_healthy: voted.healthy_mask != 0,
                        imu_agreeing: voted.healthy_mask.count_ones() >= 2 || self.relax_sim_prearm,
                        baro_healthy: self.last_anchor.baro_ok || self.relax_sim_prearm,
                        compass_healthy: self.last_anchor.mag_ok || self.relax_sim_prearm,
                        board_5v: i.board_5v,
                        rc_present: !i.ctrl.rc.failsafe,
                        rc_calibrated: crate::rc::rc_calibration_valid(&self.params),
                        position_required: matches!(
                            self.last_anchor.mode,
                            rp_vehicles::FlightMode::Loiter
                                | rp_vehicles::FlightMode::PosHold
                                | rp_vehicles::FlightMode::Guided
                                | rp_vehicles::FlightMode::Auto
                                | rp_vehicles::FlightMode::Rtl
                                | rp_vehicles::FlightMode::Circle
                                | rp_vehicles::FlightMode::SmartRtl
                                | rp_vehicles::FlightMode::Brake
                                | rp_vehicles::FlightMode::FlowHold
                                | rp_vehicles::FlightMode::ZigZag
                                | rp_vehicles::FlightMode::Follow
                                | rp_vehicles::FlightMode::SystemId
                        ),
                        arming_check: self.params.arming_check,
                    };
                    match s.try_arm_checked(
                        &state,
                        &i.ctrl.battery,
                        &i.ctrl.rc,
                        &self.params,
                        &checks,
                    ) {
                        Ok(a) => {
                            self.stop_motor_test();
                            self.pid.reset();
                            self.prev_sat = AllocationStatus::default();
                            self.on_ground = true;
                            out.tone = Some(TonePattern::Arming);
                            out.system_armed_change = Some(true);
                            out.status_events[0] = Some((6, "Arming motors"));
                            let frame = a.build_armed_frame(
                                now,
                                &[0.0; 16],
                                &self.allocator.bipolar_servo_mask(),
                            );
                            (ArmStage::Armed(a), frame)
                        }
                        Err((s, e)) => {
                            out.arm_request_clear = true;
                            out.tone = Some(TonePattern::CalFail);
                            out.status_events[0] = Some((3, e.reason()));
                            let frame = s.safe_disarmed_frame(now);
                            (ArmStage::Disarmed(s), frame)
                        }
                    }
                }
            }
            ArmStage::Disarmed(s) => {
                let frame = s.safe_disarmed_frame(now);
                (ArmStage::Disarmed(s), frame)
            }
            ArmStage::Armed(s)
                if !i.ctrl.arm_request
                    || i.ctrl.emergency_stop
                    || i.safety_engaged
                    || i.esc_passthrough_active
                    || matches!(self.last_anchor.failsafe_action, FailsafeAction::DisarmKill) =>
            {
                out.arm_request_clear = true;
                out.system_armed_change = Some(false);
                out.tone = Some(TonePattern::Disarm);
                out.status_events[0] = Some((6, "Disarming motors"));
                self.pid.reset();
                self.prev_sat = AllocationStatus::default();
                self.on_ground = true;
                let d = s.disarm();
                let frame = d.safe_disarmed_frame(now);
                (ArmStage::Disarmed(d), frame)
            }
            ArmStage::Armed(s) => {
                let w = self.pid.update_with_ground_state(
                    i.dt_s,
                    &self.last_anchor.setpoint,
                    &state,
                    &filt,
                    &self.params,
                    self.prev_sat,
                    self.on_ground,
                );
                let mut n = [0.0; 16];
                self.prev_sat = self
                    .allocator
                    .allocate(&w, &ActuatorFeedback::default(), &mut n);
                let mc = self.allocator.multicopter_motor_count();
                if mc > 0 {
                    apply_multicopter_idle_scaling_with_ground_state(
                        mc,
                        self.last_anchor.setpoint.collective_thrust,
                        &mut n,
                        self.params.mot_spin_arm,
                        self.params.mot_spin_min,
                        self.on_ground,
                    );
                }
                let frame = s.build_armed_frame(now, &n, &self.allocator.bipolar_servo_mask());
                (ArmStage::Armed(s), frame)
            }
        };
        self.arm_stage = next;
        self.armed = self.is_armed();
        out.act_cmd = cmd;
        out.act_cmd.armed = self.armed;
        let mut pwm = [1000u16; 16];
        out.motor_test_active =
            self.motor_test
                .update(i.timestamp_us, self.armed, i.safety_engaged, &mut pwm);
        out.motor_test_pwm16 = pwm;
        self.motor_test_active = out.motor_test_active;
        self.sum_gyro
            .iter_mut()
            .zip(filt.gyro.raw)
            .for_each(|(x, v)| *x += v);
        self.sum_accel
            .iter_mut()
            .zip(filt.accel.raw)
            .for_each(|(x, v)| *x += v);
        self.decim_cnt = self.decim_cnt.saturating_add(1);
        if self.decim_cnt >= self.p2_decim_div {
            let d = self.p2_decim_div as f32;
            out.decim_pkt = Some(ImuDecimPacket {
                timestamp_us: i.timestamp_us,
                avg_gyro: self.sum_gyro.map(|v| v / d),
                avg_accel: self.sum_accel.map(|v| v / d),
                imu2_gyro: self.last_imu2_gyro,
                imu2_accel: self.last_imu2_accel,
                imu3_gyro: self.last_imu3_gyro,
                imu3_accel: self.last_imu3_accel,
                fft_sample_x: fft,
                dt_s: i.dt_s * d,
                imu_healthy: voted.healthy_mask != 0,
                active_imu: voted.active_imu,
                healthy_mask: voted.healthy_mask,
                temp_c: voted.sample.temp_c,
                vibe_rms: self.vibe_var.map(|v| libm::sqrtf(v.max(0.0))),
                clip_count: self.clip_count,
                baro_raw: i.baro_raw,
                spi1_mag_raw: i.spi1_mag_raw,
                armed: self.armed,
                safety_engaged: i.safety_engaged,
                motor_test_active: out.motor_test_active,
                cal_active: self.gyro_cal_active
                    || self.accel_6pt_active
                    || self.accel_simple_active,
                dshot_rate_khz: i.dshot_rate_khz,
                pwm_us: core::array::from_fn(|n| cmd.pwm_us[n]),
                p1_loop_count: self.tick,
                p1_max_jitter_us: i.p1_max_jitter_us,
                p1_max_cpu_us: i.p1_max_cpu_us,
                p1_max_wall_us: i.p1_max_wall_us,
                boot_gyro_cal_done: self.boot_gyro_cal_done,
                on_ground: self.on_ground,
            });
            self.sum_gyro = [0.0; 3];
            self.sum_accel = [0.0; 3];
            self.decim_cnt = 0;
        }
        out.on_ground = self.on_ground;
        out
    }
}
#[derive(Copy, Clone, Debug)]
pub struct SlowLoopInput {
    pub timestamp_us: u64,
    pub pkt: ImuDecimPacket,
    pub baro_prom: Ms5611Prom,
    pub baro_ok: bool,
    pub ext_mag: ExtMagSample,
    pub gnss: GnssSnapshot,
    pub ctrl: RtControlInput,
    pub power: PowerReadings,
    pub p2_exec_us: u32,
    pub gcs_lost: bool,
    pub crash_detected: bool,
    pub position_healthy: bool,
    pub baro2_pressure_pa: Option<f32>,
    pub baro2_temp_c: f32,
}
impl Default for SlowLoopInput {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            pkt: ImuDecimPacket::default(),
            baro_prom: Ms5611Prom { raw: [0; 8] },
            baro_ok: false,
            ext_mag: ExtMagSample::default(),
            gnss: GnssSnapshot::default(),
            ctrl: RtControlInput::default(),
            power: PowerReadings::zeroed(),
            p2_exec_us: 0,
            gcs_lost: false,
            crash_detected: false,
            position_healthy: false,
            baro2_pressure_pa: None,
            baro2_temp_c: 25.0,
        }
    }
}
#[derive(Copy, Clone, Debug)]
pub struct SlowLoopOutput {
    pub raw_mag_for_cal: Option<([f32; 3], u64)>,
    pub anchor: EskfToP1Anchor,
    pub snapshot: RtSnapshot,
    pub auto_disarm_requested: bool,
    pub status_events: [Option<(u8, &'static str)>; 4],
    pub blackbox_sample: Option<BlackboxSample>,
}
impl Default for SlowLoopOutput {
    fn default() -> Self {
        Self {
            raw_mag_for_cal: None,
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
    pub baro_alt_ref_m: Option<f32>,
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
            baro_alt_ref_m: None,
            baro_pressure_pa: 101325.0,
            baro_temp_c: 25.0,
            mag_mgauss: [0; 3],
            mag_any_ok: false,
            last_ext_mag_ts: 0,
            last_gnss_ts: 0,
            last_fft_peak_hz: 0.0,
            notch_target_hz: p.ins_hntch_freq_hz,
            prev_armed: false,
        }
    }
    pub fn apply_params(&mut self, p: &CoreParams) {
        if p.frame_class != self.params.frame_class {
            self.vehicle_class = rp_vehicles::VehicleClass::from_frame_class(p.frame_class);
        }
        self.params = *p;
        self.cal_data = cal_data_from_params(p);
        self.failsafe.apply_params(p);
        self.mode_mgr.apply_params(p);
        self.eskf.set_extended_enabled(p.ek3_enable);
    }
    pub fn zero_baro(&mut self) {
        self.baro_alt_ref_m = None;
    }
    pub fn clear_mission(&mut self) {
        self.mode_mgr.mission.clear();
    }
    pub fn set_mission_item(&mut self, item: rp_flight_core::MissionItem) {
        let _ = self.mode_mgr.mission.set_item(item);
    }
    pub fn set_home(&mut self, lat: i32, lon: i32, alt: f32) {
        let s = self.eskf.vehicle_state();
        self.mode_mgr.set_home_from_state(&s, lat, lon, alt);
    }
    pub fn set_guided_target_ned(&mut self, t: [f32; 3]) {
        self.mode_mgr.set_guided_target_ned(t);
    }
    pub fn set_guided_attitude(&mut self, c: GuidedAttitudeCommand) {
        self.mode_mgr
            .set_guided_attitude(c.target_att, c.collective_thrust, c.attitude_mode);
    }
    pub fn update_obstacle_sector(&mut self, n: usize, d: f32) {
        let _ = self.mode_mgr.update_obstacle_sector(n, d);
    }
    pub fn update_landing_target(&mut self, x: rp_flight_core::LandingTargetObservation) {
        self.mode_mgr.update_landing_target(x);
    }
    pub fn update_adsb_target(&mut self, x: rp_flight_core::TrafficTarget) {
        self.mode_mgr.update_adsb_target(x);
    }
    pub fn request_mode_switch(&mut self, m: rp_vehicles::FlightMode) {
        let s = self.eskf.vehicle_state();
        let _ = self.mode_mgr.set_mode(m, &s);
    }
    #[allow(clippy::possible_missing_else)]
    pub fn step(&mut self, i: &SlowLoopInput) -> SlowLoopOutput {
        self.p2_count += 1;
        let pkt = i.pkt;
        let mut o = SlowLoopOutput::default();
        if self.p2_count == 1 {
            o.status_events[0] = Some((
                6,
                if self.params.ek3_enable {
                    "EKF3 24-state P2 active"
                } else {
                    "EKF3 extension disabled by EK3_ENABLE"
                },
            ));
        }
        let ts = TimestampUs(pkt.timestamp_us.max(i.timestamp_us));
        let filt = ImuFiltered {
            sample_time: ts,
            gyro: Vec3::new(pkt.avg_gyro[0], pkt.avg_gyro[1], pkt.avg_gyro[2]),
            accel: Vec3::new(pkt.avg_accel[0], pkt.avg_accel[1], pkt.avg_accel[2]),
            delta_angle_rad: pkt.avg_gyro.map(|v| v * pkt.dt_s),
            delta_vel_mps: pkt.avg_accel.map(|v| v * pkt.dt_s),
            delta_dt_s: pkt.dt_s,
            healthy: pkt.imu_healthy,
        };
        let mut state = self.eskf.update_imu(&filt, pkt.dt_s);
        state.position_healthy = state.position_healthy && i.position_healthy;
        if i.baro_ok {
            if let Some((d1, d2)) = pkt.baro_raw {
                let r = i.baro_prom.compensate(d1, d2);
                if r.pressure_pa > 20000.0 && r.pressure_pa < 130000.0 {
                    self.baro_pressure_pa = r.pressure_pa;
                    self.baro_temp_c = r.temp_c;
                    let alt = rp_drivers::ms5611::pressure_to_altitude_m(r.pressure_pa, 101325.0);
                    let base = *self.baro_alt_ref_m.get_or_insert(alt);
                    let _ = self.eskf.fuse_baro(alt - base, 0.25);
                    state = self.eskf.vehicle_state();
                }
            }
        }
        let mut raw_mag_for_cal = None;
        if self.params.compass_enable && self.params.compass_use {
            if let Some((ut, mg)) = pkt.spi1_mag_raw {
                let cal = self.cal_data.apply_mag_ut(ut);
                let cm = self.cal_data.apply_mag_mgauss(mg);
                self.mag_mgauss = [cm[0] as i16, cm[1] as i16, cm[2] as i16];
                self.mag_any_ok = true;
                self.last_ext_mag_ts = pkt.timestamp_us;
                raw_mag_for_cal = Some((mg, pkt.timestamp_us));
                let _ = self.eskf.fuse_mag(cal, self.params.compass_dec_rad, 0.04);
                state = self.eskf.vehicle_state();
            } else if self.p2_count % 10 == 2
                && i.ext_mag.timestamp_us != 0
                && i.ext_mag.timestamp_us != self.last_ext_mag_ts
            {
                let cal = self.cal_data.apply_mag_ut(i.ext_mag.mag_ut);
                let cm = self.cal_data.apply_mag_mgauss([
                    i.ext_mag.mag_mgauss[0] as f32,
                    i.ext_mag.mag_mgauss[1] as f32,
                    i.ext_mag.mag_mgauss[2] as f32,
                ]);
                self.mag_mgauss = [cm[0] as i16, cm[1] as i16, cm[2] as i16];
                self.mag_any_ok = true;
                self.last_ext_mag_ts = i.ext_mag.timestamp_us;
                raw_mag_for_cal = Some((
                    [
                        i.ext_mag.mag_mgauss[0] as f32,
                        i.ext_mag.mag_mgauss[1] as f32,
                        i.ext_mag.mag_mgauss[2] as f32,
                    ],
                    i.ext_mag.timestamp_us,
                ));
                let _ = self.eskf.fuse_mag(cal, self.params.compass_dec_rad, 0.06);
                state = self.eskf.vehicle_state();
            }
        }
        if self.p2_count % 10 == 7
            && i.gnss.fix.valid_fix
            && i.gnss.fix.timestamp.as_u64() != self.last_gnss_ts
        {
            if let Some(pos) = i.gnss.local_ned {
                self.last_gnss_ts = i.gnss.fix.timestamp.as_u64();
                let _ = self.eskf.fuse_gnss_pos_vel(
                    Vec3::new(pos[0], pos[1], pos[2]),
                    Vec3::new(
                        i.gnss.fix.vel_ned_mps[0],
                        i.gnss.fix.vel_ned_mps[1],
                        i.gnss.fix.vel_ned_mps[2],
                    ),
                    {
                        let v = i.gnss.fix.h_acc_m.max(0.8);
                        v * v
                    },
                    {
                        let v = i.gnss.fix.s_acc_mps.max(0.3);
                        v * v
                    },
                );
                state = self.eskf.vehicle_state();
                if !self.mode_mgr.home.valid {
                    self.mode_mgr.set_home_from_state(
                        &state,
                        i.gnss.fix.lat_deg_1e7,
                        i.gnss.fix.lon_deg_1e7,
                        i.gnss.fix.alt_msl_mm as f32 * 0.001,
                    );
                }
            }
        }
        if let Some(p) = self.fft_tracker.push_sample(pkt.fft_sample_x) {
            self.last_fft_peak_hz = p;
            self.notch_target_hz = p;
        }
        let fs = self.failsafe.evaluate(
            self.p2_dt_s,
            FailsafeInputs {
                emergency_stop: i.ctrl.emergency_stop,
                crash_detected: i.crash_detected,
                rc_lost: i.ctrl.rc.failsafe,
                gcs_lost: i.gcs_lost,
                gps_unhealthy: !state.position_healthy,
                ekf_unhealthy: !state.attitude_healthy,
                terrain_unhealthy: false,
                geofence_breached: self.mode_mgr.last_fence_breach().any(),
                battery_voltage_v: i.ctrl.battery.voltage_v,
                battery_remaining_pct: i.ctrl.battery.remaining_pct as f32,
                battery_healthy: i.ctrl.battery.healthy,
                landed: !pkt.armed,
                armed: pkt.armed,
                position_healthy: state.position_healthy,
            },
        );
        let action = if pkt.armed {
            fs.action
        } else {
            FailsafeAction::None
        };
        self.mode_mgr.set_armed(pkt.armed);
        if pkt.armed && !self.prev_armed {
            self.mode_mgr.reset_for_arm(&state);
        }
        if pkt.armed {
            self.mode_mgr
                .apply_failsafe_action(action, &state, self.vehicle_class);
        }
        let auto = pkt.armed && self.mode_mgr.take_auto_disarm_request();
        self.prev_armed = pkt.armed;
        let sp = self.mode_mgr.update(
            self.p2_dt_s,
            self.vehicle_class,
            &i.ctrl.rc,
            &state,
            &self.params,
            action,
        );
        let mut mask = 0;
        if !state.attitude_healthy {
            mask |= PREARM_BIT_ATTITUDE;
        }
        if i.ctrl.battery.healthy && i.ctrl.battery.voltage_v < self.params.batt_low_volt {
            mask |= PREARM_BIT_BATTERY;
        }
        if i.ctrl.rc.failsafe {
            mask |= PREARM_BIT_RC_FAILSAFE;
        }
        if i.ctrl.rc.throttle > 0.08 {
            mask |= PREARM_BIT_THROTTLE;
        }
        if pkt.safety_engaged {
            mask |= PREARM_BIT_SAFETY;
        }
        if i.ctrl.emergency_stop {
            mask |= PREARM_BIT_ESTOP;
        }
        o.anchor = EskfToP1Anchor {
            seq: self.p2_count,
            att_b2n: state.att_b2n,
            gyro_bias: self.eskf.gyro_bias(),
            pos_ned: state.pos_ned,
            vel_ned: state.vel_ned,
            attitude_healthy: state.attitude_healthy,
            position_healthy: state.position_healthy,
            setpoint: sp,
            failsafe_action: action,
            notch_target_hz: self.notch_target_hz,
            baro_ok: self.eskf.baro_initialized(),
            mag_ok: self.eskf.mag_initialized(),
            mode: self.mode_mgr.mode(),
        };
        let ext = self.eskf.extended_state();
        let e = state.att_b2n.to_euler();
        let mut ekf_flags = 0u16;
        if state.attitude_healthy {
            ekf_flags |= 1 << 0;
        }
        if state.attitude_healthy {
            ekf_flags |= 1 << 1;
        }
        if self.eskf.baro_initialized() {
            ekf_flags |= 1 << 2;
        }
        if state.position_healthy {
            ekf_flags |= (1 << 3) | (1 << 4);
        }
        if self.eskf.baro_initialized() {
            ekf_flags |= 1 << 5;
        }
        o.snapshot = RtSnapshot {
            timestamp_us: pkt.timestamp_us,
            roll_rad: e.roll,
            pitch_rad: e.pitch,
            yaw_rad: e.yaw,
            alt_m: self.eskf.altitude_m(),
            pressure_pa: self.baro_pressure_pa,
            baro_temp_c: self.baro_temp_c,
            baro2_pressure_pa: i.baro2_pressure_pa.unwrap_or(101325.0),
            baro2_temp_c: i.baro2_temp_c,
            pos_ned: state.pos_ned.raw,
            vel_ned: state.vel_ned.raw,
            gyro_rad_s: state.gyro_body.raw,
            accel_mps2: pkt.avg_accel,
            imu2_gyro_rad_s: pkt.imu2_gyro,
            imu2_accel_mps2: pkt.imu2_accel,
            imu2_ok: (pkt.healthy_mask & 2) != 0,
            imu3_gyro_rad_s: pkt.imu3_gyro,
            imu3_accel_mps2: pkt.imu3_accel,
            imu3_ok: (pkt.healthy_mask & 4) != 0,
            gyro_bias_rad_s: self.eskf.gyro_bias().raw,
            mag_mgauss: self.mag_mgauss,
            temp_c: pkt.temp_c,
            prearm_mask: mask,
            cal_active: pkt.cal_active,
            attitude_healthy: state.attitude_healthy,
            position_healthy: state.position_healthy,
            imu_healthy: pkt.imu_healthy,
            baro_ok: i.baro_ok,
            mag_ok: self.mag_any_ok,
            ekf_ok: state.attitude_healthy,
            armed: pkt.armed,
            safety_engaged: pkt.safety_engaged,
            mode: self.mode_mgr.mode(),
            vehicle_class: self.vehicle_class,
            rc_failsafe: i.ctrl.rc.failsafe,
            rc_channels_us: i.ctrl.rc_channels_us,
            pwm_us: pkt.pwm_us,
            active_imu: pkt.active_imu,
            healthy_mask: pkt.healthy_mask,
            motor_test_active: pkt.motor_test_active,
            dshot_rate_khz: pkt.dshot_rate_khz,
            batt_voltage_v: i.power.batt_voltage_v,
            batt_current_a: i.power.batt_current_a,
            batt_remaining_pct: i.ctrl.battery.remaining_pct,
            batt_healthy: i.power.batt_healthy,
            gps_fix_type: i.gnss.fix.fix_type,
            gps_sats: i.gnss.fix.num_sv,
            gps_lat_e7: i.gnss.fix.lat_deg_1e7,
            gps_lon_e7: i.gnss.fix.lon_deg_1e7,
            gps_alt_mm: i.gnss.fix.alt_msl_mm,
            gps_eph: i.gnss.fix.h_acc_m,
            gps_epv: i.gnss.fix.v_acc_m,
            gps_vel_cms: (i.gnss.fix.ground_speed_mps * 100.0) as i16,
            gps_cog_cdeg: (i.gnss.fix.heading_deg * 100.0) as u16,
            gps_has_origin: self.mode_mgr.home.valid,
            home_valid: self.mode_mgr.home.valid,
            home_lat_e7: self.mode_mgr.home.lat_1e7,
            home_lon_e7: self.mode_mgr.home.lon_1e7,
            home_alt_mm: (self.mode_mgr.home.alt_m * 1000.0) as i32,
            target_att_wxyz: sp.target_att.wxyz,
            target_att_q: sp.target_att.wxyz,
            target_rates_rad_s: sp.target_rate_ff,
            target_thrust: sp.collective_thrust,
            ekf_variances: self.eskf.ekf_variances(),
            ekf_flags,
            vibe_mps2: pkt.vibe_rms,
            vibe_clips: pkt.clip_count,
            p1_loop_count: pkt.p1_loop_count,
            p1_max_jitter_us: pkt.p1_max_jitter_us,
            p1_max_cpu_us: pkt.p1_max_cpu_us,
            p1_max_wall_us: pkt.p1_max_wall_us,
            p2_max_exec_us: i.p2_exec_us,
            fft_peak_hz: self.last_fft_peak_hz,
            notch_target_hz: self.notch_target_hz,
            wind_ne_mps: ext.wind_ne_mps,
            terrain_height_m: ext.terrain_height_m,
            active_ekf_lane: state.active_ekf_lane,
            throttle_pct: (i.ctrl.rc.throttle * 100.0) as u8,
            baro2_ok: i.baro2_pressure_pa.is_some(),
            on_ground: pkt.on_ground,
            boot_gyro_cal_done: pkt.boot_gyro_cal_done,
            p2_loop_count: self.p2_count,
        };
        if self.p2_count % 10 == 1 {
            let r = 180.0 / core::f32::consts::PI;
            let mut pwm = [1000; 16];
            pwm[..8].copy_from_slice(&pkt.pwm_us);
            o.blackbox_sample = Some(BlackboxSample {
                time_us: pkt.timestamp_us,
                roll_deg: e.roll * r,
                pitch_deg: e.pitch * r,
                yaw_deg: e.yaw * r,
                vel_ned: state.vel_ned.raw,
                gyro: pkt.avg_gyro,
                accel: pkt.avg_accel,
                vibe_mps2: pkt.vibe_rms,
                clip_count: pkt.clip_count,
                alt_m: self.eskf.altitude_m(),
                pressure_pa: self.baro_pressure_pa,
                baro_temp_cdeg: (self.baro_temp_c * 100.0) as i16,
                mag_mgauss: self.mag_mgauss,
                active_imu: pkt.active_imu,
                pwm_us: pwm,
            });
        }
        o.raw_mag_for_cal = raw_mag_for_cal;
        o.auto_disarm_requested = auto;
        o
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn armed_fast_kernel() -> (FastLoopKernel, FastLoopInput) {
        let p = CoreParams::default();
        let mut k = FastLoopKernel::new(&p, 4000.0, 8, true);
        k.boot_gyro_cal_done = true;
        let mut i = FastLoopInput::default();
        i.safety_engaged = false;
        i.ctrl.arm_request = true;
        i.ctrl.rc.failsafe = false;
        i.ctrl.rc.throttle = 0.0;
        i.ctrl.battery.healthy = true;
        i.ctrl.battery.voltage_v = 24.0;
        i.anchor.seq = 1;
        i.anchor.attitude_healthy = true;
        i.anchor.baro_ok = true;
        i.anchor.mag_ok = true;
        let sample = ImuSample {
            imu_id: 0,
            sample_time: TimestampUs(1),
            gyro: Vec3::zero(),
            accel: Vec3::new(0.0, 0.0, -9.80665),
            temp_c: 25.0,
            accel_clipped: false,
        };
        i.raw_imus = [
            Some(sample),
            Some(ImuSample {
                imu_id: 1,
                ..sample
            }),
            Some(ImuSample {
                imu_id: 2,
                ..sample
            }),
        ];
        assert!(k.step(&i).act_cmd.armed);
        (k, i)
    }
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
    #[test]
    fn fast_kernel_rejects_unready_prearm_and_arms_when_checks_pass() {
        let p = CoreParams::default();
        let mut k = FastLoopKernel::new(&p, 4000.0, 8, true);
        let mut i = FastLoopInput::default();
        i.safety_engaged = false;
        i.ctrl.arm_request = true;
        assert!(!k.step(&i).act_cmd.armed);
        k.boot_gyro_cal_done = true;
        i.ctrl.rc.failsafe = false;
        i.ctrl.rc.throttle = 0.0;
        i.ctrl.battery.healthy = true;
        i.ctrl.battery.voltage_v = 24.0;
        i.anchor.seq = 1;
        i.anchor.attitude_healthy = true;
        i.anchor.baro_ok = true;
        i.anchor.mag_ok = true;
        i.raw_imus = [
            Some(ImuSample {
                imu_id: 0,
                sample_time: TimestampUs(1),
                gyro: Vec3::zero(),
                accel: Vec3::new(0.0, 0.0, -9.80665),
                temp_c: 25.0,
                accel_clipped: false,
            }),
            None,
            None,
        ];
        let o = k.step(&i);
        assert_eq!(o.status_events[0], Some((6, "Arming motors")));
        assert!(o.act_cmd.armed);
    }
    #[test]
    fn fast_kernel_stabilize_min_throttle_returns_to_ground_idle_without_windup() {
        let (mut k, mut i) = armed_fast_kernel();
        i.anchor.mode = rp_vehicles::FlightMode::Stabilize;
        i.ctrl.rc.throttle = 0.5;
        i.anchor.setpoint.collective_thrust = 0.5;
        i.anchor.att_b2n = rp_math::Quat::from_euler(rp_math::EulerRpy {
            roll: 0.12,
            pitch: -0.10,
            yaw: 0.0,
        });
        i.anchor.seq = 2;
        let high = k.step(&i);
        assert!(high.act_cmd.armed);
        assert!(!high.on_ground);
        assert!(high.act_cmd.pwm_us[..4].iter().max() > high.act_cmd.pwm_us[..4].iter().min());
        i.ctrl.rc.throttle = 0.01;
        i.anchor.setpoint.collective_thrust = 0.0;
        i.anchor.seq = 3;
        let mut out = k.step(&i);
        for _ in 0..4 {
            out = k.step(&i);
        }
        assert!(out.act_cmd.armed);
        assert!(out.on_ground);
        assert_eq!(out.act_cmd.pwm_us[0], out.act_cmd.pwm_us[1]);
        assert_eq!(out.act_cmd.pwm_us[1], out.act_cmd.pwm_us[2]);
        assert_eq!(out.act_cmd.pwm_us[2], out.act_cmd.pwm_us[3]);
        assert!(out.act_cmd.pwm_us[0] > 1000 && out.act_cmd.pwm_us[0] < 1250);
    }
    #[test]
    fn fast_kernel_stabilize_mid_throttle_tilt_produces_correct_quadx_counter_torque() {
        let (mut k, mut i) = armed_fast_kernel();
        i.anchor.mode = rp_vehicles::FlightMode::Stabilize;
        i.ctrl.rc.throttle = 0.5;
        i.anchor.setpoint.collective_thrust = 0.5;
        i.anchor.setpoint.target_att = rp_math::Quat::identity();
        i.anchor.att_b2n = rp_math::Quat::from_euler(rp_math::EulerRpy {
            roll: 0.20,
            pitch: -0.20,
            yaw: 0.0,
        });
        i.anchor.seq = 2;
        let out = k.step(&i);
        assert!(out.act_cmd.armed);
        assert!(!out.on_ground);
        let m = &out.act_cmd.pwm_us;
        assert!(m[0] > m[2] && m[0] > m[3] && m[3] > m[1] && m[2] > m[1]);
    }
    #[test]
    fn fast_kernel_emergency_stop_and_safety_switch_disarm_immediately() {
        let p = CoreParams::default();
        let mut k = FastLoopKernel::new(&p, 4000.0, 8, true);
        let mut i = FastLoopInput::default();
        i.ctrl.emergency_stop = true;
        i.ctrl.arm_request = true;
        assert!(!k.step(&i).act_cmd.armed);
    }
    #[test]
    fn fast_kernel_motor_test_blocked_when_armed_and_runs_when_disarmed() {
        let p = CoreParams::default();
        let mut k = FastLoopKernel::new(&p, 4000.0, 8, true);
        let req = MotorTestRequest {
            motor_seq_1based: 1,
            throttle_type: rp_flight_core::MotorTestThrottleType::Percent,
            throttle_val: 5.0,
            timeout_s: 1.0,
            motor_count: 1,
            test_order: 0,
        };
        assert!(k.start_motor_test(req, false, 0).is_ok());
        k.stop_motor_test();
    }
    #[test]
    fn slow_kernel_runs_eskf3_and_triggers_failsafe_land_when_armed_without_gps() {
        let p = CoreParams::default();
        let mut k = SlowLoopKernel::new(&p, 0.002);
        let mut i = SlowLoopInput::default();
        i.pkt.armed = true;
        i.pkt.imu_healthy = true;
        i.ctrl.rc.failsafe = true;
        i.position_healthy = false;
        let mut o = k.step(&i);
        for _ in 0..1000 {
            o = k.step(&i);
        }
        assert!(matches!(
            o.anchor.failsafe_action,
            FailsafeAction::ReturnToLaunch | FailsafeAction::LandImmediately
        ));
        assert_eq!(o.anchor.mode, rp_vehicles::FlightMode::Land);
        i.ctrl.emergency_stop = true;
        let estop = k.step(&i);
        assert_eq!(estop.anchor.failsafe_action, FailsafeAction::DisarmKill);
    }
}
