use crate::state::*;
use rp_bus::ActuatorCommand;
use rp_flight_core::{MotorTestRejectReason, MotorTestRequest};
use rp_params::CoreParams;
#[derive(Copy, Clone, Debug)]
pub struct FastLoopInput {
    pub timestamp_us: u64,
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub ctrl: RtControlInput,
    pub safety_engaged: bool,
    pub armed: bool,
}
impl Default for FastLoopInput {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            gyro: [0.0; 3],
            accel: [0.0, 0.0, -9.80665],
            ctrl: RtControlInput::default(),
            safety_engaged: true,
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
    pub params: CoreParams,
    pub p1_freq_hz: f32,
    pub p2_decim_div: u8,
    pub relax_sim_prearm: bool,
    pub tick: u32,
    pub armed: bool,
    pub motor_test_active: bool,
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
        let mut o = FastLoopOutput::default();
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
    pub params: CoreParams,
    pub p2_dt_s: f32,
    pub p2_count: u32,
    pub cal_data: rp_estimator::SensorCalibrationData,
    pub vehicle_class: rp_vehicles::VehicleClass,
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
            params: *p,
            p2_dt_s: dt,
            p2_count: 0,
            cal_data: cal_data_from_params(p),
            vehicle_class: rp_vehicles::VehicleClass::QuadCopter,
        }
    }
    pub fn apply_params(&mut self, p: &CoreParams) {
        self.params = *p;
        self.cal_data = cal_data_from_params(p);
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
