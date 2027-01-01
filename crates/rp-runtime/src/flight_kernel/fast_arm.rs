//! Fast loop arming state machine, pre-arm gate and armed actuator mixing.

use super::{ArmStage, FastLoopInput, FastLoopKernel, FastLoopOutput};
use crate::state::TonePattern;
use rp_bus::{ActuatorCommand, ImuFiltered, TimestampUs, VehicleState};
use rp_control::{
    apply_multicopter_idle_scaling_with_ground_state, AllocationStatus, ControlAllocator,
    InnerLoopController,
};
use rp_flight_core::{Armed, Disarmed, FailsafeAction, PreArmChecks, SafetyOutputStage};

impl FastLoopKernel {
    pub(super) fn update_on_ground(&mut self, i: &FastLoopInput) {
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
    }

    /// Runs one transition of the typestate arming machine and returns the actuator frame.
    pub(super) fn step_arming(
        &mut self,
        i: &FastLoopInput,
        state: &VehicleState,
        filt: &ImuFiltered,
        healthy_mask: u8,
        out: &mut FastLoopOutput,
    ) -> ActuatorCommand {
        let now = TimestampUs(i.timestamp_us);
        let stage = core::mem::replace(
            &mut self.arm_stage,
            ArmStage::Disarmed(SafetyOutputStage::new_disarmed()),
        );
        let (next, cmd) = match stage {
            ArmStage::Disarmed(s) if i.ctrl.arm_request => {
                self.try_arm(s, i, state, healthy_mask, out)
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
                self.disarm(s, now, out)
            }
            ArmStage::Armed(s) => {
                let frame = self.armed_frame(&s, i, state, filt);
                (ArmStage::Armed(s), frame)
            }
        };
        self.arm_stage = next;
        cmd
    }

    fn try_arm(
        &mut self,
        s: SafetyOutputStage<Disarmed>,
        i: &FastLoopInput,
        state: &VehicleState,
        healthy_mask: u8,
        out: &mut FastLoopOutput,
    ) -> (ArmStage, ActuatorCommand) {
        let now = TimestampUs(i.timestamp_us);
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
            let checks = self.prearm_checks(i, healthy_mask);
            match s.try_arm_checked(state, &i.ctrl.battery, &i.ctrl.rc, &self.params, &checks) {
                Ok(a) => {
                    self.stop_motor_test();
                    self.pid.reset();
                    self.prev_sat = AllocationStatus::default();
                    self.on_ground = true;
                    out.tone = Some(TonePattern::Arming);
                    out.system_armed_change = Some(true);
                    out.status_events[0] = Some((6, "Arming motors"));
                    let frame =
                        a.build_armed_frame(now, &[0.0; 16], &self.allocator.bipolar_servo_mask());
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

    fn prearm_checks(&self, i: &FastLoopInput, healthy_mask: u8) -> PreArmChecks {
        PreArmChecks {
            safety_switch_disengaged: !i.safety_engaged,
            emergency_stop: i.ctrl.emergency_stop,
            gyro_calibrated: self.boot_gyro_cal_done || self.relax_sim_prearm,
            accel_calibrated: self.relax_sim_prearm
                || self.params.ins_accoffs_x.abs() > 1e-6
                || self.params.ins_accoffs_y.abs() > 1e-6
                || self.params.ins_accoffs_z.abs() > 1e-6,
            imu_healthy: healthy_mask != 0,
            imu_agreeing: healthy_mask.count_ones() >= 2 || self.relax_sim_prearm,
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
        }
    }

    fn disarm(
        &mut self,
        s: SafetyOutputStage<Armed>,
        now: TimestampUs,
        out: &mut FastLoopOutput,
    ) -> (ArmStage, ActuatorCommand) {
        out.arm_request_clear = true;
        out.system_armed_change = Some(false);
        out.tone = Some(TonePattern::Disarm);
        out.status_events[0] = Some((6, "Disarming motors"));
        self.pid.reset();
        self.prev_sat = AllocationStatus::default();
        self.on_ground = true;
        self.last_motor_cmd = [0.0; 16];
        self.stall_ticks = [0; 16];
        let d = s.disarm();
        let frame = d.safe_disarmed_frame(now);
        (ArmStage::Disarmed(d), frame)
    }

    /// Rate controller and mixer output for an armed tick.
    fn armed_frame(
        &mut self,
        s: &SafetyOutputStage<Armed>,
        i: &FastLoopInput,
        state: &VehicleState,
        filt: &ImuFiltered,
    ) -> ActuatorCommand {
        let w = self.pid.update_with_ground_state(
            i.dt_s,
            &self.last_anchor.setpoint,
            state,
            filt,
            &self.params,
            self.prev_sat,
            self.on_ground,
        );
        let mut n = [0.0; 16];
        let feedback = self.allocation_feedback();
        self.prev_sat = self.allocator.allocate(&w, &feedback, &mut n);
        self.last_motor_cmd = n;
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
        s.build_armed_frame(
            TimestampUs(i.timestamp_us),
            &n,
            &self.allocator.bipolar_servo_mask(),
        )
    }
}
