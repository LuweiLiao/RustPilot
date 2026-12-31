//! VTOL flight modes (QStabilize / QHover / QLoiter / QRtl) and transition triggers.

use super::*;

impl FlightModeManager {
    pub(super) fn update_qstabilize(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        self.vtol.request_multicopter();
        let blend = self.vtol.update(dt, state.airspeed_mps);
        let mut sp = self.update_stabilize(dt, VehicleClass::QuadCopter, rc, state);
        sp.tilt_angle_rad = vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad);
        sp
    }

    pub(super) fn update_qhover(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
    ) -> AttitudeRateSetpoint {
        self.vtol.request_multicopter();
        let blend = self.vtol.update(dt, state.airspeed_mps);
        let mut sp = self.update_alt_hold(dt, VehicleClass::QuadCopter, rc, state);
        sp.tilt_angle_rad = vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad);
        sp
    }

    pub(super) fn update_qloiter(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        rc: &RcInput,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        self.vtol.request_multicopter();
        let blend = self.vtol.update(dt, state.airspeed_mps);
        let mut sp = self.update_loiter(dt, VehicleClass::QuadCopter, rc, state, params);
        sp.tilt_angle_rad = vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad);
        sp
    }

    pub(super) fn update_qrtl(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        state: &VehicleState,
        params: &CoreParams,
    ) -> AttitudeRateSetpoint {
        self.update_rtl(dt, vehicle_class, state, params, true)
    }

    /// QRTL 固定翼高速返航段：VTOL 仍在前飞且距返航点较远时返回 `Some`（FW 航段指令）；
    /// 临近时请求回转多旋翼并返回 `None`，由 RTL 状态机接手悬停垂直降落。
    pub(super) fn qrtl_fixed_wing_return(
        &mut self,
        dt: f32,
        vehicle_class: VehicleClass,
        state: &VehicleState,
        params: &CoreParams,
        rtl_ne: [f32; 2],
        rtl_cruise_alt: f32,
    ) -> Option<AttitudeRateSetpoint> {
        if !is_vtol(vehicle_class) || self.vtol.phase() != VtolPhase::FixedWing {
            return None;
        }
        let cur_ne = [state.pos_ned.x(), state.pos_ned.y()];
        let dist = horiz_dist(cur_ne, rtl_ne);
        if dist > (params.wpnav_radius_m * 8.0).max(25.0) {
            let blend = self.vtol.update(dt, state.airspeed_mps);
            let mut sp = self.fly_fw_leg(dt, cur_ne, rtl_ne, rtl_cruise_alt, state);
            sp.tilt_angle_rad = vtol_aux_value(vehicle_class, blend.fw_weight, blend.tilt_rad);
            return Some(sp);
        }
        self.vtol.request_multicopter();
        self.rtl_phase = RtlPhase::Cruise;
        None
    }

    /// 模式切入时的过渡触发：Q 模式回转多旋翼，固定翼模式转前飞。
    pub(super) fn request_vtol_phase_for_mode(&mut self, mode: FlightMode) {
        match mode {
            FlightMode::QStabilize | FlightMode::QHover | FlightMode::QLoiter => {
                self.vtol.request_multicopter();
            }
            FlightMode::Fbwa | FlightMode::Cruise => {
                self.vtol.request_fixed_wing();
            }
            _ => {}
        }
    }

    /// 任务指令 `MAV_CMD_DO_VTOL_TRANSITION`（MAV_VTOL_STATE_FW = 4, MAV_VTOL_STATE_MC = 3）
    pub(super) fn command_vtol_transition(&mut self, mav_vtol_state: f32) {
        if mav_vtol_state >= 3.5 {
            self.vtol.request_fixed_wing();
        } else {
            self.vtol.request_multicopter();
        }
    }
}

#[inline(always)]
pub(super) fn is_vtol(class: VehicleClass) -> bool {
    matches!(
        class,
        VehicleClass::VtolQuadPlane | VehicleClass::VtolTiltrotor
    )
}

#[inline(always)]
pub(super) fn vtol_aux_value(class: VehicleClass, fw_weight: f32, tilt_rad: f32) -> f32 {
    match class {
        VehicleClass::VtolQuadPlane => fw_weight,
        VehicleClass::VtolTiltrotor => tilt_rad,
        _ => 0.0,
    }
}
