//! 执行器输出级：解锁时走 PID + 控制分配，未解锁时输出安全帧（含电机测试）。

use rp_bus::{ImuFiltered, TimestampUs};
use rp_control::{
    apply_multicopter_idle_scaling, ActuatorFeedback, AttitudeRateSetpoint, ControlAllocator,
    InnerLoopController,
};
use rp_math::clamp_f32;
use rp_vehicles::VehicleClass;

use super::{ArduSitl, SITL_DT_S};

impl ArduSitl {
    pub(super) fn drive_actuators(
        &mut self,
        now: TimestampUs,
        target: AttitudeRateSetpoint,
        filt: ImuFiltered,
    ) {
        if let Some(ref armed) = self.armed_stage {
            let wrench = self.controller.update(
                SITL_DT_S,
                &target,
                &self.bus.state,
                &filt,
                &self.params,
                self.prev_sat,
            );
            let mut norm = [0.0f32; 16];
            self.prev_sat =
                self.allocator
                    .allocate(&wrench, &ActuatorFeedback::default(), &mut norm);
            let motor_cnt = match self.vehicle {
                VehicleClass::QuadCopter => match self.params.frame_class {
                    2 => 6,
                    3 => 8,
                    _ => 4,
                },
                VehicleClass::TiltTricopter => 3,
                _ => 0,
            };
            if motor_cnt > 0 {
                apply_multicopter_idle_scaling(
                    motor_cnt,
                    target.collective_thrust,
                    &mut norm,
                    self.params.mot_spin_arm,
                    self.params.mot_spin_min,
                );
            }
            let bipolar = self.allocator.bipolar_servo_mask();
            let mut cmd = armed.build_armed_frame(now, &norm, &bipolar);
            for (idx, ov) in self.aux_servo_override.iter().enumerate() {
                if let Some(us) = ov {
                    cmd.pwm_us[idx] = *us;
                }
            }
            self.bus.actuators = cmd;
            // 模拟负载电流消耗
            let avg_thr: f32 = self.bus.actuators.normalized[..4].iter().sum::<f32>() * 0.25;
            self.bus.battery.current_a = 1.2 + avg_thr * 24.0;
            self.bus.battery.voltage_v = (24.6 - avg_thr * 0.8).max(21.0);
        } else if let Some(ref disarmed) = self.disarmed_stage {
            self.controller.reset();
            let mut cmd = disarmed.safe_disarmed_frame(now);
            let mut test_pwm = [1000u16; 16];
            if self
                .motor_test
                .update(self.sim_time_us, false, false, &mut test_pwm)
            {
                for (i, &pw) in test_pwm.iter().enumerate().take(8) {
                    cmd.pwm_us[i] = pw;
                    cmd.normalized[i] = clamp_f32((pw as f32 - 1000.0) / 1000.0, 0.0, 1.0);
                }
            }
            for (idx, ov) in self.aux_servo_override.iter().enumerate() {
                if let Some(us) = ov {
                    cmd.pwm_us[idx] = *us;
                }
            }
            self.bus.actuators = cmd;
            self.bus.battery.current_a = 0.8;
            self.bus.battery.voltage_v = 24.6;
        }
        self.bus.battery.timestamp = now;
    }
}
