//! 纯 Rust 零堆分配 WebAssembly 1.0 燃料计费脚本沙箱任务（20 Hz）与热加载信号。

use core::sync::atomic::Ordering;

use embassy_time::Timer;
use rp_bus::{TimestampUs, VehicleState};
use rp_flight_core::AuthoritySource;
use rp_scripting::{
    samples::WASM_GIMBAL_STABILIZE, RustPilotWasmVm, ScriptCommand, ScriptEngine,
    ScriptReadSnapshot, ScriptStepOutcome,
};

use super::WASM;
use crate::board_state::copy_uploaded_wasm_script;
use crate::rt_loop;

pub fn notify_wasm_hot_reload(revision: u32) {
    WASM.reload.signal(revision);
}

#[embassy_executor::task]
pub async fn script_sandbox_task() {
    let mut vm: RustPilotWasmVm<2048> = RustPilotWasmVm::new();
    let _ = vm.load_module(WASM_GIMBAL_STABILIZE);
    WASM.active_rev.store(0, Ordering::Relaxed);
    WASM.active_bytes
        .store(WASM_GIMBAL_STABILIZE.len() as u32, Ordering::Relaxed);
    let mut script_scratch = [0u8; 4096];

    loop {
        // 检查 MAVFTP 上传 `/APM/SCRIPTS/MAIN.WASM` 触发的免重启热加载信号
        if let Some(new_rev) = WASM.reload.try_take() {
            let n = copy_uploaded_wasm_script(&mut script_scratch).await;
            vm.reset_sandbox();
            if n > 0 && vm.load_module(&script_scratch[..n]).is_ok() {
                WASM.active_rev.store(new_rev, Ordering::Relaxed);
                WASM.active_bytes.store(n as u32, Ordering::Relaxed);
            } else {
                // 空脚本（被删除）或非法 Wasm：优雅回退至内置安全默认脚本，绝不宕机
                let _ = vm.load_module(WASM_GIMBAL_STABILIZE);
                WASM.active_rev.store(0, Ordering::Relaxed);
                WASM.active_bytes
                    .store(WASM_GIMBAL_STABILIZE.len() as u32, Ordering::Relaxed);
            }
        }

        let snap = rt_loop::read_snapshot();
        let params = rt_loop::read_current_params();
        let pwr = crate::power_adc::read_power_readings();

        if !params.scr_enable {
            Timer::after_millis(200).await;
            continue;
        }

        let read_snap = ScriptReadSnapshot {
            now: TimestampUs(snap.timestamp_us),
            state: VehicleState {
                timestamp: TimestampUs(snap.timestamp_us),
                att_b2n: rp_math::Quat::from_wxyz_normalized(
                    snap.attitude_wxyz[0],
                    snap.attitude_wxyz[1],
                    snap.attitude_wxyz[2],
                    snap.attitude_wxyz[3],
                ),
                gyro_body: rp_math::Vec3::new(
                    snap.gyro_rad_s[0],
                    snap.gyro_rad_s[1],
                    snap.gyro_rad_s[2],
                ),
                pos_ned: rp_math::Vec3::new(snap.pos_ned[0], snap.pos_ned[1], snap.pos_ned[2]),
                vel_ned: rp_math::Vec3::new(snap.vel_ned[0], snap.vel_ned[1], snap.vel_ned[2]),
                airspeed_mps: None,
                active_ekf_lane: 0,
                attitude_healthy: snap.attitude_healthy,
                position_healthy: snap.baro_ok,
            },
            battery: {
                let (empty, full) = rp_runtime::state::battery_voltage_range(
                    params.batt_low_volt,
                    params.batt_crt_volt,
                );
                pwr.to_battery_status(empty, full)
            },
            armed: snap.armed,
            wind_ne_mps: [0.0; 2],
            rangefinder_m: 0.0,
            adsb_threat_level: 0,
        };

        let mut out_cmd: Option<ScriptCommand> = None;
        let budget = params.scr_vm_i_count.clamp(100, 100_000);
        let outcome = vm.step(&read_snap, budget, &mut out_cmd);

        WASM.steps.store(vm.step_count(), Ordering::Relaxed);
        WASM.last_fuel.store(vm.last_fuel_used(), Ordering::Relaxed);
        WASM.faults.store(vm.fault_count(), Ordering::Relaxed);

        if let Some(cmd) = out_cmd {
            match cmd {
                ScriptCommand::SetAuxServo {
                    channel: _,
                    normalized,
                } => {
                    WASM.servo_mille
                        .store((normalized * 1000.0) as i32, Ordering::Relaxed);
                }
                // 脚本的一切请求都以 `WasmScript`（最低优先级、需租约）身份仲裁。
                ScriptCommand::RequestModeSwitch(mode) => {
                    rt_loop::request_mode_switch_from(AuthoritySource::WasmScript, mode);
                }
                ScriptCommand::SendStatusText { .. } => {}
                ScriptCommand::SetNavTargetNed {
                    north_m,
                    east_m,
                    down_m,
                } => {
                    rt_loop::request_guided_target_ned_from(
                        AuthoritySource::WasmScript,
                        [north_m, east_m, down_m],
                    );
                }
                ScriptCommand::SetAttitudeQuat { q_wxyz, thrust } => {
                    let cmd = rt_loop::GuidedAttitudeCommand {
                        target_att: rp_math::Quat::from_wxyz_normalized(
                            q_wxyz[0], q_wxyz[1], q_wxyz[2], q_wxyz[3],
                        ),
                        collective_thrust: thrust,
                        attitude_mode: rp_control::AttitudeControlMode::GeometricSo3,
                    };
                    rt_loop::request_guided_attitude_from(AuthoritySource::WasmScript, cmd);
                }
                ScriptCommand::SetGimbalQuat { .. } => {}
                ScriptCommand::CameraTrigger => {}
            }
        }

        let delay_ms = match outcome {
            ScriptStepOutcome::Yielded { next_delay_ms, .. } => next_delay_ms.clamp(20, 500) as u64,
            ScriptStepOutcome::FuelExhausted { .. } => 100,
            ScriptStepOutcome::Faulted => {
                vm.reset_sandbox();
                let _ = vm.load_module(WASM_GIMBAL_STABILIZE);
                WASM.active_rev.store(0, Ordering::Relaxed);
                250
            }
            ScriptStepOutcome::Halted => 500,
        };
        Timer::after_millis(delay_ms).await;
    }
}
