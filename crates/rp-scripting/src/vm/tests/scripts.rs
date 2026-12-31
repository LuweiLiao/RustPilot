//! 预置示例脚本端到端行为。

use rp_vehicles::FlightMode;

use super::{snap_with_batt, snap_with_roll};

use crate::{
    samples::{WASM_BATT_RTL_GUARD, WASM_GIMBAL_STABILIZE, WASM_INFINITE_LOOP},
    vm::RustPilotWasmVm,
    ScriptCommand, ScriptEngine, ScriptReadSnapshot, ScriptStepOutcome,
};

#[test]
fn batt_rtl_guard_triggers_and_skips_accurately() {
    let mut vm: RustPilotWasmVm<4096> = RustPilotWasmVm::new();
    vm.load_module(WASM_BATT_RTL_GUARD).unwrap();

    // 1. 正常电压 23.4V：不应触发 RTL
    let mut cmd = None;
    let out_ok = vm.step(&snap_with_batt(23.4), 10_000, &mut cmd);
    assert!(matches!(
        out_ok,
        ScriptStepOutcome::Yielded {
            next_delay_ms: 100,
            ..
        }
    ));
    assert_eq!(cmd, None);
    assert_eq!(vm.last_statustext(), None);
    assert_eq!(vm.step_count(), 1);
    assert!(vm.last_fuel_used() > 0);

    // 2. 无传感器/未上电电压 0.5V (<= 1.0V)：不应误触发 RTL
    let out_zero = vm.step(&snap_with_batt(0.5), 10_000, &mut cmd);
    assert!(matches!(
        out_zero,
        ScriptStepOutcome::Yielded {
            next_delay_ms: 100,
            ..
        }
    ));
    assert_eq!(cmd, None);

    // 3. 低压 20.5V (1.0 < v < 21.0)：触发 RTL (mode 6) 并上报 statustext(4, 101)
    let out_low = vm.step(&snap_with_batt(20.5), 10_000, &mut cmd);
    assert!(matches!(
        out_low,
        ScriptStepOutcome::Yielded {
            next_delay_ms: 100,
            ..
        }
    ));
    assert_eq!(cmd, Some(ScriptCommand::RequestModeSwitch(FlightMode::Rtl)));
    assert_eq!(vm.last_statustext(), Some((4, 101)));
    assert_eq!(vm.last_commands().len(), 2);
    assert_eq!(
        vm.last_commands()[0],
        Some(ScriptCommand::RequestModeSwitch(FlightMode::Rtl))
    );
    assert_eq!(
        vm.last_commands()[1],
        Some(ScriptCommand::SendStatusText {
            severity: 4,
            code: 101
        })
    );
    assert_eq!(vm.step_count(), 3);
    assert_eq!(vm.fault_count(), 0);
}

#[test]
fn gimbal_stabilize_outputs_proportional_and_clamped_servo() {
    let mut vm: RustPilotWasmVm<4096> = RustPilotWasmVm::new();
    vm.load_module(WASM_GIMBAL_STABILIZE).unwrap();

    // 滚转 +0.6 rad -> 期望舵机输出 -0.6 * 0.5 = -0.3
    let mut cmd = None;
    let out = vm.step(&snap_with_roll(0.6), 10_000, &mut cmd);
    assert!(matches!(
        out,
        ScriptStepOutcome::Yielded {
            next_delay_ms: 50,
            ..
        }
    ));
    match cmd {
        Some(ScriptCommand::SetAuxServo {
            channel,
            normalized,
        }) => {
            assert_eq!(channel, 4);
            assert!(
                (normalized - (-0.3)).abs() < 1e-4,
                "unexpected servo output {normalized}"
            );
        }
        other => panic!("expected SetAuxServo, got {other:?}"),
    }

    // 滚转 -2.6 rad -> -(-2.6) * 0.5 = +1.3 -> 限幅至 +1.0
    let out2 = vm.step(&snap_with_roll(-2.6), 10_000, &mut cmd);
    assert!(matches!(
        out2,
        ScriptStepOutcome::Yielded {
            next_delay_ms: 50,
            ..
        }
    ));
    match cmd {
        Some(ScriptCommand::SetAuxServo {
            channel,
            normalized,
        }) => {
            assert_eq!(channel, 4);
            assert!((normalized - 1.0).abs() < 1e-5);
        }
        other => panic!("expected SetAuxServo, got {other:?}"),
    }
}

#[test]
fn infinite_loop_hits_deterministic_fuel_exhausted() {
    let mut vm: RustPilotWasmVm<4096> = RustPilotWasmVm::new();
    vm.load_module(WASM_INFINITE_LOOP).unwrap();

    let mut cmd = None;
    let budget = 250;
    let out = vm.step(&ScriptReadSnapshot::default(), budget, &mut cmd);
    assert_eq!(out, ScriptStepOutcome::FuelExhausted { fuel_used: budget });
    assert_eq!(vm.last_fuel_used(), budget);
    assert_eq!(cmd, None);
    assert_eq!(vm.fault_count(), 0);
}
