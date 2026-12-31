//! 越界访问故障隔离与沙箱复位恢复。

use super::snap_with_roll;

use crate::{
    samples::WASM_GIMBAL_STABILIZE, vm::RustPilotWasmVm, ScriptEngine, ScriptReadSnapshot,
    ScriptStepOutcome,
};

#[test]
fn oob_memory_access_traps_and_recovers_via_reset_sandbox() {
    // 手工构造包含 (memory 1) 且在 update() 中访问地址 4096 (超出 4096B 沙箱) 的 Wasm 二进制
    // (module
    //   (type (func (result i32)))
    //   (func (export "update") (type 0)
    //     i32.const 4096   ;; 0x41 0x80 0x20
    //     i32.load align=2 offset=0 ;; 0x28 0x02 0x00
    //   )
    //   (memory 1)
    // )
    const WASM_OOB_LOAD: &[u8] = &[
        0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00, // magic + version
        0x01, 0x05, 0x01, 0x60, 0x00, 0x01, 0x7F, // Type: () -> i32
        0x03, 0x02, 0x01, 0x00, // Function: func 0 -> type 0
        0x05, 0x03, 0x01, 0x00, 0x01, // Memory: min 1 page (clamped to MEM_BYTES=4096)
        0x07, 0x0A, 0x01, 0x06, b'u', b'p', b'd', b'a', b't', b'e', 0x00, 0x00, // Export
        0x0A, 0x0A, 0x01, // Code section: 1 body
        0x08, // body_size = 8
        0x00, // 0 locals
        0x41, 0x80, 0x20, // i32.const 4096 (signed LEB128: 0x80 0x20 = 4096)
        0x28, 0x02, 0x00, // i32.load align=2 offset=0
        0x0B, // end
    ];

    let mut vm: RustPilotWasmVm<4096> = RustPilotWasmVm::new();
    vm.load_module(WASM_OOB_LOAD).unwrap();

    let mut cmd = None;
    assert_eq!(
        vm.step(&ScriptReadSnapshot::default(), 1000, &mut cmd),
        ScriptStepOutcome::Faulted
    );
    assert!(vm.is_faulted());
    assert_eq!(vm.fault_count(), 1);
    assert_eq!(cmd, None);

    // 故障隔离期内后续 step 保持 Faulted，不执行指令
    assert_eq!(
        vm.step(&ScriptReadSnapshot::default(), 1000, &mut cmd),
        ScriptStepOutcome::Faulted
    );

    // 通过 reset_sandbox 复位沙箱并重新加载合法脚本后完全恢复
    vm.reset_sandbox();
    assert!(!vm.is_faulted());
    assert!(!vm.is_loaded());
    assert_eq!(vm.fault_count(), 0);
    assert_eq!(
        vm.step(&ScriptReadSnapshot::default(), 1000, &mut cmd),
        ScriptStepOutcome::Halted
    );

    vm.load_module(WASM_GIMBAL_STABILIZE).unwrap();
    let recovered = vm.step(&snap_with_roll(0.4), 10_000, &mut cmd);
    assert!(matches!(
        recovered,
        ScriptStepOutcome::Yielded {
            next_delay_ms: 50,
            ..
        }
    ));
    assert_eq!(vm.step_count(), 1);
}
