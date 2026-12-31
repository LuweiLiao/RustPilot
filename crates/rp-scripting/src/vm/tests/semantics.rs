//! 指令语义：线性内存、全局变量、控制流、整数与浮点运算。

use crate::{
    vm::{float::sqrt_f32, RustPilotWasmVm},
    ScriptEngine, ScriptReadSnapshot, ScriptStepOutcome,
};

#[test]
fn memory_globals_internal_call_and_f32_math_work() {
    // 测试：mutable global 计数器 + 线性内存 store/load + 内部函数调用 + sqrt/trunc/convert + step 导出名
    // (module
    //   (type $t0 (func (param i32) (result i32))) ;; helper: f32.sqrt(f32(x)) -> i32
    //   (type $t1 (func (result i32)))             ;; step: inc global, store/load mem[0], call helper(16) + mem[0]
    //   (func $helper (type 0)
    //     local.get 0
    //     f32.convert_i32_s
    //     f32.sqrt
    //     i32.trunc_f32_s
    //   )
    //   (func (export "step") (type 1)
    //     global.get 0
    //     i32.const 1
    //     i32.add
    //     global.set 0
    //     i32.const 0
    //     global.get 0
    //     i32.store align=2 offset=0
    //     i32.const 16
    //     call 0
    //     i32.const 0
    //     i32.load align=2 offset=0
    //     i32.add
    //   )
    //   (memory 1)
    //   (global (mut i32) (i32.const 10))
    // )
    const WASM_RICH: &[u8] = &[
        0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00, // magic
        // Type section (id=1, size=10=0x0A)
        0x01, 0x0A, 0x02, 0x60, 0x01, 0x7F, 0x01, 0x7F, // type 0: (i32) -> i32
        0x60, 0x00, 0x01, 0x7F, // type 1: () -> i32
        // Function section (id=3, size=3)
        0x03, 0x03, 0x02, 0x00, 0x01, // Memory section (id=5, size=3)
        0x05, 0x03, 0x01, 0x00, 0x01,
        // Global section (id=6, size=6): 1 mutable i32 = 10
        0x06, 0x06, 0x01, 0x7F, 0x01, 0x41, 0x0A, 0x0B,
        // Export section (id=7, size=8): "step" -> func 1
        0x07, 0x08, 0x01, 0x04, b's', b't', b'e', b'p', 0x00, 0x01,
        // Code section (id=10, size = 1 + 1 + 7 + 1 + 26 = 36 = 0x24)
        0x0A, 0x24, 0x02, // Body 0 (helper): size = 7
        0x07, 0x00, 0x20, 0x00, 0xB2, 0x91, 0xA8, 0x0B,
        // Body 1 (step): size = 26 = 0x1A
        0x1A, 0x00, 0x23, 0x00, // global.get 0
        0x41, 0x01, // i32.const 1
        0x6A, // i32.add
        0x24, 0x00, // global.set 0
        0x41, 0x00, // i32.const 0 (addr)
        0x23, 0x00, // global.get 0
        0x36, 0x02, 0x00, // i32.store align=2 offset=0
        0x41, 0x10, // i32.const 16
        0x10, 0x00, // call 0 (sqrt(16) = 4)
        0x41, 0x00, // i32.const 0
        0x28, 0x02, 0x00, // i32.load align=2 offset=0
        0x6A, // i32.add
        0x0B, // end
    ];

    let mut vm: RustPilotWasmVm<256> = RustPilotWasmVm::new();
    vm.load_module(WASM_RICH).unwrap();

    let mut cmd = None;
    // 第 1 次步进：global 10 -> 11，sqrt(16)=4，返回 15
    assert!(matches!(
        vm.step(&ScriptReadSnapshot::default(), 1000, &mut cmd),
        ScriptStepOutcome::Yielded {
            next_delay_ms: 15,
            ..
        }
    ));
    assert_eq!(&vm.memory()[..4], &11u32.to_le_bytes());

    // 第 2 次步进：global 11 -> 12，sqrt(16)=4，返回 16
    assert!(matches!(
        vm.step(&ScriptReadSnapshot::default(), 1000, &mut cmd),
        ScriptStepOutcome::Yielded {
            next_delay_ms: 16,
            ..
        }
    ));
    assert_eq!(&vm.memory()[..4], &12u32.to_le_bytes());
}

#[test]
fn sqrt_f32_matches_ieee_reference() {
    assert_eq!(sqrt_f32(0.0).to_bits(), 0.0f32.to_bits());
    assert_eq!(sqrt_f32(-0.0).to_bits(), (-0.0f32).to_bits());
    assert!(sqrt_f32(-1.0).is_nan());
    assert!(sqrt_f32(f32::NAN).is_nan());
    assert_eq!(sqrt_f32(f32::INFINITY), f32::INFINITY);
    for &v in &[1.0f32, 2.0, 4.0, 9.0, 0.25, 1e-40, 1e30] {
        let got = sqrt_f32(v);
        let want = (v as f64).sqrt() as f32;
        assert!(
            (got - want).abs() <= want.abs() * 1e-6 + 1e-45,
            "sqrt({v}): got {got}, want {want}"
        );
    }
}

#[test]
fn control_flow_if_else_loop_br_if_select_and_halted_return() {
    // 测试：loop + br_if 累加 1..=5 (=15)，if/else 含返回值，select，负数返回触发 Halted
    // (module
    //   (type (func (result i32)))
    //   (func (export "update") (type 0)
    //     (local $i i32) (local $sum i32)
    //     (loop
    //       local.get 0
    //       i32.const 1
    //       i32.add
    //       local.tee 0
    //       local.get 1
    //       i32.add
    //       local.set 1
    //       local.get 0
    //       i32.const 5
    //       i32.lt_s
    //       br_if 0
    //     )
    //     ;; sum == 15 -> if/else 返回 100 else 200
    //     local.get 1
    //     i32.const 15
    //     i32.eq
    //     if (result i32)
    //       i32.const 42
    //       i32.const 99
    //       i32.const 1
    //       select          ;; picks 42
    //     else
    //       i32.const 999
    //     end
    //   )
    // )
    const WASM_CTRL: &[u8] = &[
        0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00, 0x01, 0x05, 0x01, 0x60, 0x00, 0x01, 0x7F,
        0x03, 0x02, 0x01, 0x00, 0x07, 0x0A, 0x01, 0x06, b'u', b'p', b'd', b'a', b't', b'e', 0x00,
        0x00, // Code section: count=1, body_size=46 (0x2E), sec_size=48 (0x30)
        0x0A, 0x30, 0x01, 0x2E, 0x01, 0x02, 0x7F, // 2x i32 locals (3)
        0x03, 0x40, // loop (2)
        0x20, 0x00, // local.get 0 (2)
        0x41, 0x01, // i32.const 1 (2)
        0x6A, // i32.add (1)
        0x22, 0x00, // local.tee 0 (2)
        0x20, 0x01, // local.get 1 (2)
        0x6A, // i32.add (1)
        0x21, 0x01, // local.set 1 (2)
        0x20, 0x00, // local.get 0 (2)
        0x41, 0x05, // i32.const 5 (2)
        0x48, // i32.lt_s (1)
        0x0D, 0x00, // br_if 0 (2)
        0x0B, // end loop (1)
        0x20, 0x01, // local.get 1 (2)
        0x41, 0x0F, // i32.const 15 (2)
        0x46, // i32.eq (1)
        0x04, 0x7F, // if (result i32) (2)
        0x41, 0x2A, // i32.const 42 (2)
        0x41, 0xE3, 0x00, // i32.const 99 (3)
        0x41, 0x01, // i32.const 1 (2)
        0x1B, // select (1)
        0x05, // else (1)
        0x41, 0xE7, 0x07, // i32.const 999 (3)
        0x0B, // end if (1)
        0x0B, // end func (1)
    ];

    let mut vm: RustPilotWasmVm<256> = RustPilotWasmVm::new();
    vm.load_module(WASM_CTRL).unwrap();
    let mut cmd = None;
    let out = vm.step(&ScriptReadSnapshot::default(), 5000, &mut cmd);
    assert!(matches!(
        out,
        ScriptStepOutcome::Yielded {
            next_delay_ms: 42,
            ..
        }
    ));

    // 负返回值 -> Halted
    const WASM_HALT: &[u8] = &[
        0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00, 0x01, 0x05, 0x01, 0x60, 0x00, 0x01, 0x7F,
        0x03, 0x02, 0x01, 0x00, 0x07, 0x0A, 0x01, 0x06, b'u', b'p', b'd', b'a', b't', b'e', 0x00,
        0x00, 0x0A, 0x06, 0x01, 0x04, 0x00, 0x41, 0x7F, 0x0B, // i32.const -1
    ];
    vm.load_module(WASM_HALT).unwrap();
    assert_eq!(
        vm.step(&ScriptReadSnapshot::default(), 100, &mut cmd),
        ScriptStepOutcome::Halted
    );
}

#[test]
fn i32_f32_alu_block_br_and_trap_guards() {
    // 测试 i32/f32 运算、f32.store/load、block+br、drop、nop、unreachable 与除零陷阱
    // update():
    //   nop
    //   (block (result i32)
    //     i32.const 100
    //     i32.const 30
    //     i32.sub        ;; 70
    //     i32.const 7
    //     i32.div_s      ;; 10
    //     i32.const 1
    //     i32.shl        ;; 20
    //     i32.const 1
    //     i32.shr_u      ;; 10
    //     i32.const 3
    //     i32.rem_s      ;; 1
    //     i32.const 6
    //     i32.or         ;; 7
    //     i32.const 2
    //     i32.xor        ;; 5
    //     ;; f32 store/load + abs + add/sub/div: (abs(-4.0) + 6.0 - 2.0) / 2.0 = 4.0
    //     i32.const 0
    //     f32.const -4.0
    //     f32.abs
    //     f32.store align=2 offset=0
    //     i32.const 0
    //     f32.load align=2 offset=0
    //     f32.const 6.0
    //     f32.add
    //     f32.const 2.0
    //     f32.sub
    //     f32.const 2.0
    //     f32.div
    //     i32.trunc_f32_s ;; 4
    //     i32.add         ;; 5 + 4 = 9
    //     br 0
    //     i32.const 999   ;; unreachable due to br 0
    //   )
    const WASM_ALU: &[u8] = &[
        0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00, 0x01, 0x05, 0x01, 0x60, 0x00, 0x01, 0x7F,
        0x03, 0x02, 0x01, 0x00, 0x05, 0x03, 0x01, 0x00, 0x01, 0x07, 0x0A, 0x01, 0x06, b'u', b'p',
        b'd', b'a', b't', b'e', 0x00, 0x00,
        // Code: 1 body, body_size = 69 (0x45), sec_size = 71 (0x47)
        0x0A, 0x47, 0x01, 0x45, 0x00, // 0 locals (1)
        0x01, // nop (1)
        0x02, 0x7F, // block (result i32) (2)
        0x41, 0xE4, 0x00, // i32.const 100 (3)
        0x41, 0x1E, // i32.const 30 (2)
        0x6B, // i32.sub -> 70 (1)
        0x41, 0x07, // i32.const 7 (2)
        0x6D, // i32.div_s -> 10 (1)
        0x41, 0x01, // i32.const 1 (2)
        0x74, // i32.shl -> 20 (1)
        0x41, 0x01, // i32.const 1 (2)
        0x76, // i32.shr_u -> 10 (1)
        0x41, 0x03, // i32.const 3 (2)
        0x6F, // i32.rem_s -> 1 (1)
        0x41, 0x06, // i32.const 6 (2)
        0x72, // i32.or -> 7 (1)
        0x41, 0x02, // i32.const 2 (2)
        0x73, // i32.xor -> 5 (1)
        0x41, 0x00, // i32.const 0 (2)
        0x43, 0x00, 0x00, 0x80, 0xC0, // f32.const -4.0 (5)
        0x8B, // f32.abs -> 4.0 (1)
        0x38, 0x02, 0x00, // f32.store align=2 offset=0 (3)
        0x41, 0x00, // i32.const 0 (2)
        0x2A, 0x02, 0x00, // f32.load align=2 offset=0 (3)
        0x43, 0x00, 0x00, 0xC0, 0x40, // f32.const 6.0 (5)
        0x92, // f32.add -> 10.0 (1)
        0x43, 0x00, 0x00, 0x00, 0x40, // f32.const 2.0 (5)
        0x93, // f32.sub -> 8.0 (1)
        0x43, 0x00, 0x00, 0x00, 0x40, // f32.const 2.0 (5)
        0x95, // f32.div -> 4.0 (1)
        0xA8, // i32.trunc_f32_s -> 4 (1)
        0x6A, // i32.add -> 9 (1)
        0x0C, 0x00, // br 0 (2)
        0x00, // unreachable (skipped by br 0) (1)
        0x0B, // end block (1)
        0x0B, // end func (1)
    ];

    let mut vm: RustPilotWasmVm<256> = RustPilotWasmVm::new();
    vm.load_module(WASM_ALU).unwrap();

    let mut cmd = None;
    let out = vm.step(&ScriptReadSnapshot::default(), 500, &mut cmd);
    assert!(matches!(
        out,
        ScriptStepOutcome::Yielded {
            next_delay_ms: 9,
            ..
        }
    ));

    // 除零陷阱 -> Faulted
    const WASM_DIV0: &[u8] = &[
        0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00, 0x01, 0x05, 0x01, 0x60, 0x00, 0x01, 0x7F,
        0x03, 0x02, 0x01, 0x00, 0x07, 0x0A, 0x01, 0x06, b'u', b'p', b'd', b'a', b't', b'e', 0x00,
        0x00, 0x0A, 0x09, 0x01, 0x07, 0x00, 0x41, 0x0A, 0x41, 0x00, 0x6D, 0x0B,
    ];
    vm.load_module(WASM_DIV0).unwrap();
    assert_eq!(
        vm.step(&ScriptReadSnapshot::default(), 100, &mut cmd),
        ScriptStepOutcome::Faulted
    );
}
