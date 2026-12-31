//! 主机遥测导入与非法模块拒绝。

use rp_bus::TimestampUs;

use crate::{vm::RustPilotWasmVm, ScriptEngine, ScriptReadSnapshot, ScriptStepOutcome};

#[test]
fn host_telemetry_imports_and_invalid_module_rejection() {
    // 验证 rp.get_alt_m / rp.is_armed / rp.now_ms 导入正确读取快照
    // update() = is_armed() * (now_ms() + trunc(get_alt_m()))
    const WASM_TELEM: &[u8] = &[
        0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00,
        // Type section: type 0 = ()->f32, type 1 = ()->i32 (size = 1 + 4 + 4 = 9)
        0x01, 0x09, 0x02, 0x60, 0x00, 0x01, 0x7D, 0x60, 0x00, 0x01, 0x7F,
        // Import section:
        //   0: "rp"."get_alt_m" : type 0 -> 3 + 10 + 2 = 15
        //   1: "rp"."is_armed"  : type 1 -> 3 + 9 + 2 = 14
        //   2: "rp"."now_ms"    : type 1 -> 3 + 7 + 2 = 12
        //   total = 1 + 15 + 14 + 12 = 42 = 0x2A
        0x02, 0x2A, 0x03, 0x02, b'r', b'p', 0x09, b'g', b'e', b't', b'_', b'a', b'l', b't', b'_',
        b'm', 0x00, 0x00, 0x02, b'r', b'p', 0x08, b'i', b's', b'_', b'a', b'r', b'm', b'e', b'd',
        0x00, 0x01, 0x02, b'r', b'p', 0x06, b'n', b'o', b'w', b'_', b'm', b's', 0x00,
        0x01, // Function section: func 3 -> type 1
        0x03, 0x02, 0x01, 0x01, // Export section: "update" -> func 3
        0x07, 0x0A, 0x01, 0x06, b'u', b'p', b'd', b'a', b't', b'e', 0x00, 0x03,
        // Code section: body = 0x00 + call 1 + call 2 + call 0 + trunc + add + mul + end = 11 bytes
        0x0A, 0x0D, 0x01, 0x0B, 0x00, 0x10, 0x01, // is_armed()
        0x10, 0x02, // now_ms()
        0x10, 0x00, // get_alt_m()
        0xA8, // i32.trunc_f32_s
        0x6A, // i32.add
        0x6C, // i32.mul
        0x0B, // end
    ];

    let mut vm: RustPilotWasmVm<256> = RustPilotWasmVm::new();
    vm.load_module(WASM_TELEM).unwrap();

    let mut snap = ScriptReadSnapshot {
        now: TimestampUs(1_234_000), // 1234 ms
        armed: true,
        ..Default::default()
    };
    // NED z = -50.0 m => 高度 = +50.0 m
    snap.state.pos_ned.raw = [0.0, 0.0, -50.0];

    let mut cmd = None;
    let out = vm.step(&snap, 500, &mut cmd);
    assert!(matches!(
        out,
        ScriptStepOutcome::Yielded {
            next_delay_ms: 1284,
            ..
        }
    ));

    // 非法魔数应被 load_module 确定性拒绝
    assert_eq!(vm.load_module(b"not-wasm"), Err(ScriptStepOutcome::Faulted));
    assert!(!vm.is_loaded());
}
