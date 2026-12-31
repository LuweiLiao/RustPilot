//! 内置标准 WebAssembly MVP 示例脚本二进制（零外部依赖，可直接烧录或加载至 `RustPilotWasmVm`）。
//!
//! 全部样本均严格符合 WebAssembly 1.0 二进制规范（`\0asm\x01\x00\x00\x00`），
//! 并附有逐字节对齐的 WAT 源码注释以便审计与回归验证。

/// 电池低压自动返航（RTL）守护脚本。
///
/// 对应 WAT 源码：
/// ```wat
/// (module
///   (type $t0 (func (result f32)))           ;; rp.get_batt_v
///   (type $t1 (func (param i32)))            ;; rp.request_mode
///   (type $t2 (func (param i32 i32)))        ;; rp.send_statustext
///   (type $t3 (func (result i32)))           ;; update
///
///   (import "rp" "get_batt_v"      (func $get_batt_v      (type $t0)))
///   (import "rp" "request_mode"    (func $request_mode    (type $t1)))
///   (import "rp" "send_statustext" (func $send_statustext (type $t2)))
///
///   (func (export "update") (type $t3)
///     (local $v f32)
///     call $get_batt_v
///     local.tee 0
///     f32.const 1.0
///     f32.gt
///     local.get 0
///     f32.const 21.0
///     f32.lt
///     i32.and
///     if
///       i32.const 6        ;; FlightMode::Rtl (ArduPilot Copter custom_mode = 6)
///       call $request_mode
///       i32.const 4        ;; MAV_SEVERITY_WARNING
///       i32.const 101      ;; Low-battery RTL status code
///       call $send_statustext
///     end
///     i32.const 100        ;; 100 ms 后再次调度
///   )
/// )
/// ```
#[rustfmt::skip]
pub const WASM_BATT_RTL_GUARD: &[u8] = &[
    // Magic "\0asm" + Version 1
    0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00,
    // Section 1: Type (18 bytes = 0x12)
    0x01, 0x12,
    0x04, // 4 types
    0x60, 0x00, 0x01, 0x7D, // type 0: () -> f32
    0x60, 0x01, 0x7F, 0x00, // type 1: (i32) -> ()
    0x60, 0x02, 0x7F, 0x7F, 0x00, // type 2: (i32, i32) -> ()
    0x60, 0x00, 0x01, 0x7F, // type 3: () -> i32
    // Section 2: Import (56 bytes = 0x38)
    0x02, 0x38,
    0x03, // 3 imports
    // func 0: "rp"."get_batt_v" : type 0
    0x02, b'r', b'p',
    0x0A, b'g', b'e', b't', b'_', b'b', b'a', b't', b't', b'_', b'v',
    0x00, 0x00,
    // func 1: "rp"."request_mode" : type 1
    0x02, b'r', b'p',
    0x0C, b'r', b'e', b'q', b'u', b'e', b's', b't', b'_', b'm', b'o', b'd', b'e',
    0x00, 0x01,
    // func 2: "rp"."send_statustext" : type 2
    0x02, b'r', b'p',
    0x0F, b's', b'e', b'n', b'd', b'_', b's', b't', b'a', b't', b'u', b's', b't', b'e', b'x', b't',
    0x00, 0x02,
    // Section 3: Function (2 bytes)
    0x03, 0x02,
    0x01, // 1 defined function (global func index 3)
    0x03, // type 3: () -> i32
    // Section 7: Export (10 bytes = 0x0A)
    0x07, 0x0A,
    0x01, // 1 export
    0x06, b'u', b'p', b'd', b'a', b't', b'e',
    0x00, 0x03, // func 3
    // Section 10: Code (42 bytes = 0x2A)
    0x0A, 0x2A,
    0x01, // 1 body
    0x28, // body size = 40 bytes
    0x01, 0x01, 0x7D, // 1 local group: 1x f32 (local 0)
    0x10, 0x00, // call 0 (rp.get_batt_v)
    0x22, 0x00, // local.tee 0
    0x43, 0x00, 0x00, 0x80, 0x3F, // f32.const 1.0
    0x5E, // f32.gt
    0x20, 0x00, // local.get 0
    0x43, 0x00, 0x00, 0xA8, 0x41, // f32.const 21.0
    0x5D, // f32.lt
    0x71, // i32.and
    0x04, 0x40, // if (void)
    0x41, 0x06, // i32.const 6 (RTL)
    0x10, 0x01, // call 1 (rp.request_mode)
    0x41, 0x04, // i32.const 4 (MAV_SEVERITY_WARNING)
    0x41, 0xE5, 0x00, // i32.const 101 (signed LEB128)
    0x10, 0x02, // call 2 (rp.send_statustext)
    0x0B, // end if
    0x41, 0xE4, 0x00, // i32.const 100 (signed LEB128)
    0x0B, // end func
];

/// 云台横滚增稳控制脚本。
///
/// 对应 WAT 源码：
/// ```wat
/// (module
///   (type $t0 (func (result f32)))           ;; rp.get_roll
///   (type $t1 (func (param i32 f32)))        ;; rp.set_aux_servo
///   (type $t2 (func (result i32)))           ;; update
///
///   (import "rp" "get_roll"      (func $get_roll      (type $t0)))
///   (import "rp" "set_aux_servo" (func $set_aux_servo (type $t1)))
///
///   (func (export "update") (type $t2)
///     i32.const 4            ;; AUX 通道 4
///     call $get_roll
///     f32.neg                ;; -roll
///     f32.const 0.5
///     f32.mul                ;; -roll * 0.5
///     f32.const -1.0
///     f32.max                ;; max(..., -1.0)
///     f32.const 1.0
///     f32.min                ;; clamp(..., -1.0, 1.0)
///     call $set_aux_servo
///     i32.const 50           ;; 50 ms (20 Hz) 后再次调度
///   )
/// )
/// ```
#[rustfmt::skip]
pub const WASM_GIMBAL_STABILIZE: &[u8] = &[
    // Magic "\0asm" + Version 1
    0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00,
    // Section 1: Type (14 bytes = 0x0E)
    0x01, 0x0E,
    0x03, // 3 types
    0x60, 0x00, 0x01, 0x7D, // type 0: () -> f32
    0x60, 0x02, 0x7F, 0x7D, 0x00, // type 1: (i32, f32) -> ()
    0x60, 0x00, 0x01, 0x7F, // type 2: () -> i32
    // Section 2: Import (34 bytes = 0x22)
    0x02, 0x22,
    0x02, // 2 imports
    // func 0: "rp"."get_roll" : type 0
    0x02, b'r', b'p',
    0x08, b'g', b'e', b't', b'_', b'r', b'o', b'l', b'l',
    0x00, 0x00,
    // func 1: "rp"."set_aux_servo" : type 1
    0x02, b'r', b'p',
    0x0D, b's', b'e', b't', b'_', b'a', b'u', b'x', b'_', b's', b'e', b'r', b'v', b'o',
    0x00, 0x01,
    // Section 3: Function (2 bytes)
    0x03, 0x02,
    0x01, // 1 defined function (global func index 2)
    0x02, // type 2: () -> i32
    // Section 7: Export (10 bytes = 0x0A)
    0x07, 0x0A,
    0x01,
    0x06, b'u', b'p', b'd', b'a', b't', b'e',
    0x00, 0x02, // func 2
    // Section 10: Code (31 bytes = 0x1F)
    0x0A, 0x1F,
    0x01, // 1 body
    0x1D, // body size = 29 bytes
    0x00, // 0 local declarations
    0x41, 0x04, // i32.const 4
    0x10, 0x00, // call 0 (rp.get_roll)
    0x8C, // f32.neg
    0x43, 0x00, 0x00, 0x00, 0x3F, // f32.const 0.5
    0x94, // f32.mul
    0x43, 0x00, 0x00, 0x80, 0xBF, // f32.const -1.0
    0x97, // f32.max
    0x43, 0x00, 0x00, 0x80, 0x3F, // f32.const 1.0
    0x96, // f32.min
    0x10, 0x01, // call 1 (rp.set_aux_servo)
    0x41, 0x32, // i32.const 50
    0x0B, // end func
];

/// 恶意死循环压力测试脚本（验证燃料计量确定性拦截永不阻塞飞控）。
///
/// 对应 WAT 源码：
/// ```wat
/// (module
///   (type $t0 (func (result i32)))
///   (func (export "update") (type $t0)
///     (loop
///       br 0
///     )
///     i32.const 0
///   )
/// )
/// ```
#[rustfmt::skip]
pub const WASM_INFINITE_LOOP: &[u8] = &[
    // Magic "\0asm" + Version 1
    0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00,
    // Section 1: Type (5 bytes)
    0x01, 0x05,
    0x01, 0x60, 0x00, 0x01, 0x7F, // type 0: () -> i32
    // Section 3: Function (2 bytes)
    0x03, 0x02,
    0x01, 0x00,
    // Section 7: Export (10 bytes = 0x0A)
    0x07, 0x0A,
    0x01,
    0x06, b'u', b'p', b'd', b'a', b't', b'e',
    0x00, 0x00,
    // Section 10: Code (11 bytes = 0x0B)
    0x0A, 0x0B,
    0x01, // 1 body
    0x09, // body size = 9 bytes
    0x00, // 0 local declarations
    0x03, 0x40, // loop (void)
    0x0C, 0x00, // br 0
    0x0B, // end loop
    0x41, 0x00, // i32.const 0
    0x0B, // end func
];
