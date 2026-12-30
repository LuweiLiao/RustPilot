#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 100% 纯 Rust 燃料受控安全脚本沙箱契约层（全仓零 C 代码、零 `unsafe`）。
//!
//! Phase 5 将在本层统一 `ScriptEngine` Trait 下挂载：
//! - 主引擎：`wasmi`（纯 Rust `no_std` WebAssembly 解释器，支持燃料计量与线性内存硬隔离）
//! - 轻量引擎：`piccolo`（纯 Rust 无栈协作式脚本 VM）

use rp_bus::{BatteryStatus, TimestampUs, VehicleState};
use rp_params::CoreParams;
use rp_vehicles::FlightMode;

/// 脚本沙箱资源配额配置（直接映射 `SCR_ENABLE` / `SCR_HEAP_SIZE` / `SCR_VM_I_COUNT`）
#[derive(Copy, Clone, Debug)]
pub struct ScriptSandboxConfig {
    pub enabled: bool,
    pub arena_bytes: usize,
    pub fuel_per_tick: u32,
    pub command_timeout_ms: u32,
}

impl From<&CoreParams> for ScriptSandboxConfig {
    fn from(p: &CoreParams) -> Self {
        Self {
            enabled: p.scr_enable,
            arena_bytes: p.scr_heap_size as usize,
            fuel_per_tick: p.scr_vm_i_count,
            command_timeout_ms: 500,
        }
    }
}

/// 脚本沙箱单步执行状态
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ScriptStepOutcome {
    /// 正常完成本轮调度，等待下一周期唤醒（毫秒）
    Yielded { next_delay_ms: u32, fuel_used: u32 },
    /// 单轮燃料配额耗尽（自动挂起，绝不阻塞飞控）
    FuelExhausted { fuel_used: u32 },
    /// 沙箱内部异常或 OOM（安全隔离并触发沙箱复位，绝不影响硬实时环）
    Faulted,
    /// 脚本已主动退出
    Halted,
}

/// 暴露给脚本的只读原子快照（严格只读，零锁读取）
#[derive(Copy, Clone, Debug, Default)]
pub struct ScriptReadSnapshot {
    pub now: TimestampUs,
    pub state: VehicleState,
    pub battery: BatteryStatus,
    pub armed: bool,
}

/// 脚本允许发出的受限控制请求（必须经由 `rp-flight-core` 安全仲裁器裁决）
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum ScriptCommand {
    SendStatusText { severity: u8, code: u16 },
    RequestModeSwitch(FlightMode),
    SetAuxServo { channel: u8, normalized: f32 },
}

/// 纯 Rust 脚本引擎统一后端契约（`wasmi` / `piccolo` / 静态 Rust 插件通用）
pub trait ScriptEngine {
    fn load_module(&mut self, bytecode: &[u8]) -> Result<(), ScriptStepOutcome>;
    fn step(
        &mut self,
        snapshot: &ScriptReadSnapshot,
        fuel_budget: u32,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> ScriptStepOutcome;
    fn reset_sandbox(&mut self);
}

/// 内置确定性安全空沙箱（用于禁用脚本或 Phase 1~4 回归验证）
#[derive(Copy, Clone, Debug, Default)]
pub struct NoopScriptEngine {
    loaded: bool,
}

impl ScriptEngine for NoopScriptEngine {
    fn load_module(&mut self, bytecode: &[u8]) -> Result<(), ScriptStepOutcome> {
        self.loaded = !bytecode.is_empty();
        Ok(())
    }

    fn step(
        &mut self,
        _snapshot: &ScriptReadSnapshot,
        _fuel_budget: u32,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> ScriptStepOutcome {
        *out_cmd = None;
        if self.loaded {
            ScriptStepOutcome::Yielded {
                next_delay_ms: 100,
                fuel_used: 1,
            }
        } else {
            ScriptStepOutcome::Halted
        }
    }

    fn reset_sandbox(&mut self) {
        self.loaded = false;
    }
}
