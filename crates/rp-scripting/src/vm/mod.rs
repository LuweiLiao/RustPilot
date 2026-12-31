//! 100% 纯 Rust、零堆分配（`#![no_std]`、`#![forbid(unsafe_code)]`）WebAssembly MVP 解释器。
//!
//! 专为飞控硬实时任务与嵌入式静态内存沙箱设计：
//! - 零动态分配：所有操作数栈、调用栈、控制块栈、局部变量、全局变量、线性内存与指令缓存全部静态内联分配
//! - 严格边界保护：所有线性内存读写均以 64 位无溢出地址检查对齐 `MEM_BYTES`，越界即刻 `Faulted`
//! - 确定性燃料计量：每条 Wasm 指令扣除 1 燃料，燃料归零立即返回 `ScriptStepOutcome::FuelExhausted`
//! - 内置 `"rp"` 飞控主机导入表：只读传感器/电池/姿态快照 + 受限控制指令输出

mod block_scan;
mod commands;
mod engine;
mod exec;
mod float;
mod host;
mod host_import;
mod memory;
mod module;
mod ops_control;
mod ops_numeric;
mod ops_variable;
mod reader;
mod stack;
mod types;

#[cfg(test)]
mod tests;

use core::fmt;

use crate::ScriptCommand;

use host_import::HostImport;
use types::{BlockFrame, CallFrame, FuncDesc, FuncType};

/// 操作数栈静态容量（64 个 32-bit 槽）
pub const MAX_VALUE_STACK: usize = 64;
/// 最大函数调用深度
pub const MAX_CALL_DEPTH: usize = 8;
/// 最大嵌套结构化控制块深度
pub const MAX_BLOCK_DEPTH: usize = 16;
/// 静态局部变量总槽数（跨调用帧共享切片）
pub const MAX_LOCALS: usize = 32;
/// 静态全局变量上限
pub const MAX_GLOBALS: usize = 16;
/// 模块类型签名表上限
pub const MAX_TYPES: usize = 16;
/// 模块自定义函数表上限
pub const MAX_FUNCS: usize = 16;
/// 主机导入函数表上限
pub const MAX_IMPORTS: usize = 16;
/// 单函数参数上限
pub const MAX_FUNC_PARAMS: usize = 8;
/// 静态指令缓存容量（仅存放 Section 10 函数体字节码）
pub const MAX_CODE_BYTES: usize = 4096;
/// 单步内最多记录的脚本命令数
pub const MAX_STEP_COMMANDS: usize = 8;

/// 纯 Rust 零堆分配 `no_std` WebAssembly MVP 解释器
pub struct RustPilotWasmVm<const MEM_BYTES: usize = 4096> {
    // --- 运行时静态寄存器与栈 ---
    val_stack: [u32; MAX_VALUE_STACK],
    call_stack: [CallFrame; MAX_CALL_DEPTH],
    block_stack: [BlockFrame; MAX_BLOCK_DEPTH],
    locals: [u32; MAX_LOCALS],
    globals: [u32; MAX_GLOBALS],
    global_inits: [u32; MAX_GLOBALS],
    global_mut: [bool; MAX_GLOBALS],
    global_count: usize,

    // --- 线性内存沙箱 ---
    linear_mem: [u8; MEM_BYTES],
    active_mem_bytes: usize,

    // --- 模块元数据与指令缓存 ---
    types: [FuncType; MAX_TYPES],
    type_count: usize,
    imports: [HostImport; MAX_IMPORTS],
    import_count: usize,
    funcs: [FuncDesc; MAX_FUNCS],
    func_count: usize,
    code_buf: [u8; MAX_CODE_BYTES],
    code_len: usize,
    entry_defined_idx: Option<usize>,

    // --- 沙箱状态与遥测统计 ---
    loaded: bool,
    faulted: bool,
    last_fuel_used: u32,
    step_count: u32,
    fault_count: u32,
    step_cmds: [Option<ScriptCommand>; MAX_STEP_COMMANDS],
    step_cmd_count: usize,
    last_statustext: Option<(u8, u16)>,
}

impl<const MEM_BYTES: usize> fmt::Debug for RustPilotWasmVm<MEM_BYTES> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RustPilotWasmVm")
            .field("mem_capacity", &MEM_BYTES)
            .field("active_mem_bytes", &self.active_mem_bytes)
            .field("loaded", &self.loaded)
            .field("faulted", &self.faulted)
            .field("import_count", &self.import_count)
            .field("func_count", &self.func_count)
            .field("code_len", &self.code_len)
            .field("last_fuel_used", &self.last_fuel_used)
            .field("step_count", &self.step_count)
            .field("fault_count", &self.fault_count)
            .finish()
    }
}

impl<const MEM_BYTES: usize> Default for RustPilotWasmVm<MEM_BYTES> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MEM_BYTES: usize> RustPilotWasmVm<MEM_BYTES> {
    /// 编译期常量构造（可直接置于嵌入式静态 `Mutex` 中，零启动栈拷贝）
    pub const fn new() -> Self {
        Self {
            val_stack: [0; MAX_VALUE_STACK],
            call_stack: [CallFrame::empty(); MAX_CALL_DEPTH],
            block_stack: [BlockFrame::empty(); MAX_BLOCK_DEPTH],
            locals: [0; MAX_LOCALS],
            globals: [0; MAX_GLOBALS],
            global_inits: [0; MAX_GLOBALS],
            global_mut: [false; MAX_GLOBALS],
            global_count: 0,
            linear_mem: [0; MEM_BYTES],
            active_mem_bytes: 0,
            types: [FuncType::empty(); MAX_TYPES],
            type_count: 0,
            imports: [HostImport::None; MAX_IMPORTS],
            import_count: 0,
            funcs: [FuncDesc::empty(); MAX_FUNCS],
            func_count: 0,
            code_buf: [0; MAX_CODE_BYTES],
            code_len: 0,
            entry_defined_idx: None,
            loaded: false,
            faulted: false,
            last_fuel_used: 0,
            step_count: 0,
            fault_count: 0,
            step_cmds: [None; MAX_STEP_COMMANDS],
            step_cmd_count: 0,
            last_statustext: None,
        }
    }

    /// 返回上一轮 `step` 消耗的指令燃料数
    #[inline]
    pub const fn last_fuel_used(&self) -> u32 {
        self.last_fuel_used
    }

    /// 返回成功执行完成的累计步数
    #[inline]
    pub const fn step_count(&self) -> u32 {
        self.step_count
    }

    /// 返回累计触发沙箱故障隔离的次数
    #[inline]
    pub const fn fault_count(&self) -> u32 {
        self.fault_count
    }

    /// 当前是否已加载合法的 Wasm 模块
    #[inline]
    pub const fn is_loaded(&self) -> bool {
        self.loaded
    }

    /// 当前沙箱是否处于故障隔离态（需 `reset_sandbox` 或重新 `load_module` 恢复）
    #[inline]
    pub const fn is_faulted(&self) -> bool {
        self.faulted
    }

    /// 返回上一轮 `step` 中记录的最后一条 `rp.send_statustext(sev, code)`
    #[inline]
    pub const fn last_statustext(&self) -> Option<(u8, u16)> {
        self.last_statustext
    }

    /// 返回上一轮 `step` 中脚本发出的全部受限控制请求（按调用顺序）
    #[inline]
    pub fn last_commands(&self) -> &[Option<ScriptCommand>] {
        &self.step_cmds[..self.step_cmd_count]
    }

    /// 只读访问沙箱有效线性内存切片（用于测试与诊断）
    #[inline]
    pub fn memory(&self) -> &[u8] {
        &self.linear_mem[..self.active_mem_bytes]
    }
}
