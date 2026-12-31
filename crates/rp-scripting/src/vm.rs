//! 100% 纯 Rust、零堆分配（`#![no_std]`、`#![forbid(unsafe_code)]`）WebAssembly MVP 解释器。
//!
//! 专为飞控硬实时任务与嵌入式静态内存沙箱设计：
//! - 零动态分配：所有操作数栈、调用栈、控制块栈、局部变量、全局变量、线性内存与指令缓存全部静态内联分配
//! - 严格边界保护：所有线性内存读写均以 64 位无溢出地址检查对齐 `MEM_BYTES`，越界即刻 `Faulted`
//! - 确定性燃料计量：每条 Wasm 指令扣除 1 燃料，燃料归零立即返回 `ScriptStepOutcome::FuelExhausted`
//! - 内置 `"rp"` 飞控主机导入表：只读传感器/电池/姿态快照 + 受限控制指令输出

use core::fmt;

use rp_vehicles::FlightMode;

use crate::{ScriptCommand, ScriptEngine, ScriptReadSnapshot, ScriptStepOutcome};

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

const WASM_MAGIC_VERSION: [u8; 8] = [0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00];

/// Wasm MVP 值类型（当前飞控沙箱支持 `i32` / `f32`）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
enum ValType {
    I32 = 0x7F,
    F32 = 0x7D,
}

impl ValType {
    const fn from_byte(b: u8) -> Option<Self> {
        match b {
            0x7F => Some(Self::I32),
            0x7D => Some(Self::F32),
            _ => None,
        }
    }
}

/// 解析后的函数签名描述符
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct FuncType {
    param_count: u8,
    result_count: u8,
    params: [ValType; MAX_FUNC_PARAMS],
    result: Option<ValType>,
}

impl FuncType {
    const fn empty() -> Self {
        Self {
            param_count: 0,
            result_count: 0,
            params: [ValType::I32; MAX_FUNC_PARAMS],
            result: None,
        }
    }

    fn matches(&self, expected_params: &[ValType], expected_result: Option<ValType>) -> bool {
        if self.param_count as usize != expected_params.len() {
            return false;
        }
        let expected_rc = if expected_result.is_some() { 1 } else { 0 };
        if self.result_count != expected_rc || self.result != expected_result {
            return false;
        }
        let mut i = 0;
        while i < expected_params.len() {
            if self.params[i] != expected_params[i] {
                return false;
            }
            i += 1;
        }
        true
    }
}

/// 解析后的模块内部函数描述符
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct FuncDesc {
    type_idx: u8,
    extra_locals: u8,
    body_offset: u16,
    body_len: u16,
}

impl FuncDesc {
    const fn empty() -> Self {
        Self {
            type_idx: 0,
            extra_locals: 0,
            body_offset: 0,
            body_len: 0,
        }
    }
}

/// 内置 `"rp"` 飞控主机导入函数标识
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum HostImport {
    None,
    GetRoll,
    GetPitch,
    GetYaw,
    GetAltM,
    GetBattV,
    GetAttQw,
    GetAttQx,
    GetAttQy,
    GetAttQz,
    GetPosN,
    GetPosE,
    GetPosD,
    GetVelN,
    GetVelE,
    GetVelD,
    GetAirspeed,
    GetWindN,
    GetWindE,
    GetRangefinder,
    GetAdsbThreat,
    IsArmed,
    NowMs,
    SetAuxServo,
    SendStatusText,
    RequestMode,
    SetNavTarget,
    SetAttitudeQuat,
    SetGimbalQuat,
    CameraTrigger,
}

impl HostImport {
    fn resolve(module: &str, name: &str, ty: &FuncType) -> Option<Self> {
        if module != "rp" {
            return None;
        }
        let (kind, params, result): (Self, &[ValType], Option<ValType>) = match name {
            "get_roll" => (Self::GetRoll, &[], Some(ValType::F32)),
            "get_pitch" => (Self::GetPitch, &[], Some(ValType::F32)),
            "get_yaw" => (Self::GetYaw, &[], Some(ValType::F32)),
            "get_alt_m" => (Self::GetAltM, &[], Some(ValType::F32)),
            "get_batt_v" => (Self::GetBattV, &[], Some(ValType::F32)),
            "get_att_qw" => (Self::GetAttQw, &[], Some(ValType::F32)),
            "get_att_qx" => (Self::GetAttQx, &[], Some(ValType::F32)),
            "get_att_qy" => (Self::GetAttQy, &[], Some(ValType::F32)),
            "get_att_qz" => (Self::GetAttQz, &[], Some(ValType::F32)),
            "get_pos_n" => (Self::GetPosN, &[], Some(ValType::F32)),
            "get_pos_e" => (Self::GetPosE, &[], Some(ValType::F32)),
            "get_pos_d" => (Self::GetPosD, &[], Some(ValType::F32)),
            "get_vel_n" => (Self::GetVelN, &[], Some(ValType::F32)),
            "get_vel_e" => (Self::GetVelE, &[], Some(ValType::F32)),
            "get_vel_d" => (Self::GetVelD, &[], Some(ValType::F32)),
            "get_airspeed" => (Self::GetAirspeed, &[], Some(ValType::F32)),
            "get_wind_n" => (Self::GetWindN, &[], Some(ValType::F32)),
            "get_wind_e" => (Self::GetWindE, &[], Some(ValType::F32)),
            "get_rangefinder" => (Self::GetRangefinder, &[], Some(ValType::F32)),
            "get_adsb_threat" => (Self::GetAdsbThreat, &[], Some(ValType::I32)),
            "is_armed" => (Self::IsArmed, &[], Some(ValType::I32)),
            "now_ms" => (Self::NowMs, &[], Some(ValType::I32)),
            "set_aux_servo" => (Self::SetAuxServo, &[ValType::I32, ValType::F32], None),
            "send_statustext" => (Self::SendStatusText, &[ValType::I32, ValType::I32], None),
            "request_mode" => (Self::RequestMode, &[ValType::I32], None),
            "set_nav_target" => (
                Self::SetNavTarget,
                &[ValType::F32, ValType::F32, ValType::F32],
                None,
            ),
            "set_attitude_quat" => (
                Self::SetAttitudeQuat,
                &[
                    ValType::F32,
                    ValType::F32,
                    ValType::F32,
                    ValType::F32,
                    ValType::F32,
                ],
                None,
            ),
            "set_gimbal_quat" => (
                Self::SetGimbalQuat,
                &[ValType::F32, ValType::F32, ValType::F32, ValType::F32],
                None,
            ),
            "camera_trigger" => (Self::CameraTrigger, &[], None),
            _ => return None,
        };
        if ty.matches(params, result) {
            Some(kind)
        } else {
            None
        }
    }
}

/// 函数调用帧
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct CallFrame {
    /// 对应 `self.funcs` 内的已定义函数索引
    defined_func_idx: u8,
    /// 返回后继续执行的字节码位置（`self.code_buf` 偏移）
    return_pc: u16,
    /// 当前帧局部变量在 `self.locals` 中的起始偏移
    local_base: u8,
    /// 当前帧局部变量总数（含形参）
    local_count: u8,
    /// 当前帧控制块在 `self.block_stack` 中的起始深度
    block_base: u8,
    /// 当前帧调用前的值栈基址
    stack_base: u8,
    /// 返回值个数（0 或 1）
    result_arity: u8,
}

impl CallFrame {
    const fn empty() -> Self {
        Self {
            defined_func_idx: 0,
            return_pc: 0,
            local_base: 0,
            local_count: 0,
            block_base: 0,
            stack_base: 0,
            result_arity: 0,
        }
    }
}

/// 结构化控制块类型
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum BlockKind {
    Func,
    Block,
    Loop,
    If,
}

/// 结构化控制块帧
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct BlockFrame {
    kind: BlockKind,
    /// `loop` 跳转目标或块体首字节位置
    start_pc: u16,
    /// 匹配 `end (0x0B)` 字节位置
    end_pc: u16,
    /// 匹配 `else (0x05)` 字节位置（无 else 时为 `u16::MAX`）
    else_pc: u16,
    /// 进入块时的值栈深度
    stack_height: u8,
    /// 块结果个数（0 或 1）
    arity: u8,
}

impl BlockFrame {
    const NO_ELSE: u16 = u16::MAX;

    const fn empty() -> Self {
        Self {
            kind: BlockKind::Block,
            start_pc: 0,
            end_pc: 0,
            else_pc: Self::NO_ELSE,
            stack_height: 0,
            arity: 0,
        }
    }
}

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

    fn clear_module_state(&mut self) {
        self.val_stack.fill(0);
        self.locals.fill(0);
        self.globals.fill(0);
        self.global_inits.fill(0);
        self.global_mut.fill(false);
        self.global_count = 0;
        self.linear_mem.fill(0);
        self.active_mem_bytes = 0;
        self.type_count = 0;
        self.import_count = 0;
        self.func_count = 0;
        self.code_len = 0;
        self.entry_defined_idx = None;
        self.loaded = false;
        self.faulted = false;
        self.step_cmds.fill(None);
        self.step_cmd_count = 0;
        self.last_statustext = None;
    }

    fn record_command(&mut self, cmd: ScriptCommand, out_cmd: &mut Option<ScriptCommand>) {
        if let ScriptCommand::SendStatusText { severity, code } = cmd {
            self.last_statustext = Some((severity, code));
        }
        if self.step_cmd_count < MAX_STEP_COMMANDS {
            self.step_cmds[self.step_cmd_count] = Some(cmd);
            self.step_cmd_count += 1;
        }
        // 单输出槽优先级：模式切换 (安全动作) > 舵机控制 > 状态文本，避免日志覆盖 RTL 切换
        let should_replace = match (*out_cmd, cmd) {
            (None, _) => true,
            (Some(prev), next) => command_priority(next) >= command_priority(prev),
        };
        if should_replace {
            *out_cmd = Some(cmd);
        }
    }

    fn parse_module(&mut self, bytecode: &[u8]) -> Result<(), ()> {
        self.clear_module_state();
        if bytecode.len() < 8 || bytecode[..8] != WASM_MAGIC_VERSION {
            return Err(());
        }

        let mut reader = ByteReader::new(&bytecode[8..]);
        let mut export_update: Option<u32> = None;
        let mut export_step: Option<u32> = None;
        let mut code_bodies_seen: usize = 0;

        while !reader.is_eof() {
            let section_id = reader.read_u8()?;
            let section_size = reader.read_u32_leb128()? as usize;
            let payload = reader.read_slice(section_size)?;
            let mut sec = ByteReader::new(payload);

            match section_id {
                0 => {
                    // Custom section: 安全跳过
                }
                1 => {
                    // Type section
                    let count = sec.read_u32_leb128()? as usize;
                    if count > MAX_TYPES {
                        return Err(());
                    }
                    for i in 0..count {
                        let form = sec.read_u8()?;
                        if form != 0x60 {
                            return Err(());
                        }
                        let mut ft = FuncType::empty();
                        let pcount = sec.read_u32_leb128()? as usize;
                        if pcount > MAX_FUNC_PARAMS {
                            return Err(());
                        }
                        ft.param_count = pcount as u8;
                        for p in 0..pcount {
                            ft.params[p] = ValType::from_byte(sec.read_u8()?).ok_or(())?;
                        }
                        let rcount = sec.read_u32_leb128()? as usize;
                        if rcount > 1 {
                            return Err(());
                        }
                        ft.result_count = rcount as u8;
                        if rcount == 1 {
                            ft.result = Some(ValType::from_byte(sec.read_u8()?).ok_or(())?);
                        }
                        self.types[i] = ft;
                    }
                    self.type_count = count;
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                2 => {
                    // Import section
                    let count = sec.read_u32_leb128()? as usize;
                    if count > MAX_IMPORTS {
                        return Err(());
                    }
                    for _ in 0..count {
                        let module_name = sec.read_str()?;
                        let field_name = sec.read_str()?;
                        let kind = sec.read_u8()?;
                        if kind != 0x00 {
                            // 仅允许导入受控飞控主机函数
                            return Err(());
                        }
                        let type_idx = sec.read_u32_leb128()? as usize;
                        if type_idx >= self.type_count {
                            return Err(());
                        }
                        let host =
                            HostImport::resolve(module_name, field_name, &self.types[type_idx])
                                .ok_or(())?;
                        if self.import_count >= MAX_IMPORTS {
                            return Err(());
                        }
                        self.imports[self.import_count] = host;
                        self.import_count += 1;
                    }
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                3 => {
                    // Function section
                    let count = sec.read_u32_leb128()? as usize;
                    if count > MAX_FUNCS {
                        return Err(());
                    }
                    for i in 0..count {
                        let type_idx = sec.read_u32_leb128()? as usize;
                        if type_idx >= self.type_count {
                            return Err(());
                        }
                        self.funcs[i] = FuncDesc {
                            type_idx: type_idx as u8,
                            extra_locals: 0,
                            body_offset: 0,
                            body_len: 0,
                        };
                    }
                    self.func_count = count;
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                4 | 8 | 9 => {
                    // Table / Start / Element: MVP 最小沙箱忽略非空表定义以外的空段
                }
                5 => {
                    // Memory section
                    let count = sec.read_u32_leb128()? as usize;
                    if count > 1 {
                        return Err(());
                    }
                    if count == 1 {
                        let flags = sec.read_u8()?;
                        let min_pages = sec.read_u32_leb128()?;
                        match flags {
                            0x00 => {}
                            0x01 => {
                                let max_pages = sec.read_u32_leb128()?;
                                if max_pages < min_pages {
                                    return Err(());
                                }
                            }
                            _ => return Err(()),
                        }
                        self.active_mem_bytes = if min_pages == 0 {
                            0
                        } else {
                            (min_pages as usize).saturating_mul(65_536).min(MEM_BYTES)
                        };
                    }
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                6 => {
                    // Global section
                    let count = sec.read_u32_leb128()? as usize;
                    if count > MAX_GLOBALS {
                        return Err(());
                    }
                    for i in 0..count {
                        let vtype = ValType::from_byte(sec.read_u8()?).ok_or(())?;
                        let mutability = sec.read_u8()?;
                        if mutability > 1 {
                            return Err(());
                        }
                        let init_op = sec.read_u8()?;
                        let init_bits = match (vtype, init_op) {
                            (ValType::I32, 0x41) => sec.read_i32_leb128()? as u32,
                            (ValType::F32, 0x43) => {
                                let bytes = sec.read_slice(4)?;
                                u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
                            }
                            _ => return Err(()),
                        };
                        if sec.read_u8()? != 0x0B {
                            return Err(());
                        }
                        self.global_inits[i] = init_bits;
                        self.globals[i] = init_bits;
                        self.global_mut[i] = mutability == 1;
                    }
                    self.global_count = count;
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                7 => {
                    // Export section
                    let count = sec.read_u32_leb128()? as usize;
                    for _ in 0..count {
                        let name = sec.read_str()?;
                        let kind = sec.read_u8()?;
                        let index = sec.read_u32_leb128()?;
                        if kind == 0x00 {
                            if name == "update" {
                                export_update = Some(index);
                            } else if name == "step" {
                                export_step = Some(index);
                            }
                        }
                    }
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                10 => {
                    // Code section
                    let count = sec.read_u32_leb128()? as usize;
                    if count != self.func_count {
                        return Err(());
                    }
                    for i in 0..count {
                        let body_size = sec.read_u32_leb128()? as usize;
                        let body_slice = sec.read_slice(body_size)?;
                        let mut br = ByteReader::new(body_slice);

                        let local_groups = br.read_u32_leb128()? as usize;
                        let mut extra_locals: usize = 0;
                        for _ in 0..local_groups {
                            let n = br.read_u32_leb128()? as usize;
                            let _ty = ValType::from_byte(br.read_u8()?).ok_or(())?;
                            extra_locals = extra_locals.checked_add(n).ok_or(())?;
                        }

                        let ft = self.types[self.funcs[i].type_idx as usize];
                        let total_locals = (ft.param_count as usize)
                            .checked_add(extra_locals)
                            .ok_or(())?;
                        if total_locals > MAX_LOCALS {
                            return Err(());
                        }

                        let instrs = br.remaining();
                        if instrs.is_empty() || instrs[instrs.len() - 1] != 0x0B {
                            return Err(());
                        }
                        if self.code_len + instrs.len() > MAX_CODE_BYTES {
                            return Err(());
                        }
                        let offset = self.code_len;
                        self.code_buf[offset..offset + instrs.len()].copy_from_slice(instrs);
                        self.code_len += instrs.len();

                        self.funcs[i].extra_locals = extra_locals as u8;
                        self.funcs[i].body_offset = offset as u16;
                        self.funcs[i].body_len = instrs.len() as u16;
                    }
                    code_bodies_seen = count;
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                11 => {
                    // Data section (支持 MVP 主动数据段初始化线性内存)
                    let count = sec.read_u32_leb128()? as usize;
                    for _ in 0..count {
                        let mem_idx = sec.read_u32_leb128()?;
                        if mem_idx != 0 {
                            return Err(());
                        }
                        if sec.read_u8()? != 0x41 {
                            return Err(());
                        }
                        let offset_i32 = sec.read_i32_leb128()?;
                        if offset_i32 < 0 || sec.read_u8()? != 0x0B {
                            return Err(());
                        }
                        let data_len = sec.read_u32_leb128()? as usize;
                        let data = sec.read_slice(data_len)?;
                        let start = offset_i32 as usize;
                        let end = start.checked_add(data_len).ok_or(())?;
                        if end > self.active_mem_bytes {
                            return Err(());
                        }
                        self.linear_mem[start..end].copy_from_slice(data);
                    }
                    if !sec.is_eof() {
                        return Err(());
                    }
                }
                _ => return Err(()),
            }
        }

        if code_bodies_seen != self.func_count {
            return Err(());
        }

        // 查找入口导出函数 "update"（回退 "step"），签名必须为 () -> i32
        let entry_global = export_update.or(export_step).ok_or(())? as usize;
        if entry_global < self.import_count {
            return Err(());
        }
        let defined_idx = entry_global - self.import_count;
        if defined_idx >= self.func_count {
            return Err(());
        }
        let entry_type = self.types[self.funcs[defined_idx].type_idx as usize];
        if !entry_type.matches(&[], Some(ValType::I32)) {
            return Err(());
        }

        self.entry_defined_idx = Some(defined_idx);
        self.loaded = true;
        Ok(())
    }

    fn execute_entry(
        &mut self,
        snapshot: &ScriptReadSnapshot,
        fuel_budget: u32,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> ScriptStepOutcome {
        let entry_idx = match self.entry_defined_idx {
            Some(i) => i,
            None => return ScriptStepOutcome::Halted,
        };

        let mut val_sp: usize = 0;
        let mut call_sp: usize;
        let mut block_sp: usize;

        // 压入入口函数调用帧与隐式函数块帧
        let entry_desc = self.funcs[entry_idx];
        let entry_type = self.types[entry_desc.type_idx as usize];
        let entry_locals = entry_desc.extra_locals as usize;
        if entry_locals > MAX_LOCALS {
            return self.mark_fault(0, out_cmd);
        }
        self.locals[..entry_locals].fill(0);
        let mut local_sp: usize = entry_locals;

        self.call_stack[0] = CallFrame {
            defined_func_idx: entry_idx as u8,
            return_pc: 0,
            local_base: 0,
            local_count: entry_locals as u8,
            block_base: 0,
            stack_base: 0,
            result_arity: entry_type.result_count,
        };
        call_sp = 1;

        let mut pc = entry_desc.body_offset as usize;
        let mut func_end = pc + entry_desc.body_len as usize;

        self.block_stack[0] = BlockFrame {
            kind: BlockKind::Func,
            start_pc: pc as u16,
            end_pc: (func_end - 1) as u16,
            else_pc: BlockFrame::NO_ELSE,
            stack_height: 0,
            arity: entry_type.result_count,
        };
        block_sp = 1;

        let mut fuel_remaining = fuel_budget;
        let mut fuel_used: u32 = 0;

        loop {
            if fuel_remaining == 0 {
                self.last_fuel_used = fuel_used;
                return ScriptStepOutcome::FuelExhausted { fuel_used };
            }
            if pc >= func_end {
                return self.mark_fault(fuel_used, out_cmd);
            }

            let op = self.code_buf[pc];
            pc += 1;
            fuel_remaining -= 1;
            fuel_used += 1;

            match op {
                // --- 控制流指令 ---
                0x00 => {
                    // unreachable
                    return self.mark_fault(fuel_used, out_cmd);
                }
                0x01 => {
                    // nop
                }
                0x02 => {
                    // block bt
                    if pc >= func_end || block_sp >= MAX_BLOCK_DEPTH {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let arity = match block_type_arity(self.code_buf[pc]) {
                        Some(a) => a,
                        None => return self.mark_fault(fuel_used, out_cmd),
                    };
                    pc += 1;
                    let (else_pc, end_pc) = match scan_block_bounds(&self.code_buf, pc, func_end) {
                        Ok(b) => b,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    if else_pc != BlockFrame::NO_ELSE {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    self.block_stack[block_sp] = BlockFrame {
                        kind: BlockKind::Block,
                        start_pc: pc as u16,
                        end_pc,
                        else_pc: BlockFrame::NO_ELSE,
                        stack_height: val_sp as u8,
                        arity,
                    };
                    block_sp += 1;
                }
                0x03 => {
                    // loop bt
                    if pc >= func_end || block_sp >= MAX_BLOCK_DEPTH {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let arity = match block_type_arity(self.code_buf[pc]) {
                        Some(a) => a,
                        None => return self.mark_fault(fuel_used, out_cmd),
                    };
                    pc += 1;
                    let (else_pc, end_pc) = match scan_block_bounds(&self.code_buf, pc, func_end) {
                        Ok(b) => b,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    if else_pc != BlockFrame::NO_ELSE {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    self.block_stack[block_sp] = BlockFrame {
                        kind: BlockKind::Loop,
                        start_pc: pc as u16,
                        end_pc,
                        else_pc: BlockFrame::NO_ELSE,
                        stack_height: val_sp as u8,
                        arity,
                    };
                    block_sp += 1;
                }
                0x04 => {
                    // if bt
                    if pc >= func_end || val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let arity = match block_type_arity(self.code_buf[pc]) {
                        Some(a) => a,
                        None => return self.mark_fault(fuel_used, out_cmd),
                    };
                    pc += 1;
                    val_sp -= 1;
                    let cond = self.val_stack[val_sp];
                    let (else_pc, end_pc) = match scan_block_bounds(&self.code_buf, pc, func_end) {
                        Ok(b) => b,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    if cond != 0 {
                        if block_sp >= MAX_BLOCK_DEPTH {
                            return self.mark_fault(fuel_used, out_cmd);
                        }
                        self.block_stack[block_sp] = BlockFrame {
                            kind: BlockKind::If,
                            start_pc: pc as u16,
                            end_pc,
                            else_pc,
                            stack_height: val_sp as u8,
                            arity,
                        };
                        block_sp += 1;
                    } else if else_pc != BlockFrame::NO_ELSE {
                        if block_sp >= MAX_BLOCK_DEPTH {
                            return self.mark_fault(fuel_used, out_cmd);
                        }
                        let else_body = (else_pc as usize) + 1;
                        self.block_stack[block_sp] = BlockFrame {
                            kind: BlockKind::If,
                            start_pc: else_body as u16,
                            end_pc,
                            else_pc: BlockFrame::NO_ELSE,
                            stack_height: val_sp as u8,
                            arity,
                        };
                        block_sp += 1;
                        pc = else_body;
                    } else {
                        if arity != 0 {
                            return self.mark_fault(fuel_used, out_cmd);
                        }
                        pc = (end_pc as usize) + 1;
                    }
                }
                0x05 => {
                    // else: 从 if 的 then 分支末尾跳过 else 分支到 matching end 之后
                    let cf = self.call_stack[call_sp - 1];
                    if block_sp <= cf.block_base as usize {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let blk = self.block_stack[block_sp - 1];
                    if blk.kind != BlockKind::If {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    block_sp -= 1;
                    if unwind_stack(
                        &mut self.val_stack,
                        &mut val_sp,
                        blk.stack_height as usize,
                        blk.arity as usize,
                    )
                    .is_err()
                    {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    pc = (blk.end_pc as usize) + 1;
                }
                0x0B => {
                    // end
                    let cf = self.call_stack[call_sp - 1];
                    if block_sp <= cf.block_base as usize {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let blk = self.block_stack[block_sp - 1];
                    block_sp -= 1;
                    if unwind_stack(
                        &mut self.val_stack,
                        &mut val_sp,
                        blk.stack_height as usize,
                        blk.arity as usize,
                    )
                    .is_err()
                    {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    if blk.kind == BlockKind::Func {
                        call_sp -= 1;
                        local_sp = cf.local_base as usize;
                        block_sp = cf.block_base as usize;
                        if call_sp == 0 {
                            return self.finish_entry(val_sp, fuel_used, out_cmd);
                        }
                        pc = cf.return_pc as usize;
                        let caller =
                            self.funcs[self.call_stack[call_sp - 1].defined_func_idx as usize];
                        func_end = (caller.body_offset as usize) + (caller.body_len as usize);
                    }
                }
                0x0C | 0x0D => {
                    // br / br_if
                    let depth = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(d) => d as usize,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    let take_branch = if op == 0x0D {
                        if val_sp == 0 {
                            return self.mark_fault(fuel_used, out_cmd);
                        }
                        val_sp -= 1;
                        self.val_stack[val_sp] != 0
                    } else {
                        true
                    };
                    if take_branch {
                        let cf = self.call_stack[call_sp - 1];
                        let avail = block_sp - (cf.block_base as usize);
                        if depth >= avail {
                            return self.mark_fault(fuel_used, out_cmd);
                        }
                        let target_idx = block_sp - 1 - depth;
                        let target = self.block_stack[target_idx];
                        let keep = if target.kind == BlockKind::Loop {
                            0
                        } else {
                            target.arity as usize
                        };
                        if unwind_stack(
                            &mut self.val_stack,
                            &mut val_sp,
                            target.stack_height as usize,
                            keep,
                        )
                        .is_err()
                        {
                            return self.mark_fault(fuel_used, out_cmd);
                        }
                        match target.kind {
                            BlockKind::Loop => {
                                block_sp = target_idx + 1;
                                pc = target.start_pc as usize;
                            }
                            BlockKind::Func => {
                                call_sp -= 1;
                                local_sp = cf.local_base as usize;
                                block_sp = cf.block_base as usize;
                                if call_sp == 0 {
                                    return self.finish_entry(val_sp, fuel_used, out_cmd);
                                }
                                pc = cf.return_pc as usize;
                                let caller = self.funcs
                                    [self.call_stack[call_sp - 1].defined_func_idx as usize];
                                func_end =
                                    (caller.body_offset as usize) + (caller.body_len as usize);
                            }
                            BlockKind::Block | BlockKind::If => {
                                block_sp = target_idx;
                                pc = (target.end_pc as usize) + 1;
                            }
                        }
                    }
                }
                0x0F => {
                    // return
                    let cf = self.call_stack[call_sp - 1];
                    if unwind_stack(
                        &mut self.val_stack,
                        &mut val_sp,
                        cf.stack_base as usize,
                        cf.result_arity as usize,
                    )
                    .is_err()
                    {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    call_sp -= 1;
                    local_sp = cf.local_base as usize;
                    block_sp = cf.block_base as usize;
                    if call_sp == 0 {
                        return self.finish_entry(val_sp, fuel_used, out_cmd);
                    }
                    pc = cf.return_pc as usize;
                    let caller = self.funcs[self.call_stack[call_sp - 1].defined_func_idx as usize];
                    func_end = (caller.body_offset as usize) + (caller.body_len as usize);
                }
                0x10 => {
                    // call func_idx
                    let func_idx = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(idx) => idx as usize,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    if func_idx < self.import_count {
                        let import = self.imports[func_idx];
                        if self
                            .invoke_host_import(import, snapshot, &mut val_sp, out_cmd)
                            .is_err()
                        {
                            return self.mark_fault(fuel_used, out_cmd);
                        }
                    } else {
                        let def_idx = func_idx - self.import_count;
                        if def_idx >= self.func_count
                            || call_sp >= MAX_CALL_DEPTH
                            || block_sp >= MAX_BLOCK_DEPTH
                        {
                            return self.mark_fault(fuel_used, out_cmd);
                        }
                        let callee = self.funcs[def_idx];
                        let ft = self.types[callee.type_idx as usize];
                        let pcount = ft.param_count as usize;
                        let extra = callee.extra_locals as usize;
                        let total_locals = pcount + extra;
                        if val_sp < pcount || local_sp + total_locals > MAX_LOCALS {
                            return self.mark_fault(fuel_used, out_cmd);
                        }
                        // 弹出形参至被调函数的局部变量槽（参数 0 在栈底，参数 n-1 在栈顶）
                        let new_local_base = local_sp;
                        val_sp -= pcount;
                        for p in 0..pcount {
                            self.locals[new_local_base + p] = self.val_stack[val_sp + p];
                        }
                        for z in 0..extra {
                            self.locals[new_local_base + pcount + z] = 0;
                        }
                        local_sp += total_locals;

                        self.call_stack[call_sp] = CallFrame {
                            defined_func_idx: def_idx as u8,
                            return_pc: pc as u16,
                            local_base: new_local_base as u8,
                            local_count: total_locals as u8,
                            block_base: block_sp as u8,
                            stack_base: val_sp as u8,
                            result_arity: ft.result_count,
                        };
                        call_sp += 1;

                        pc = callee.body_offset as usize;
                        func_end = pc + (callee.body_len as usize);

                        self.block_stack[block_sp] = BlockFrame {
                            kind: BlockKind::Func,
                            start_pc: pc as u16,
                            end_pc: (func_end - 1) as u16,
                            else_pc: BlockFrame::NO_ELSE,
                            stack_height: val_sp as u8,
                            arity: ft.result_count,
                        };
                        block_sp += 1;
                    }
                }

                // --- 参数与变量指令 ---
                0x1A => {
                    // drop
                    if val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    val_sp -= 1;
                }
                0x1B => {
                    // select: [val1, val2, cond] -> [cond != 0 ? val1 : val2]
                    if val_sp < 3 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let cond = self.val_stack[val_sp - 1];
                    let val2 = self.val_stack[val_sp - 2];
                    let val1 = self.val_stack[val_sp - 3];
                    val_sp -= 2;
                    self.val_stack[val_sp - 1] = if cond != 0 { val1 } else { val2 };
                }
                0x20 => {
                    // local.get
                    let idx = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(i) => i as usize,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    let cf = self.call_stack[call_sp - 1];
                    if idx >= cf.local_count as usize || val_sp >= MAX_VALUE_STACK {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    self.val_stack[val_sp] = self.locals[(cf.local_base as usize) + idx];
                    val_sp += 1;
                }
                0x21 => {
                    // local.set
                    let idx = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(i) => i as usize,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    let cf = self.call_stack[call_sp - 1];
                    if idx >= cf.local_count as usize || val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    val_sp -= 1;
                    self.locals[(cf.local_base as usize) + idx] = self.val_stack[val_sp];
                }
                0x22 => {
                    // local.tee
                    let idx = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(i) => i as usize,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    let cf = self.call_stack[call_sp - 1];
                    if idx >= cf.local_count as usize || val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    self.locals[(cf.local_base as usize) + idx] = self.val_stack[val_sp - 1];
                }
                0x23 => {
                    // global.get
                    let idx = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(i) => i as usize,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    if idx >= self.global_count || val_sp >= MAX_VALUE_STACK {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    self.val_stack[val_sp] = self.globals[idx];
                    val_sp += 1;
                }
                0x24 => {
                    // global.set
                    let idx = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(i) => i as usize,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    if idx >= self.global_count || !self.global_mut[idx] || val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    val_sp -= 1;
                    self.globals[idx] = self.val_stack[val_sp];
                }

                // --- 线性内存读写（严格 64-bit 边界校验，越界即 Faulted） ---
                0x28 | 0x2A => {
                    // i32.load / f32.load
                    let _align = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(a) => a,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    let offset = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(o) => o,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    if val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let base = self.val_stack[val_sp - 1];
                    let ea = match checked_mem_addr(base, offset, 4, self.active_mem_bytes) {
                        Some(a) => a,
                        None => return self.mark_fault(fuel_used, out_cmd),
                    };
                    let val = u32::from_le_bytes([
                        self.linear_mem[ea],
                        self.linear_mem[ea + 1],
                        self.linear_mem[ea + 2],
                        self.linear_mem[ea + 3],
                    ]);
                    self.val_stack[val_sp - 1] = val;
                }
                0x36 | 0x38 => {
                    // i32.store / f32.store
                    let _align = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(a) => a,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    let offset = match read_u32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(o) => o,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    if val_sp < 2 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let val = self.val_stack[val_sp - 1];
                    let base = self.val_stack[val_sp - 2];
                    val_sp -= 2;
                    let ea = match checked_mem_addr(base, offset, 4, self.active_mem_bytes) {
                        Some(a) => a,
                        None => return self.mark_fault(fuel_used, out_cmd),
                    };
                    let bytes = val.to_le_bytes();
                    self.linear_mem[ea..ea + 4].copy_from_slice(&bytes);
                }

                // --- 常量指令 ---
                0x41 => {
                    // i32.const
                    let v = match read_i32_leb128_at(&self.code_buf, &mut pc, func_end) {
                        Ok(v) => v as u32,
                        Err(()) => return self.mark_fault(fuel_used, out_cmd),
                    };
                    if val_sp >= MAX_VALUE_STACK {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    self.val_stack[val_sp] = v;
                    val_sp += 1;
                }
                0x43 => {
                    // f32.const
                    if pc + 4 > func_end || val_sp >= MAX_VALUE_STACK {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let bits = u32::from_le_bytes([
                        self.code_buf[pc],
                        self.code_buf[pc + 1],
                        self.code_buf[pc + 2],
                        self.code_buf[pc + 3],
                    ]);
                    pc += 4;
                    self.val_stack[val_sp] = bits;
                    val_sp += 1;
                }

                // --- i32 比较与算术/位运算 ---
                0x45 => {
                    // i32.eqz
                    if val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    self.val_stack[val_sp - 1] = u32::from(self.val_stack[val_sp - 1] == 0);
                }
                0x46..=0x4F => {
                    if val_sp < 2 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let b = self.val_stack[val_sp - 1];
                    let a = self.val_stack[val_sp - 2];
                    val_sp -= 1;
                    let res = match op {
                        0x46 => a == b,
                        0x47 => a != b,
                        0x48 => (a as i32) < (b as i32),
                        0x49 => a < b,
                        0x4A => (a as i32) > (b as i32),
                        0x4B => a > b,
                        0x4C => (a as i32) <= (b as i32),
                        0x4D => a <= b,
                        0x4E => (a as i32) >= (b as i32),
                        0x4F => a >= b,
                        _ => unreachable!(),
                    };
                    self.val_stack[val_sp - 1] = u32::from(res);
                }
                0x6A..=0x76 => {
                    if val_sp < 2 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let b = self.val_stack[val_sp - 1];
                    let a = self.val_stack[val_sp - 2];
                    val_sp -= 1;
                    let out = match op {
                        0x6A => a.wrapping_add(b),
                        0x6B => a.wrapping_sub(b),
                        0x6C => a.wrapping_mul(b),
                        0x6D => {
                            // i32.div_s
                            let ai = a as i32;
                            let bi = b as i32;
                            if bi == 0 || (ai == i32::MIN && bi == -1) {
                                return self.mark_fault(fuel_used, out_cmd);
                            }
                            ai.wrapping_div(bi) as u32
                        }
                        0x6E => {
                            // i32.div_u
                            if b == 0 {
                                return self.mark_fault(fuel_used, out_cmd);
                            }
                            a / b
                        }
                        0x6F => {
                            // i32.rem_s
                            let ai = a as i32;
                            let bi = b as i32;
                            if bi == 0 {
                                return self.mark_fault(fuel_used, out_cmd);
                            }
                            ai.wrapping_rem(bi) as u32
                        }
                        0x70 => {
                            // i32.rem_u
                            if b == 0 {
                                return self.mark_fault(fuel_used, out_cmd);
                            }
                            a % b
                        }
                        0x71 => a & b,
                        0x72 => a | b,
                        0x73 => a ^ b,
                        0x74 => a.wrapping_shl(b),
                        0x75 => ((a as i32).wrapping_shr(b)) as u32,
                        0x76 => a.wrapping_shr(b),
                        _ => unreachable!(),
                    };
                    self.val_stack[val_sp - 1] = out;
                }

                // --- f32 比较与算术/转换 ---
                0x5B..=0x60 => {
                    if val_sp < 2 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let b = f32::from_bits(self.val_stack[val_sp - 1]);
                    let a = f32::from_bits(self.val_stack[val_sp - 2]);
                    val_sp -= 1;
                    let res = match op {
                        0x5B => a == b,
                        0x5C => a != b,
                        0x5D => a < b,
                        0x5E => a > b,
                        0x5F => a <= b,
                        0x60 => a >= b,
                        _ => unreachable!(),
                    };
                    self.val_stack[val_sp - 1] = u32::from(res);
                }
                0x8B => {
                    // f32.abs
                    if val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    self.val_stack[val_sp - 1] &= 0x7FFF_FFFF;
                }
                0x8C => {
                    // f32.neg
                    if val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    self.val_stack[val_sp - 1] ^= 0x8000_0000;
                }
                0x91 => {
                    // f32.sqrt
                    if val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let a = f32::from_bits(self.val_stack[val_sp - 1]);
                    self.val_stack[val_sp - 1] = sqrt_f32(a).to_bits();
                }
                0x92..=0x97 => {
                    if val_sp < 2 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let b = f32::from_bits(self.val_stack[val_sp - 1]);
                    let a = f32::from_bits(self.val_stack[val_sp - 2]);
                    val_sp -= 1;
                    let out = match op {
                        0x92 => a + b,
                        0x93 => a - b,
                        0x94 => a * b,
                        0x95 => a / b,
                        0x96 => wasm_f32_min(a, b),
                        0x97 => wasm_f32_max(a, b),
                        _ => unreachable!(),
                    };
                    self.val_stack[val_sp - 1] = out.to_bits();
                }
                0xA8 => {
                    // i32.trunc_f32_s
                    if val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let a = f32::from_bits(self.val_stack[val_sp - 1]);
                    if a.is_nan() || !(-2_147_483_648.0..2_147_483_648.0).contains(&a) {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    self.val_stack[val_sp - 1] = (a as i32) as u32;
                }
                0xB2 => {
                    // f32.convert_i32_s
                    if val_sp == 0 {
                        return self.mark_fault(fuel_used, out_cmd);
                    }
                    let a = self.val_stack[val_sp - 1] as i32;
                    self.val_stack[val_sp - 1] = (a as f32).to_bits();
                }

                // 未支持或非法指令 -> 确定性故障隔离
                _ => return self.mark_fault(fuel_used, out_cmd),
            }
        }
    }

    fn finish_entry(
        &mut self,
        val_sp: usize,
        fuel_used: u32,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> ScriptStepOutcome {
        if val_sp != 1 {
            return self.mark_fault(fuel_used, out_cmd);
        }
        let ret = self.val_stack[0] as i32;
        self.last_fuel_used = fuel_used;
        self.step_count = self.step_count.saturating_add(1);
        if ret < 0 {
            ScriptStepOutcome::Halted
        } else {
            ScriptStepOutcome::Yielded {
                next_delay_ms: ret as u32,
                fuel_used,
            }
        }
    }

    fn mark_fault(
        &mut self,
        fuel_used: u32,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> ScriptStepOutcome {
        self.faulted = true;
        self.last_fuel_used = fuel_used;
        self.fault_count = self.fault_count.saturating_add(1);
        *out_cmd = None;
        self.step_cmds.fill(None);
        self.step_cmd_count = 0;
        self.last_statustext = None;
        ScriptStepOutcome::Faulted
    }

    fn push_host_f32(&mut self, val_sp: &mut usize, value: f32) -> Result<(), ()> {
        if *val_sp >= MAX_VALUE_STACK {
            return Err(());
        }
        self.val_stack[*val_sp] = value.to_bits();
        *val_sp += 1;
        Ok(())
    }

    fn invoke_host_import(
        &mut self,
        import: HostImport,
        snapshot: &ScriptReadSnapshot,
        val_sp: &mut usize,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> Result<(), ()> {
        match import {
            HostImport::GetRoll => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                let rpy = snapshot.state.att_b2n.to_euler();
                self.val_stack[*val_sp] = rpy.roll.to_bits();
                *val_sp += 1;
            }
            HostImport::GetPitch => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                let rpy = snapshot.state.att_b2n.to_euler();
                self.val_stack[*val_sp] = rpy.pitch.to_bits();
                *val_sp += 1;
            }
            HostImport::GetYaw => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                let rpy = snapshot.state.att_b2n.to_euler();
                self.val_stack[*val_sp] = rpy.yaw.to_bits();
                *val_sp += 1;
            }
            HostImport::GetAltM => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                // NED 坐标系 Z 轴向下，高度（向上为正）取 -pos_ned.z()
                let alt_m = -snapshot.state.pos_ned.z();
                self.val_stack[*val_sp] = alt_m.to_bits();
                *val_sp += 1;
            }
            HostImport::GetBattV => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                self.val_stack[*val_sp] = snapshot.battery.voltage_v.to_bits();
                *val_sp += 1;
            }
            HostImport::GetAttQw => self.push_host_f32(val_sp, snapshot.state.att_b2n.wxyz[0])?,
            HostImport::GetAttQx => self.push_host_f32(val_sp, snapshot.state.att_b2n.wxyz[1])?,
            HostImport::GetAttQy => self.push_host_f32(val_sp, snapshot.state.att_b2n.wxyz[2])?,
            HostImport::GetAttQz => self.push_host_f32(val_sp, snapshot.state.att_b2n.wxyz[3])?,
            HostImport::GetPosN => self.push_host_f32(val_sp, snapshot.state.pos_ned.x())?,
            HostImport::GetPosE => self.push_host_f32(val_sp, snapshot.state.pos_ned.y())?,
            HostImport::GetPosD => self.push_host_f32(val_sp, snapshot.state.pos_ned.z())?,
            HostImport::GetVelN => self.push_host_f32(val_sp, snapshot.state.vel_ned.x())?,
            HostImport::GetVelE => self.push_host_f32(val_sp, snapshot.state.vel_ned.y())?,
            HostImport::GetVelD => self.push_host_f32(val_sp, snapshot.state.vel_ned.z())?,
            HostImport::GetAirspeed => {
                self.push_host_f32(val_sp, snapshot.state.airspeed_mps.unwrap_or(0.0))?
            }
            HostImport::GetWindN => self.push_host_f32(val_sp, snapshot.wind_ne_mps[0])?,
            HostImport::GetWindE => self.push_host_f32(val_sp, snapshot.wind_ne_mps[1])?,
            HostImport::GetRangefinder => self.push_host_f32(val_sp, snapshot.rangefinder_m)?,
            HostImport::GetAdsbThreat => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                self.val_stack[*val_sp] = snapshot.adsb_threat_level as u32;
                *val_sp += 1;
            }
            HostImport::IsArmed => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                self.val_stack[*val_sp] = u32::from(snapshot.armed);
                *val_sp += 1;
            }
            HostImport::NowMs => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                let ms = (snapshot.now.as_u64() / 1_000) as i32;
                self.val_stack[*val_sp] = ms as u32;
                *val_sp += 1;
            }
            HostImport::SetAuxServo => {
                if *val_sp < 2 {
                    return Err(());
                }
                let raw_norm = f32::from_bits(self.val_stack[*val_sp - 1]);
                let raw_ch = self.val_stack[*val_sp - 2] as i32;
                *val_sp -= 2;
                let ch = raw_ch.clamp(0, u8::MAX as i32) as u8;
                let norm = if raw_norm.is_finite() {
                    raw_norm.clamp(-1.0, 1.0)
                } else {
                    0.0
                };
                self.record_command(
                    ScriptCommand::SetAuxServo {
                        channel: ch,
                        normalized: norm,
                    },
                    out_cmd,
                );
            }
            HostImport::SendStatusText => {
                if *val_sp < 2 {
                    return Err(());
                }
                let raw_code = self.val_stack[*val_sp - 1] as i32;
                let raw_sev = self.val_stack[*val_sp - 2] as i32;
                *val_sp -= 2;
                let severity = raw_sev.clamp(0, 7) as u8;
                let code = raw_code.clamp(0, u16::MAX as i32) as u16;
                self.record_command(ScriptCommand::SendStatusText { severity, code }, out_cmd);
            }
            HostImport::RequestMode => {
                if *val_sp < 1 {
                    return Err(());
                }
                let mode_id = self.val_stack[*val_sp - 1] as i32;
                *val_sp -= 1;
                if let Some(mode) = decode_flight_mode_id(mode_id) {
                    self.record_command(ScriptCommand::RequestModeSwitch(mode), out_cmd);
                }
            }
            HostImport::SetNavTarget => {
                if *val_sp < 3 {
                    return Err(());
                }
                let down = f32::from_bits(self.val_stack[*val_sp - 1]);
                let east = f32::from_bits(self.val_stack[*val_sp - 2]);
                let north = f32::from_bits(self.val_stack[*val_sp - 3]);
                *val_sp -= 3;
                self.record_command(
                    ScriptCommand::SetNavTargetNed {
                        north_m: if north.is_finite() { north } else { 0.0 },
                        east_m: if east.is_finite() { east } else { 0.0 },
                        down_m: if down.is_finite() { down } else { 0.0 },
                    },
                    out_cmd,
                );
            }
            HostImport::SetAttitudeQuat => {
                if *val_sp < 5 {
                    return Err(());
                }
                let thrust = f32::from_bits(self.val_stack[*val_sp - 1]);
                let qz = f32::from_bits(self.val_stack[*val_sp - 2]);
                let qy = f32::from_bits(self.val_stack[*val_sp - 3]);
                let qx = f32::from_bits(self.val_stack[*val_sp - 4]);
                let qw = f32::from_bits(self.val_stack[*val_sp - 5]);
                *val_sp -= 5;
                let q = [qw, qx, qy, qz];
                if q.iter().all(|v| v.is_finite()) && thrust.is_finite() {
                    self.record_command(
                        ScriptCommand::SetAttitudeQuat {
                            q_wxyz: q,
                            thrust: thrust.clamp(0.0, 1.0),
                        },
                        out_cmd,
                    );
                }
            }
            HostImport::SetGimbalQuat => {
                if *val_sp < 4 {
                    return Err(());
                }
                let qz = f32::from_bits(self.val_stack[*val_sp - 1]);
                let qy = f32::from_bits(self.val_stack[*val_sp - 2]);
                let qx = f32::from_bits(self.val_stack[*val_sp - 3]);
                let qw = f32::from_bits(self.val_stack[*val_sp - 4]);
                *val_sp -= 4;
                let q = [qw, qx, qy, qz];
                if q.iter().all(|v| v.is_finite()) {
                    self.record_command(ScriptCommand::SetGimbalQuat { q_wxyz: q }, out_cmd);
                }
            }
            HostImport::CameraTrigger => {
                self.record_command(ScriptCommand::CameraTrigger, out_cmd);
            }
            HostImport::None => return Err(()),
        }
        Ok(())
    }
}

impl<const MEM_BYTES: usize> ScriptEngine for RustPilotWasmVm<MEM_BYTES> {
    fn load_module(&mut self, bytecode: &[u8]) -> Result<(), ScriptStepOutcome> {
        if self.parse_module(bytecode).is_ok() {
            Ok(())
        } else {
            self.clear_module_state();
            self.fault_count = self.fault_count.saturating_add(1);
            Err(ScriptStepOutcome::Faulted)
        }
    }

    fn step(
        &mut self,
        snapshot: &ScriptReadSnapshot,
        fuel_budget: u32,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> ScriptStepOutcome {
        *out_cmd = None;
        self.step_cmds.fill(None);
        self.step_cmd_count = 0;
        self.last_statustext = None;

        if self.faulted {
            self.last_fuel_used = 0;
            return ScriptStepOutcome::Faulted;
        }
        if !self.loaded {
            self.last_fuel_used = 0;
            return ScriptStepOutcome::Halted;
        }

        self.execute_entry(snapshot, fuel_budget, out_cmd)
    }

    fn reset_sandbox(&mut self) {
        self.clear_module_state();
        self.last_fuel_used = 0;
        self.step_count = 0;
        self.fault_count = 0;
    }
}

// ============================================================================
// 内部辅助函数（零堆分配、零 unsafe、确定性边界校验）
// ============================================================================

const fn command_priority(cmd: ScriptCommand) -> u8 {
    match cmd {
        ScriptCommand::SendStatusText { .. } => 1,
        ScriptCommand::SetAuxServo { .. } => 2,
        ScriptCommand::RequestModeSwitch(_) => 3,
        ScriptCommand::CameraTrigger => 2,
        ScriptCommand::SetGimbalQuat { .. } => 2,
        ScriptCommand::SetAttitudeQuat { .. } => 3,
        ScriptCommand::SetNavTargetNed { .. } => 3,
    }
}

/// 将 ArduPilot 标准 `custom_mode` 整数映射为内部统一 `FlightMode`
const fn decode_flight_mode_id(mode_id: i32) -> Option<FlightMode> {
    match mode_id {
        0 => Some(FlightMode::Stabilize),
        1 => Some(FlightMode::Acro),
        2 => Some(FlightMode::AltHold),
        3 | 10 => Some(FlightMode::Auto),
        4 | 15 => Some(FlightMode::Guided),
        5 | 12 => Some(FlightMode::Loiter),
        6 | 11 => Some(FlightMode::Rtl),
        7 => Some(FlightMode::Cruise),
        9 | 20 => Some(FlightMode::Land),
        17 => Some(FlightMode::QStabilize),
        18 => Some(FlightMode::QHover),
        19 => Some(FlightMode::QLoiter),
        21 => Some(FlightMode::QRtl),
        8 => Some(FlightMode::Drift),
        13 => Some(FlightMode::Sport),
        16 => Some(FlightMode::PosHold),
        22 => Some(FlightMode::FlowHold),
        23 => Some(FlightMode::Follow),
        24 => Some(FlightMode::ZigZag),
        25 => Some(FlightMode::SystemId),
        26 => Some(FlightMode::Autorotate),
        27 => Some(FlightMode::Turtle),
        _ => None,
    }
}

const fn block_type_arity(bt: u8) -> Option<u8> {
    match bt {
        0x40 => Some(0),
        0x7F | 0x7D => Some(1),
        _ => None,
    }
}

fn unwind_stack(
    stack: &mut [u32; MAX_VALUE_STACK],
    sp: &mut usize,
    base: usize,
    arity: usize,
) -> Result<(), ()> {
    if *sp < base + arity {
        return Err(());
    }
    if arity == 1 {
        let top = stack[*sp - 1];
        *sp = base;
        stack[*sp] = top;
        *sp += 1;
    } else {
        *sp = base;
    }
    Ok(())
}

fn checked_mem_addr(base: u32, offset: u32, width: usize, active_mem: usize) -> Option<usize> {
    let ea = (base as u64).checked_add(offset as u64)?;
    let end = ea.checked_add(width as u64)?;
    if end <= active_mem as u64 {
        Some(ea as usize)
    } else {
        None
    }
}

/// 扫描结构化控制块体，定位匹配的 `else (0x05)` 与 `end (0x0B)` 字节位置
fn scan_block_bounds(code: &[u8], start_pc: usize, func_end: usize) -> Result<(u16, u16), ()> {
    let mut pc = start_pc;
    let mut depth: usize = 0;
    let mut else_pc: u16 = BlockFrame::NO_ELSE;

    while pc < func_end {
        let op_pc = pc;
        let op = code[pc];
        pc += 1;

        match op {
            0x02..=0x04 => {
                // block / loop / if: 跳过 1 字节 blocktype
                if pc >= func_end {
                    return Err(());
                }
                pc += 1;
                depth += 1;
            }
            0x05 if depth == 0 => {
                if else_pc != BlockFrame::NO_ELSE {
                    return Err(());
                }
                else_pc = op_pc as u16;
            }
            0x05 => {}
            0x0B => {
                if depth == 0 {
                    return Ok((else_pc, op_pc as u16));
                }
                depth -= 1;
            }
            0x0C | 0x0D | 0x10 | 0x20..=0x24 => {
                let _ = read_u32_leb128_at(code, &mut pc, func_end)?;
            }
            0x0E => {
                // br_table: vec(labelidx) + default labelidx
                let count = read_u32_leb128_at(code, &mut pc, func_end)? as usize;
                for _ in 0..=count {
                    let _ = read_u32_leb128_at(code, &mut pc, func_end)?;
                }
            }
            0x11 => {
                // call_indirect: typeidx + tableidx
                let _ = read_u32_leb128_at(code, &mut pc, func_end)?;
                let _ = read_u32_leb128_at(code, &mut pc, func_end)?;
            }
            0x28..=0x3E => {
                // memarg: align + offset
                let _ = read_u32_leb128_at(code, &mut pc, func_end)?;
                let _ = read_u32_leb128_at(code, &mut pc, func_end)?;
            }
            0x3F | 0x40 => {
                // memory.size / memory.grow: 1 byte reserved 0x00
                if pc >= func_end {
                    return Err(());
                }
                pc += 1;
            }
            0x41 => {
                let _ = read_i32_leb128_at(code, &mut pc, func_end)?;
            }
            0x42 => {
                // i64.const: skip signed LEB128 up to 10 bytes
                let mut seen = 0;
                loop {
                    if pc >= func_end || seen >= 10 {
                        return Err(());
                    }
                    let b = code[pc];
                    pc += 1;
                    seen += 1;
                    if (b & 0x80) == 0 {
                        break;
                    }
                }
            }
            0x43 => {
                if pc + 4 > func_end {
                    return Err(());
                }
                pc += 4;
            }
            0x44 => {
                if pc + 8 > func_end {
                    return Err(());
                }
                pc += 8;
            }
            _ => {}
        }
    }
    Err(())
}

/// 纯 Rust 无依赖 IEEE-754 精度 `f32` 平方根（`no_std` 零 `unsafe`）
fn sqrt_f32(x: f32) -> f32 {
    if x.is_nan() || x < 0.0 {
        return f32::NAN;
    }
    if x == 0.0 || x == f32::INFINITY {
        return x;
    }
    // 任意正有限 f32（含次正规数）转 f64 后均为正规数，牛顿迭代 5 轮即达 53-bit 精度
    let xf = x as f64;
    let guess_bits = (xf.to_bits() >> 1) + 0x1FF8_0000_0000_0000;
    let mut y = f64::from_bits(guess_bits);
    for _ in 0..5 {
        y = 0.5 * (y + xf / y);
    }
    y as f32
}

/// Wasm MVP 语义 `f32.min`（传播 NaN 且区分 `-0.0` 与 `+0.0`）
fn wasm_f32_min(a: f32, b: f32) -> f32 {
    if a.is_nan() || b.is_nan() {
        f32::NAN
    } else if a == 0.0 && b == 0.0 {
        if a.to_bits() == 0x8000_0000 || b.to_bits() == 0x8000_0000 {
            -0.0
        } else {
            0.0
        }
    } else if a < b {
        a
    } else {
        b
    }
}

/// Wasm MVP 语义 `f32.max`（传播 NaN 且区分 `-0.0` 与 `+0.0`）
fn wasm_f32_max(a: f32, b: f32) -> f32 {
    if a.is_nan() || b.is_nan() {
        f32::NAN
    } else if a == 0.0 && b == 0.0 {
        if a.to_bits() == 0 || b.to_bits() == 0 {
            0.0
        } else {
            -0.0
        }
    } else if a > b {
        a
    } else {
        b
    }
}

fn read_u32_leb128_at(buf: &[u8], pc: &mut usize, end: usize) -> Result<u32, ()> {
    let mut result: u32 = 0;
    let mut shift: u32 = 0;
    for _ in 0..5 {
        if *pc >= end {
            return Err(());
        }
        let byte = buf[*pc];
        *pc += 1;
        if shift == 28 && (byte & 0xF0) != 0 {
            return Err(());
        }
        result |= ((byte & 0x7F) as u32) << shift;
        if (byte & 0x80) == 0 {
            return Ok(result);
        }
        shift += 7;
    }
    Err(())
}

fn read_i32_leb128_at(buf: &[u8], pc: &mut usize, end: usize) -> Result<i32, ()> {
    let mut result: u32 = 0;
    let mut shift: u32 = 0;
    for _ in 0..5 {
        if *pc >= end {
            return Err(());
        }
        let byte = buf[*pc];
        *pc += 1;
        if shift == 28 {
            let sign_bits = byte & 0xF8;
            if sign_bits != 0x00 && sign_bits != 0x78 {
                return Err(());
            }
        }
        result |= ((byte & 0x7F) as u32) << shift;
        shift += 7;
        if (byte & 0x80) == 0 {
            if shift < 32 && (byte & 0x40) != 0 {
                result |= !0u32 << shift;
            }
            return Ok(result as i32);
        }
    }
    Err(())
}

/// 零拷贝切片顺序解码器（供 Wasm 模块段头解析）
struct ByteReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> ByteReader<'a> {
    const fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    const fn is_eof(&self) -> bool {
        self.pos >= self.data.len()
    }

    fn remaining(&self) -> &'a [u8] {
        &self.data[self.pos..]
    }

    fn read_u8(&mut self) -> Result<u8, ()> {
        if self.pos >= self.data.len() {
            return Err(());
        }
        let b = self.data[self.pos];
        self.pos += 1;
        Ok(b)
    }

    fn read_slice(&mut self, len: usize) -> Result<&'a [u8], ()> {
        let end = self.pos.checked_add(len).ok_or(())?;
        if end > self.data.len() {
            return Err(());
        }
        let s = &self.data[self.pos..end];
        self.pos = end;
        Ok(s)
    }

    fn read_u32_leb128(&mut self) -> Result<u32, ()> {
        read_u32_leb128_at(self.data, &mut self.pos, self.data.len())
    }

    fn read_i32_leb128(&mut self) -> Result<i32, ()> {
        read_i32_leb128_at(self.data, &mut self.pos, self.data.len())
    }

    fn read_str(&mut self) -> Result<&'a str, ()> {
        let len = self.read_u32_leb128()? as usize;
        let bytes = self.read_slice(len)?;
        core::str::from_utf8(bytes).map_err(|_| ())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::samples::{WASM_BATT_RTL_GUARD, WASM_GIMBAL_STABILIZE, WASM_INFINITE_LOOP};
    use rp_bus::{BatteryStatus, TimestampUs, VehicleState};

    fn snap_with_batt(v: f32) -> ScriptReadSnapshot {
        ScriptReadSnapshot {
            now: TimestampUs(2_500_000),
            state: VehicleState::default(),
            battery: BatteryStatus {
                voltage_v: v,
                healthy: true,
                ..Default::default()
            },
            armed: true,
            wind_ne_mps: [0.0; 2],
            rangefinder_m: 0.0,
            adsb_threat_level: 0,
        }
    }

    fn snap_with_roll(roll_rad: f32) -> ScriptReadSnapshot {
        let mut state = VehicleState::default();
        // 构造纯滚转单位四元数 q = [cos(r/2), sin(r/2), 0, 0]
        let half = roll_rad * 0.5;
        let sr = (half as f64).sin() as f32;
        let cr = (half as f64).cos() as f32;
        state.att_b2n.wxyz = [cr, sr, 0.0, 0.0];
        ScriptReadSnapshot {
            now: TimestampUs(1_000_000),
            state,
            battery: BatteryStatus {
                voltage_v: 24.0,
                healthy: true,
                ..Default::default()
            },
            armed: true,
            wind_ne_mps: [0.0; 2],
            rangefinder_m: 0.0,
            adsb_threat_level: 0,
        }
    }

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
            0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00, 0x01, 0x05, 0x01, 0x60, 0x00, 0x01,
            0x7F, 0x03, 0x02, 0x01, 0x00, 0x07, 0x0A, 0x01, 0x06, b'u', b'p', b'd', b'a', b't',
            b'e', 0x00, 0x00,
            // Code section: count=1, body_size=46 (0x2E), sec_size=48 (0x30)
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
            0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00, 0x01, 0x05, 0x01, 0x60, 0x00, 0x01,
            0x7F, 0x03, 0x02, 0x01, 0x00, 0x07, 0x0A, 0x01, 0x06, b'u', b'p', b'd', b'a', b't',
            b'e', 0x00, 0x00, 0x0A, 0x06, 0x01, 0x04, 0x00, 0x41, 0x7F, 0x0B, // i32.const -1
        ];
        vm.load_module(WASM_HALT).unwrap();
        assert_eq!(
            vm.step(&ScriptReadSnapshot::default(), 100, &mut cmd),
            ScriptStepOutcome::Halted
        );
    }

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
            0x02, 0x2A, 0x03, 0x02, b'r', b'p', 0x09, b'g', b'e', b't', b'_', b'a', b'l', b't',
            b'_', b'm', 0x00, 0x00, 0x02, b'r', b'p', 0x08, b'i', b's', b'_', b'a', b'r', b'm',
            b'e', b'd', 0x00, 0x01, 0x02, b'r', b'p', 0x06, b'n', b'o', b'w', b'_', b'm', b's',
            0x00, 0x01, // Function section: func 3 -> type 1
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
            0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00, 0x01, 0x05, 0x01, 0x60, 0x00, 0x01,
            0x7F, 0x03, 0x02, 0x01, 0x00, 0x05, 0x03, 0x01, 0x00, 0x01, 0x07, 0x0A, 0x01, 0x06,
            b'u', b'p', b'd', b'a', b't', b'e', 0x00, 0x00,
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
            0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00, 0x01, 0x05, 0x01, 0x60, 0x00, 0x01,
            0x7F, 0x03, 0x02, 0x01, 0x00, 0x07, 0x0A, 0x01, 0x06, b'u', b'p', b'd', b'a', b't',
            b'e', 0x00, 0x00, 0x0A, 0x09, 0x01, 0x07, 0x00, 0x41, 0x0A, 0x41, 0x00, 0x6D, 0x0B,
        ];
        vm.load_module(WASM_DIV0).unwrap();
        assert_eq!(
            vm.step(&ScriptReadSnapshot::default(), 100, &mut cmd),
            ScriptStepOutcome::Faulted
        );
    }
}
