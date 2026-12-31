//! 解释器内部值类型、函数描述符与调用帧 / 控制块帧。

use super::MAX_FUNC_PARAMS;

/// Wasm MVP 值类型（当前飞控沙箱支持 `i32` / `f32`）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(super) enum ValType {
    I32 = 0x7F,
    F32 = 0x7D,
}

impl ValType {
    pub(super) const fn from_byte(b: u8) -> Option<Self> {
        match b {
            0x7F => Some(Self::I32),
            0x7D => Some(Self::F32),
            _ => None,
        }
    }
}

/// 解析后的函数签名描述符
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(super) struct FuncType {
    pub(super) param_count: u8,
    pub(super) result_count: u8,
    pub(super) params: [ValType; MAX_FUNC_PARAMS],
    pub(super) result: Option<ValType>,
}

impl FuncType {
    pub(super) const fn empty() -> Self {
        Self {
            param_count: 0,
            result_count: 0,
            params: [ValType::I32; MAX_FUNC_PARAMS],
            result: None,
        }
    }

    pub(super) fn matches(
        &self,
        expected_params: &[ValType],
        expected_result: Option<ValType>,
    ) -> bool {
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
pub(super) struct FuncDesc {
    pub(super) type_idx: u8,
    pub(super) extra_locals: u8,
    pub(super) body_offset: u16,
    pub(super) body_len: u16,
}

impl FuncDesc {
    pub(super) const fn empty() -> Self {
        Self {
            type_idx: 0,
            extra_locals: 0,
            body_offset: 0,
            body_len: 0,
        }
    }
}

/// 函数调用帧
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(super) struct CallFrame {
    /// 对应 `self.funcs` 内的已定义函数索引
    pub(super) defined_func_idx: u8,
    /// 返回后继续执行的字节码位置（`self.code_buf` 偏移）
    pub(super) return_pc: u16,
    /// 当前帧局部变量在 `self.locals` 中的起始偏移
    pub(super) local_base: u8,
    /// 当前帧局部变量总数（含形参）
    pub(super) local_count: u8,
    /// 当前帧控制块在 `self.block_stack` 中的起始深度
    pub(super) block_base: u8,
    /// 当前帧调用前的值栈基址
    pub(super) stack_base: u8,
    /// 返回值个数（0 或 1）
    pub(super) result_arity: u8,
}

impl CallFrame {
    pub(super) const fn empty() -> Self {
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
pub(super) enum BlockKind {
    Func,
    Block,
    Loop,
    If,
}

/// 结构化控制块帧
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(super) struct BlockFrame {
    pub(super) kind: BlockKind,
    /// `loop` 跳转目标或块体首字节位置
    pub(super) start_pc: u16,
    /// 匹配 `end (0x0B)` 字节位置
    pub(super) end_pc: u16,
    /// 匹配 `else (0x05)` 字节位置（无 else 时为 `u16::MAX`）
    pub(super) else_pc: u16,
    /// 进入块时的值栈深度
    pub(super) stack_height: u8,
    /// 块结果个数（0 或 1）
    pub(super) arity: u8,
}

impl BlockFrame {
    pub(super) const NO_ELSE: u16 = u16::MAX;

    pub(super) const fn empty() -> Self {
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
