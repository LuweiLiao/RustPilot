//! 结构化控制流、分支、函数调用与返回指令。

use crate::{ScriptCommand, ScriptReadSnapshot};

use super::{
    block_scan::scan_block_bounds,
    exec::{Cursor, Flow},
    reader::read_u32_leb128_at,
    stack::{block_type_arity, unwind_stack},
    types::{BlockFrame, BlockKind, CallFrame},
    RustPilotWasmVm, MAX_BLOCK_DEPTH, MAX_CALL_DEPTH, MAX_LOCALS,
};

impl<const MEM_BYTES: usize> RustPilotWasmVm<MEM_BYTES> {
    /// `block bt` / `loop bt`
    pub(super) fn op_block(&mut self, cur: &mut Cursor, kind: BlockKind) -> Result<Flow, ()> {
        if cur.pc >= cur.func_end || cur.block_sp >= MAX_BLOCK_DEPTH {
            return Err(());
        }
        let arity = block_type_arity(self.code_buf[cur.pc]).ok_or(())?;
        cur.pc += 1;
        let (else_pc, end_pc) = scan_block_bounds(&self.code_buf, cur.pc, cur.func_end)?;
        if else_pc != BlockFrame::NO_ELSE {
            return Err(());
        }
        self.block_stack[cur.block_sp] = BlockFrame {
            kind,
            start_pc: cur.pc as u16,
            end_pc,
            else_pc: BlockFrame::NO_ELSE,
            stack_height: cur.val_sp as u8,
            arity,
        };
        cur.block_sp += 1;
        Ok(Flow::Next)
    }

    /// `if bt`
    pub(super) fn op_if(&mut self, cur: &mut Cursor) -> Result<Flow, ()> {
        if cur.pc >= cur.func_end || cur.val_sp == 0 {
            return Err(());
        }
        let arity = block_type_arity(self.code_buf[cur.pc]).ok_or(())?;
        cur.pc += 1;
        cur.val_sp -= 1;
        let cond = self.val_stack[cur.val_sp];
        let (else_pc, end_pc) = scan_block_bounds(&self.code_buf, cur.pc, cur.func_end)?;
        if cond != 0 {
            if cur.block_sp >= MAX_BLOCK_DEPTH {
                return Err(());
            }
            self.block_stack[cur.block_sp] = BlockFrame {
                kind: BlockKind::If,
                start_pc: cur.pc as u16,
                end_pc,
                else_pc,
                stack_height: cur.val_sp as u8,
                arity,
            };
            cur.block_sp += 1;
        } else if else_pc != BlockFrame::NO_ELSE {
            if cur.block_sp >= MAX_BLOCK_DEPTH {
                return Err(());
            }
            let else_body = (else_pc as usize) + 1;
            self.block_stack[cur.block_sp] = BlockFrame {
                kind: BlockKind::If,
                start_pc: else_body as u16,
                end_pc,
                else_pc: BlockFrame::NO_ELSE,
                stack_height: cur.val_sp as u8,
                arity,
            };
            cur.block_sp += 1;
            cur.pc = else_body;
        } else {
            if arity != 0 {
                return Err(());
            }
            cur.pc = (end_pc as usize) + 1;
        }
        Ok(Flow::Next)
    }

    /// `else`: 从 if 的 then 分支末尾跳过 else 分支到 matching end 之后
    pub(super) fn op_else(&mut self, cur: &mut Cursor) -> Result<Flow, ()> {
        let cf = self.call_stack[cur.call_sp - 1];
        if cur.block_sp <= cf.block_base as usize {
            return Err(());
        }
        let blk = self.block_stack[cur.block_sp - 1];
        if blk.kind != BlockKind::If {
            return Err(());
        }
        cur.block_sp -= 1;
        unwind_stack(
            &mut self.val_stack,
            &mut cur.val_sp,
            blk.stack_height as usize,
            blk.arity as usize,
        )?;
        cur.pc = (blk.end_pc as usize) + 1;
        Ok(Flow::Next)
    }

    /// `end`
    pub(super) fn op_end(&mut self, cur: &mut Cursor) -> Result<Flow, ()> {
        let cf = self.call_stack[cur.call_sp - 1];
        if cur.block_sp <= cf.block_base as usize {
            return Err(());
        }
        let blk = self.block_stack[cur.block_sp - 1];
        cur.block_sp -= 1;
        unwind_stack(
            &mut self.val_stack,
            &mut cur.val_sp,
            blk.stack_height as usize,
            blk.arity as usize,
        )?;
        if blk.kind == BlockKind::Func {
            return Ok(self.pop_call_frame(cf, cur));
        }
        Ok(Flow::Next)
    }

    /// `br` / `br_if`
    pub(super) fn op_br(&mut self, cur: &mut Cursor, conditional: bool) -> Result<Flow, ()> {
        let depth = read_u32_leb128_at(&self.code_buf, &mut cur.pc, cur.func_end)? as usize;
        let take_branch = if conditional {
            if cur.val_sp == 0 {
                return Err(());
            }
            cur.val_sp -= 1;
            self.val_stack[cur.val_sp] != 0
        } else {
            true
        };
        if !take_branch {
            return Ok(Flow::Next);
        }
        let cf = self.call_stack[cur.call_sp - 1];
        let avail = cur.block_sp - (cf.block_base as usize);
        if depth >= avail {
            return Err(());
        }
        let target_idx = cur.block_sp - 1 - depth;
        let target = self.block_stack[target_idx];
        let keep = if target.kind == BlockKind::Loop {
            0
        } else {
            target.arity as usize
        };
        unwind_stack(
            &mut self.val_stack,
            &mut cur.val_sp,
            target.stack_height as usize,
            keep,
        )?;
        match target.kind {
            BlockKind::Loop => {
                cur.block_sp = target_idx + 1;
                cur.pc = target.start_pc as usize;
            }
            BlockKind::Func => return Ok(self.pop_call_frame(cf, cur)),
            BlockKind::Block | BlockKind::If => {
                cur.block_sp = target_idx;
                cur.pc = (target.end_pc as usize) + 1;
            }
        }
        Ok(Flow::Next)
    }

    /// `return`
    pub(super) fn op_return(&mut self, cur: &mut Cursor) -> Result<Flow, ()> {
        let cf = self.call_stack[cur.call_sp - 1];
        unwind_stack(
            &mut self.val_stack,
            &mut cur.val_sp,
            cf.stack_base as usize,
            cf.result_arity as usize,
        )?;
        Ok(self.pop_call_frame(cf, cur))
    }

    /// 弹出当前调用帧并恢复调用者现场；入口帧弹出后返回 `Flow::Finish`
    fn pop_call_frame(&self, cf: CallFrame, cur: &mut Cursor) -> Flow {
        cur.call_sp -= 1;
        cur.local_sp = cf.local_base as usize;
        cur.block_sp = cf.block_base as usize;
        if cur.call_sp == 0 {
            return Flow::Finish;
        }
        cur.pc = cf.return_pc as usize;
        let caller = self.funcs[self.call_stack[cur.call_sp - 1].defined_func_idx as usize];
        cur.func_end = (caller.body_offset as usize) + (caller.body_len as usize);
        Flow::Next
    }

    /// `call func_idx`（主机导入或模块内部函数）
    pub(super) fn op_call(
        &mut self,
        cur: &mut Cursor,
        snapshot: &ScriptReadSnapshot,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> Result<Flow, ()> {
        let func_idx = read_u32_leb128_at(&self.code_buf, &mut cur.pc, cur.func_end)? as usize;
        if func_idx < self.import_count {
            let import = self.imports[func_idx];
            self.invoke_host_import(import, snapshot, &mut cur.val_sp, out_cmd)?;
            return Ok(Flow::Next);
        }

        let def_idx = func_idx - self.import_count;
        if def_idx >= self.func_count
            || cur.call_sp >= MAX_CALL_DEPTH
            || cur.block_sp >= MAX_BLOCK_DEPTH
        {
            return Err(());
        }
        let callee = self.funcs[def_idx];
        let ft = self.types[callee.type_idx as usize];
        let pcount = ft.param_count as usize;
        let extra = callee.extra_locals as usize;
        let total_locals = pcount + extra;
        if cur.val_sp < pcount || cur.local_sp + total_locals > MAX_LOCALS {
            return Err(());
        }
        // 弹出形参至被调函数的局部变量槽（参数 0 在栈底，参数 n-1 在栈顶）
        let new_local_base = cur.local_sp;
        cur.val_sp -= pcount;
        for p in 0..pcount {
            self.locals[new_local_base + p] = self.val_stack[cur.val_sp + p];
        }
        for z in 0..extra {
            self.locals[new_local_base + pcount + z] = 0;
        }
        cur.local_sp += total_locals;

        self.call_stack[cur.call_sp] = CallFrame {
            defined_func_idx: def_idx as u8,
            return_pc: cur.pc as u16,
            local_base: new_local_base as u8,
            local_count: total_locals as u8,
            block_base: cur.block_sp as u8,
            stack_base: cur.val_sp as u8,
            result_arity: ft.result_count,
        };
        cur.call_sp += 1;

        cur.pc = callee.body_offset as usize;
        cur.func_end = cur.pc + (callee.body_len as usize);

        self.block_stack[cur.block_sp] = BlockFrame {
            kind: BlockKind::Func,
            start_pc: cur.pc as u16,
            end_pc: (cur.func_end - 1) as u16,
            else_pc: BlockFrame::NO_ELSE,
            stack_height: cur.val_sp as u8,
            arity: ft.result_count,
        };
        cur.block_sp += 1;
        Ok(Flow::Next)
    }
}
