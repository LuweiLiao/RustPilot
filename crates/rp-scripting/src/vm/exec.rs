//! 燃料计量主执行循环与指令分派。
//!
//! 各指令处理函数以 `Err(())` 表示陷阱，统一由主循环转为 `mark_fault`。

use crate::{ScriptCommand, ScriptReadSnapshot, ScriptStepOutcome};

use super::{
    types::{BlockFrame, BlockKind, CallFrame},
    RustPilotWasmVm, MAX_LOCALS,
};

/// 单步执行期间的寄存器组
pub(super) struct Cursor {
    pub(super) pc: usize,
    pub(super) func_end: usize,
    pub(super) val_sp: usize,
    pub(super) call_sp: usize,
    pub(super) block_sp: usize,
    pub(super) local_sp: usize,
}

/// 单条指令执行后的走向
pub(super) enum Flow {
    Next,
    /// 入口函数已返回
    Finish,
}

impl<const MEM_BYTES: usize> RustPilotWasmVm<MEM_BYTES> {
    pub(super) fn execute_entry(
        &mut self,
        snapshot: &ScriptReadSnapshot,
        fuel_budget: u32,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> ScriptStepOutcome {
        let entry_idx = match self.entry_defined_idx {
            Some(i) => i,
            None => return ScriptStepOutcome::Halted,
        };

        // 压入入口函数调用帧与隐式函数块帧
        let entry_desc = self.funcs[entry_idx];
        let entry_type = self.types[entry_desc.type_idx as usize];
        let entry_locals = entry_desc.extra_locals as usize;
        if entry_locals > MAX_LOCALS {
            return self.mark_fault(0, out_cmd);
        }
        self.locals[..entry_locals].fill(0);

        self.call_stack[0] = CallFrame {
            defined_func_idx: entry_idx as u8,
            return_pc: 0,
            local_base: 0,
            local_count: entry_locals as u8,
            block_base: 0,
            stack_base: 0,
            result_arity: entry_type.result_count,
        };

        let pc = entry_desc.body_offset as usize;
        let func_end = pc + entry_desc.body_len as usize;

        self.block_stack[0] = BlockFrame {
            kind: BlockKind::Func,
            start_pc: pc as u16,
            end_pc: (func_end - 1) as u16,
            else_pc: BlockFrame::NO_ELSE,
            stack_height: 0,
            arity: entry_type.result_count,
        };

        let mut cur = Cursor {
            pc,
            func_end,
            val_sp: 0,
            call_sp: 1,
            block_sp: 1,
            local_sp: entry_locals,
        };
        let mut fuel_remaining = fuel_budget;
        let mut fuel_used: u32 = 0;

        loop {
            if fuel_remaining == 0 {
                self.last_fuel_used = fuel_used;
                return ScriptStepOutcome::FuelExhausted { fuel_used };
            }
            if cur.pc >= cur.func_end {
                return self.mark_fault(fuel_used, out_cmd);
            }

            let op = self.code_buf[cur.pc];
            cur.pc += 1;
            fuel_remaining -= 1;
            fuel_used += 1;

            match self.dispatch(op, &mut cur, snapshot, out_cmd) {
                Ok(Flow::Next) => {}
                Ok(Flow::Finish) => return self.finish_entry(cur.val_sp, fuel_used, out_cmd),
                Err(()) => return self.mark_fault(fuel_used, out_cmd),
            }
        }
    }

    /// 控制流指令在此分派，其余指令转入 `dispatch_data`
    fn dispatch(
        &mut self,
        op: u8,
        cur: &mut Cursor,
        snapshot: &ScriptReadSnapshot,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> Result<Flow, ()> {
        match op {
            0x00 => Err(()),        // unreachable
            0x01 => Ok(Flow::Next), // nop
            0x02 => self.op_block(cur, BlockKind::Block),
            0x03 => self.op_block(cur, BlockKind::Loop),
            0x04 => self.op_if(cur),
            0x05 => self.op_else(cur),
            0x0B => self.op_end(cur),
            0x0C | 0x0D => self.op_br(cur, op == 0x0D),
            0x0F => self.op_return(cur),
            0x10 => self.op_call(cur, snapshot, out_cmd),
            _ => self.dispatch_data(op, cur).map(|()| Flow::Next),
        }
    }

    /// 参数、变量、内存、常量与数值指令
    fn dispatch_data(&mut self, op: u8, cur: &mut Cursor) -> Result<(), ()> {
        match op {
            0x1A => self.op_drop(cur),
            0x1B => self.op_select(cur),
            0x20 => self.op_local_get(cur),
            0x21 => self.op_local_set(cur),
            0x22 => self.op_local_tee(cur),
            0x23 => self.op_global_get(cur),
            0x24 => self.op_global_set(cur),
            0x28 | 0x2A => self.op_load(cur), // i32.load / f32.load
            0x36 | 0x38 => self.op_store(cur), // i32.store / f32.store
            0x41 => self.op_i32_const(cur),
            0x43 => self.op_f32_const(cur),
            0x45 => self.op_i32_eqz(cur),
            0x46..=0x4F => self.op_i32_compare(op, cur),
            0x6A..=0x76 => self.op_i32_binary(op, cur),
            0x5B..=0x60 => self.op_f32_compare(op, cur),
            0x8B | 0x8C | 0x91 => self.op_f32_unary(op, cur),
            0x92..=0x97 => self.op_f32_binary(op, cur),
            0xA8 => self.op_i32_trunc_f32_s(cur),
            0xB2 => self.op_f32_convert_i32_s(cur),
            // 未支持或非法指令 -> 确定性故障隔离
            _ => Err(()),
        }
    }
}
