//! `drop` / `select`、局部与全局变量、常量指令。

use super::{
    exec::Cursor,
    reader::{read_i32_leb128_at, read_u32_leb128_at},
    RustPilotWasmVm, MAX_VALUE_STACK,
};

impl<const MEM_BYTES: usize> RustPilotWasmVm<MEM_BYTES> {
    pub(super) fn op_drop(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        if cur.val_sp == 0 {
            return Err(());
        }
        cur.val_sp -= 1;
        Ok(())
    }

    /// `select`: [val1, val2, cond] -> [cond != 0 ? val1 : val2]
    pub(super) fn op_select(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        if cur.val_sp < 3 {
            return Err(());
        }
        let cond = self.val_stack[cur.val_sp - 1];
        let val2 = self.val_stack[cur.val_sp - 2];
        let val1 = self.val_stack[cur.val_sp - 3];
        cur.val_sp -= 2;
        self.val_stack[cur.val_sp - 1] = if cond != 0 { val1 } else { val2 };
        Ok(())
    }

    /// 读取局部变量索引立即数，返回其在 `self.locals` 中的槽位
    fn local_slot(&self, cur: &mut Cursor) -> Result<usize, ()> {
        let idx = read_u32_leb128_at(&self.code_buf, &mut cur.pc, cur.func_end)? as usize;
        let cf = self.call_stack[cur.call_sp - 1];
        if idx >= cf.local_count as usize {
            return Err(());
        }
        Ok((cf.local_base as usize) + idx)
    }

    pub(super) fn op_local_get(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let slot = self.local_slot(cur)?;
        if cur.val_sp >= MAX_VALUE_STACK {
            return Err(());
        }
        self.val_stack[cur.val_sp] = self.locals[slot];
        cur.val_sp += 1;
        Ok(())
    }

    pub(super) fn op_local_set(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let slot = self.local_slot(cur)?;
        if cur.val_sp == 0 {
            return Err(());
        }
        cur.val_sp -= 1;
        self.locals[slot] = self.val_stack[cur.val_sp];
        Ok(())
    }

    pub(super) fn op_local_tee(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let slot = self.local_slot(cur)?;
        if cur.val_sp == 0 {
            return Err(());
        }
        self.locals[slot] = self.val_stack[cur.val_sp - 1];
        Ok(())
    }

    pub(super) fn op_global_get(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let idx = read_u32_leb128_at(&self.code_buf, &mut cur.pc, cur.func_end)? as usize;
        if idx >= self.global_count || cur.val_sp >= MAX_VALUE_STACK {
            return Err(());
        }
        self.val_stack[cur.val_sp] = self.globals[idx];
        cur.val_sp += 1;
        Ok(())
    }

    pub(super) fn op_global_set(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let idx = read_u32_leb128_at(&self.code_buf, &mut cur.pc, cur.func_end)? as usize;
        if idx >= self.global_count || !self.global_mut[idx] || cur.val_sp == 0 {
            return Err(());
        }
        cur.val_sp -= 1;
        self.globals[idx] = self.val_stack[cur.val_sp];
        Ok(())
    }

    pub(super) fn op_i32_const(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let v = read_i32_leb128_at(&self.code_buf, &mut cur.pc, cur.func_end)? as u32;
        if cur.val_sp >= MAX_VALUE_STACK {
            return Err(());
        }
        self.val_stack[cur.val_sp] = v;
        cur.val_sp += 1;
        Ok(())
    }

    pub(super) fn op_f32_const(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        if cur.pc + 4 > cur.func_end || cur.val_sp >= MAX_VALUE_STACK {
            return Err(());
        }
        let bits = u32::from_le_bytes([
            self.code_buf[cur.pc],
            self.code_buf[cur.pc + 1],
            self.code_buf[cur.pc + 2],
            self.code_buf[cur.pc + 3],
        ]);
        cur.pc += 4;
        self.val_stack[cur.val_sp] = bits;
        cur.val_sp += 1;
        Ok(())
    }
}
