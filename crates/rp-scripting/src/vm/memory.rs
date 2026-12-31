//! 线性内存读写（严格 64-bit 边界校验，越界即 Faulted）。

use super::{exec::Cursor, reader::read_u32_leb128_at, RustPilotWasmVm};

fn checked_mem_addr(base: u32, offset: u32, width: usize, active_mem: usize) -> Option<usize> {
    let ea = (base as u64).checked_add(offset as u64)?;
    let end = ea.checked_add(width as u64)?;
    if end <= active_mem as u64 {
        Some(ea as usize)
    } else {
        None
    }
}

impl<const MEM_BYTES: usize> RustPilotWasmVm<MEM_BYTES> {
    /// 读取 memarg（align + offset），返回静态偏移
    fn read_memarg(&self, cur: &mut Cursor) -> Result<u32, ()> {
        let _align = read_u32_leb128_at(&self.code_buf, &mut cur.pc, cur.func_end)?;
        read_u32_leb128_at(&self.code_buf, &mut cur.pc, cur.func_end)
    }

    /// `i32.load` / `f32.load`
    pub(super) fn op_load(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let offset = self.read_memarg(cur)?;
        if cur.val_sp == 0 {
            return Err(());
        }
        let base = self.val_stack[cur.val_sp - 1];
        let ea = checked_mem_addr(base, offset, 4, self.active_mem_bytes).ok_or(())?;
        let val = u32::from_le_bytes([
            self.linear_mem[ea],
            self.linear_mem[ea + 1],
            self.linear_mem[ea + 2],
            self.linear_mem[ea + 3],
        ]);
        self.val_stack[cur.val_sp - 1] = val;
        Ok(())
    }

    /// `i32.store` / `f32.store`
    pub(super) fn op_store(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let offset = self.read_memarg(cur)?;
        if cur.val_sp < 2 {
            return Err(());
        }
        let val = self.val_stack[cur.val_sp - 1];
        let base = self.val_stack[cur.val_sp - 2];
        cur.val_sp -= 2;
        let ea = checked_mem_addr(base, offset, 4, self.active_mem_bytes).ok_or(())?;
        let bytes = val.to_le_bytes();
        self.linear_mem[ea..ea + 4].copy_from_slice(&bytes);
        Ok(())
    }
}
