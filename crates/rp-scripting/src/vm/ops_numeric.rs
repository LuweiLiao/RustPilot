//! `i32` / `f32` 比较、算术、位运算与类型转换指令。

use super::{
    exec::Cursor,
    float::{sqrt_f32, wasm_f32_max, wasm_f32_min},
    RustPilotWasmVm,
};

impl<const MEM_BYTES: usize> RustPilotWasmVm<MEM_BYTES> {
    /// 一元指令的栈顶槽
    fn top_slot(&mut self, cur: &Cursor) -> Result<&mut u32, ()> {
        if cur.val_sp == 0 {
            return Err(());
        }
        Ok(&mut self.val_stack[cur.val_sp - 1])
    }

    /// 二元指令取操作数 `(a, b)`；结果写回 `val_sp - 1`
    fn pop_pair(&mut self, cur: &mut Cursor) -> Result<(u32, u32), ()> {
        if cur.val_sp < 2 {
            return Err(());
        }
        let b = self.val_stack[cur.val_sp - 1];
        let a = self.val_stack[cur.val_sp - 2];
        cur.val_sp -= 1;
        Ok((a, b))
    }

    pub(super) fn op_i32_eqz(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let top = self.top_slot(cur)?;
        *top = u32::from(*top == 0);
        Ok(())
    }

    /// `0x46..=0x4F`
    pub(super) fn op_i32_compare(&mut self, op: u8, cur: &mut Cursor) -> Result<(), ()> {
        let (a, b) = self.pop_pair(cur)?;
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
        self.val_stack[cur.val_sp - 1] = u32::from(res);
        Ok(())
    }

    /// `0x6A..=0x76`
    pub(super) fn op_i32_binary(&mut self, op: u8, cur: &mut Cursor) -> Result<(), ()> {
        let (a, b) = self.pop_pair(cur)?;
        let out = match op {
            0x6A => a.wrapping_add(b),
            0x6B => a.wrapping_sub(b),
            0x6C => a.wrapping_mul(b),
            0x6D => {
                // i32.div_s
                let ai = a as i32;
                let bi = b as i32;
                if bi == 0 || (ai == i32::MIN && bi == -1) {
                    return Err(());
                }
                ai.wrapping_div(bi) as u32
            }
            0x6E => {
                // i32.div_u
                if b == 0 {
                    return Err(());
                }
                a / b
            }
            0x6F => {
                // i32.rem_s
                let ai = a as i32;
                let bi = b as i32;
                if bi == 0 {
                    return Err(());
                }
                ai.wrapping_rem(bi) as u32
            }
            0x70 => {
                // i32.rem_u
                if b == 0 {
                    return Err(());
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
        self.val_stack[cur.val_sp - 1] = out;
        Ok(())
    }

    /// `0x5B..=0x60`
    pub(super) fn op_f32_compare(&mut self, op: u8, cur: &mut Cursor) -> Result<(), ()> {
        let (a, b) = self.pop_pair(cur)?;
        let (a, b) = (f32::from_bits(a), f32::from_bits(b));
        let res = match op {
            0x5B => a == b,
            0x5C => a != b,
            0x5D => a < b,
            0x5E => a > b,
            0x5F => a <= b,
            0x60 => a >= b,
            _ => unreachable!(),
        };
        self.val_stack[cur.val_sp - 1] = u32::from(res);
        Ok(())
    }

    /// `f32.abs` / `f32.neg` / `f32.sqrt`
    pub(super) fn op_f32_unary(&mut self, op: u8, cur: &mut Cursor) -> Result<(), ()> {
        let top = self.top_slot(cur)?;
        match op {
            0x8B => *top &= 0x7FFF_FFFF,
            0x8C => *top ^= 0x8000_0000,
            0x91 => *top = sqrt_f32(f32::from_bits(*top)).to_bits(),
            _ => unreachable!(),
        }
        Ok(())
    }

    /// `0x92..=0x97`
    pub(super) fn op_f32_binary(&mut self, op: u8, cur: &mut Cursor) -> Result<(), ()> {
        let (a, b) = self.pop_pair(cur)?;
        let (a, b) = (f32::from_bits(a), f32::from_bits(b));
        let out = match op {
            0x92 => a + b,
            0x93 => a - b,
            0x94 => a * b,
            0x95 => a / b,
            0x96 => wasm_f32_min(a, b),
            0x97 => wasm_f32_max(a, b),
            _ => unreachable!(),
        };
        self.val_stack[cur.val_sp - 1] = out.to_bits();
        Ok(())
    }

    pub(super) fn op_i32_trunc_f32_s(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let top = self.top_slot(cur)?;
        let a = f32::from_bits(*top);
        if a.is_nan() || !(-2_147_483_648.0..2_147_483_648.0).contains(&a) {
            return Err(());
        }
        *top = (a as i32) as u32;
        Ok(())
    }

    pub(super) fn op_f32_convert_i32_s(&mut self, cur: &mut Cursor) -> Result<(), ()> {
        let top = self.top_slot(cur)?;
        let a = *top as i32;
        *top = (a as f32).to_bits();
        Ok(())
    }
}
