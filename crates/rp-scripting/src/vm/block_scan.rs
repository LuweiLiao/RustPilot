//! 结构化控制块边界扫描。

use super::{
    reader::{read_i32_leb128_at, read_u32_leb128_at},
    types::BlockFrame,
};

/// 扫描结构化控制块体，定位匹配的 `else (0x05)` 与 `end (0x0B)` 字节位置
pub(super) fn scan_block_bounds(
    code: &[u8],
    start_pc: usize,
    func_end: usize,
) -> Result<(u16, u16), ()> {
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
