//! 控制块类型与值栈展开辅助函数。

use super::MAX_VALUE_STACK;

pub(super) const fn block_type_arity(bt: u8) -> Option<u8> {
    match bt {
        0x40 => Some(0),
        0x7F | 0x7D => Some(1),
        _ => None,
    }
}

pub(super) fn unwind_stack(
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
