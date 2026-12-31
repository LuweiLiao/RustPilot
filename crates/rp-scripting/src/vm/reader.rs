//! LEB128 解码与零拷贝模块字节读取器。

pub(super) fn read_u32_leb128_at(buf: &[u8], pc: &mut usize, end: usize) -> Result<u32, ()> {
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

pub(super) fn read_i32_leb128_at(buf: &[u8], pc: &mut usize, end: usize) -> Result<i32, ()> {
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
pub(super) struct ByteReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> ByteReader<'a> {
    pub(super) const fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    pub(super) const fn is_eof(&self) -> bool {
        self.pos >= self.data.len()
    }

    pub(super) fn remaining(&self) -> &'a [u8] {
        &self.data[self.pos..]
    }

    pub(super) fn read_u8(&mut self) -> Result<u8, ()> {
        if self.pos >= self.data.len() {
            return Err(());
        }
        let b = self.data[self.pos];
        self.pos += 1;
        Ok(b)
    }

    pub(super) fn read_slice(&mut self, len: usize) -> Result<&'a [u8], ()> {
        let end = self.pos.checked_add(len).ok_or(())?;
        if end > self.data.len() {
            return Err(());
        }
        let s = &self.data[self.pos..end];
        self.pos = end;
        Ok(s)
    }

    pub(super) fn read_u32_leb128(&mut self) -> Result<u32, ()> {
        read_u32_leb128_at(self.data, &mut self.pos, self.data.len())
    }

    pub(super) fn read_i32_leb128(&mut self) -> Result<i32, ()> {
        read_i32_leb128_at(self.data, &mut self.pos, self.data.len())
    }

    pub(super) fn read_str(&mut self) -> Result<&'a str, ()> {
        let len = self.read_u32_leb128()? as usize;
        let bytes = self.read_slice(len)?;
        core::str::from_utf8(bytes).map_err(|_| ())
    }
}
