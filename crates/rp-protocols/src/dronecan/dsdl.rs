//! DSDL 基础类型编解码：float16 与任意位宽标量位流。

/// 纯 `no_std` IEEE 754 binary16 位模式 -> `f32`（支持正规数、次正规数、±0、±Inf、NaN）
pub fn f16_to_f32(bits: u16) -> f32 {
    let sign = ((bits & 0x8000) as u32) << 16;
    let exp = ((bits >> 10) & 0x1F) as u32;
    let mant = (bits & 0x03FF) as u32;

    let f32_bits = if exp == 0 {
        if mant == 0 {
            sign
        } else {
            // 次正规数归一化
            let mut m = mant;
            let mut e: u32 = 127 - 14;
            while (m & 0x0400) == 0 {
                m <<= 1;
                e -= 1;
            }
            sign | (e << 23) | ((m & 0x03FF) << 13)
        }
    } else if exp == 31 {
        if mant == 0 {
            sign | 0x7F80_0000
        } else {
            sign | 0x7FC0_0000 | (mant << 13)
        }
    } else {
        sign | ((exp + (127 - 15)) << 23) | (mant << 13)
    };
    f32::from_bits(f32_bits)
}

/// 纯 `no_std` `f32` -> IEEE 754 binary16 位模式（就近偶数舍入，支持次正规数、溢出无穷与 NaN）
pub fn f32_to_f16(val: f32) -> u16 {
    let bits = val.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exp = ((bits >> 23) & 0xFF) as i32;
    let mant = bits & 0x007F_FFFF;

    if exp == 255 {
        if mant == 0 {
            return sign | 0x7C00; // ±Inf
        }
        let nan_mant = ((mant >> 13) as u16) & 0x03FF;
        return sign | 0x7E00 | if nan_mant == 0 { 1 } else { nan_mant };
    }

    let unbiased = exp - 127;
    if unbiased > 15 {
        return sign | 0x7C00; // 上溢至 ±Inf
    }

    if unbiased >= -14 {
        let mut h_exp = (unbiased + 15) as u32;
        let mut h_mant = mant >> 13;
        let round_bit = mant & 0x1000;
        let sticky = mant & 0x0FFF;
        if round_bit != 0 && (sticky != 0 || (h_mant & 1) != 0) {
            h_mant += 1;
            if h_mant == 0x0400 {
                h_mant = 0;
                h_exp += 1;
                if h_exp >= 31 {
                    return sign | 0x7C00;
                }
            }
        }
        return sign | ((h_exp as u16) << 10) | (h_mant as u16);
    }

    if unbiased >= -24 {
        let full_mant = mant | 0x0080_0000;
        let shift = ((-14 - unbiased) as u32) + 13;
        let half = 1u32 << (shift - 1);
        let rem = full_mant & ((1u32 << shift) - 1);
        let mut h_mant = full_mant >> shift;
        if rem > half || (rem == half && (h_mant & 1) != 0) {
            h_mant += 1;
        }
        return sign | (h_mant as u16);
    }

    if unbiased == -25 && mant > 0 {
        return sign | 0x0001;
    }

    sign
}

/// 按 UAVCAN v0 DSDL 规范向字节缓冲写入任意位宽 `1..=64` 的标量（字节内 MSB-first，多字节 LE）
pub fn dsdl_encode_scalar(buf: &mut [u8], bit_offset: usize, bit_len: usize, value: u64) {
    if bit_len == 0 || bit_len > 64 {
        return;
    }
    let num_bytes = bit_len.div_ceil(8);
    let mut raw = value.to_le_bytes();
    let rem = bit_len % 8;
    if rem != 0 {
        raw[num_bytes - 1] <<= 8 - rem;
    }
    let mut i = 0usize;
    while i < bit_len {
        let src_byte = raw[i / 8];
        let bit = (src_byte >> (7 - (i % 8))) & 1;
        let dst_pos = bit_offset + i;
        let dst_byte = dst_pos / 8;
        let dst_shift = 7 - (dst_pos % 8);
        if dst_byte < buf.len() {
            if bit != 0 {
                buf[dst_byte] |= 1 << dst_shift;
            } else {
                buf[dst_byte] &= !(1 << dst_shift);
            }
        }
        i += 1;
    }
}

/// 按 UAVCAN v0 DSDL 规范从字节缓冲读取任意位宽 `1..=64` 的无符号标量
pub fn dsdl_decode_scalar(buf: &[u8], bit_offset: usize, bit_len: usize) -> u64 {
    if bit_len == 0 || bit_len > 64 {
        return 0;
    }
    let mut raw = [0u8; 8];
    let mut i = 0usize;
    while i < bit_len {
        let src_pos = bit_offset + i;
        let src_byte = src_pos / 8;
        let src_shift = 7 - (src_pos % 8);
        let bit = if src_byte < buf.len() {
            (buf[src_byte] >> src_shift) & 1
        } else {
            0
        };
        if bit != 0 {
            raw[i / 8] |= 1 << (7 - (i % 8));
        }
        i += 1;
    }
    let num_bytes = bit_len.div_ceil(8);
    let rem = bit_len % 8;
    if rem != 0 {
        raw[num_bytes - 1] >>= 8 - rem;
    }
    u64::from_le_bytes(raw)
}

/// 将 `bit_len` 位二进制补码无符号值符号扩展为 `i64`
#[inline(always)]
pub const fn sign_extend_i64(raw: u64, bit_len: usize) -> i64 {
    if bit_len == 0 || bit_len >= 64 {
        return raw as i64;
    }
    let shift = 64 - bit_len;
    ((raw << shift) as i64) >> shift
}
