//! 无堆分配的 HUD 文本拼接与数值清洗辅助。

// 零 Flash 开销定长整数/定点 ASCII 格式化工具（避免拉入 core::fmt::float 表）
pub(super) fn sanitize_f32(v: f32) -> f32 {
    if v.is_finite() {
        v
    } else {
        0.0
    }
}

pub(super) fn round_i32(v: f32) -> i32 {
    let s = sanitize_f32(v);
    let clamped = s.clamp(-9999.0, 9999.0);
    if clamped >= 0.0 {
        (clamped + 0.5) as i32
    } else {
        (clamped - 0.5) as i32
    }
}

pub(super) fn clamp_i32(v: i32, lo: i32, hi: i32) -> i32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

pub(super) fn clip_ascii(s: &str, max_bytes: usize) -> &str {
    let bytes = s.as_bytes();
    let mut n = bytes.len().min(max_bytes);
    while n > 0 && !s.is_char_boundary(n) {
        n -= 1;
    }
    &s[..n]
}

pub(super) struct FixedLine<const N: usize> {
    pub(super) buf: [u8; N],
    pub(super) len: usize,
}

impl<const N: usize> FixedLine<N> {
    pub(super) const fn new() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
        }
    }

    pub(super) fn push_byte(&mut self, b: u8) {
        if self.len < N {
            self.buf[self.len] = b;
            self.len += 1;
        }
    }

    pub(super) fn push_str(&mut self, s: &str) {
        for &b in s.as_bytes() {
            self.push_byte(b);
        }
    }

    pub(super) fn push_u32(&mut self, mut val: u32) {
        let mut tmp = [0u8; 10];
        let mut i = 0usize;
        if val == 0 {
            self.push_byte(b'0');
            return;
        }
        while val > 0 && i < tmp.len() {
            tmp[i] = b'0' + (val % 10) as u8;
            val /= 10;
            i += 1;
        }
        while i > 0 {
            i -= 1;
            self.push_byte(tmp[i]);
        }
    }

    pub(super) fn push_u32_pad2(&mut self, val: u32) {
        if val < 10 {
            self.push_byte(b'0');
        }
        self.push_u32(val);
    }

    pub(super) fn push_signed_int(&mut self, val: i32) {
        if val < 0 {
            self.push_byte(b'-');
            self.push_u32(val.unsigned_abs());
        } else {
            self.push_byte(b'+');
            self.push_u32(val as u32);
        }
    }

    /// 格式化为 1 位小数（如 `22.8` / `-3.4`），无需 `core::fmt::float`
    pub(super) fn push_fixed1(&mut self, val: f32) {
        let s = sanitize_f32(val).clamp(-9999.0, 9999.0);
        let tenths = if s >= 0.0 {
            (s * 10.0 + 0.5) as i32
        } else {
            (s * 10.0 - 0.5) as i32
        };
        if tenths < 0 {
            self.push_byte(b'-');
        }
        let abs = tenths.unsigned_abs();
        self.push_u32(abs / 10);
        self.push_byte(b'.');
        self.push_byte(b'0' + (abs % 10) as u8);
    }

    pub(super) fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}
