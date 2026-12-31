//! 纯 `no_std` MSP DisplayPort OSD 渲染器（零堆分配，兼容 DJI O3 / Walksnail / HDZero）。
//!
//! 编码标准 MSP v1 帧（`$M< <len> <cmd=182> <payload...> <xor_crc>`）用于 `MSP_DISPLAYPORT (182)`，
//! 支持全部核心子命令：
//! - `HEARTBEAT (0)`
//! - `RELEASE (1)`
//! - `CLEAR_SCREEN (2)`
//! - `WRITE_STRING (3, row, col, attr, text)`
//! - `DRAW_SCREEN (4)`
//! - `OPTIONS (5, font, mode)`

/// MSP v1 帧魔数前导（飞控发往图传/OSD 端）
pub const MSP_V1_HEADER: [u8; 3] = *b"$M<";

/// MSP DisplayPort 指令 ID（Betaflight / ArduPilot / DJI O3 / Walksnail / HDZero）
pub const MSP_DISPLAYPORT: u8 = 182;

/// DisplayPort 子命令码
pub const DP_SUBCMD_HEARTBEAT: u8 = 0;
pub const DP_SUBCMD_RELEASE: u8 = 1;
pub const DP_SUBCMD_CLEAR_SCREEN: u8 = 2;
pub const DP_SUBCMD_WRITE_STRING: u8 = 3;
pub const DP_SUBCMD_DRAW_SCREEN: u8 = 4;
pub const DP_SUBCMD_OPTIONS: u8 = 5;

/// 默认兼容画布尺寸（30 列 x 16 行，兼容 SD 与 HD DisplayPort 眼镜）
pub const OSD_DEFAULT_COLS: u8 = 30;
pub const OSD_DEFAULT_ROWS: u8 = 16;

/// `OPTIONS` 模式常量
pub const DP_OPTION_SD_30X16: u8 = 0;
pub const DP_OPTION_HD_50X18: u8 = 1;
pub const DP_OPTION_HD_30X16: u8 = 2;
pub const DP_OPTION_HD_60X22: u8 = 3;

/// DisplayPort 字符串属性标志
pub const DP_ATTR_NORMAL: u8 = 0;
pub const DP_ATTR_BLINK: u8 = 1 << 7;

/// OSD 渲染所需的轻量遥测快照（零堆分配）
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct OsdTelemetry<'a> {
    pub armed: bool,
    pub mode_name: &'a str,
    pub voltage_v: f32,
    pub current_a: f32,
    pub alt_m: f32,
    pub groundspeed_mps: f32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub gps_sats: u8,
    pub rssi_pct: u8,
    pub warning: Option<&'a str>,
}

impl Default for OsdTelemetry<'static> {
    fn default() -> Self {
        Self {
            armed: false,
            mode_name: "STABILIZE",
            voltage_v: 0.0,
            current_a: 0.0,
            alt_m: 0.0,
            groundspeed_mps: 0.0,
            roll_deg: 0.0,
            pitch_deg: 0.0,
            gps_sats: 0,
            rssi_pct: 0,
            warning: None,
        }
    }
}

/// 计算 MSP v1 XOR 校验字节：`len ^ cmd ^ payload[0] ^ ... ^ payload[len - 1]`
#[inline]
pub fn msp_v1_checksum(cmd: u8, payload: &[u8]) -> u8 {
    let mut crc = (payload.len() as u8) ^ cmd;
    for &b in payload {
        crc ^= b;
    }
    crc
}

/// 编码单条标准 MSP v1 帧：`$M< len cmd payload xor_crc`
pub fn encode_msp_v1_frame(cmd: u8, payload: &[u8], out: &mut [u8]) -> Option<usize> {
    if payload.len() > 255 {
        return None;
    }
    let total = 6 + payload.len();
    if out.len() < total {
        return None;
    }
    out[0..3].copy_from_slice(&MSP_V1_HEADER);
    out[3] = payload.len() as u8;
    out[4] = cmd;
    out[5..5 + payload.len()].copy_from_slice(payload);
    out[5 + payload.len()] = msp_v1_checksum(cmd, payload);
    Some(total)
}

/// 编码 `MSP_DISPLAYPORT::HEARTBEAT (0)`
pub fn encode_dp_heartbeat(out: &mut [u8]) -> Option<usize> {
    encode_msp_v1_frame(MSP_DISPLAYPORT, &[DP_SUBCMD_HEARTBEAT], out)
}

/// 编码 `MSP_DISPLAYPORT::RELEASE (1)`
pub fn encode_dp_release(out: &mut [u8]) -> Option<usize> {
    encode_msp_v1_frame(MSP_DISPLAYPORT, &[DP_SUBCMD_RELEASE], out)
}

/// 编码 `MSP_DISPLAYPORT::CLEAR_SCREEN (2)`
pub fn encode_dp_clear_screen(out: &mut [u8]) -> Option<usize> {
    encode_msp_v1_frame(MSP_DISPLAYPORT, &[DP_SUBCMD_CLEAR_SCREEN], out)
}

/// 编码 `MSP_DISPLAYPORT::DRAW_SCREEN (4)`
pub fn encode_dp_draw_screen(out: &mut [u8]) -> Option<usize> {
    encode_msp_v1_frame(MSP_DISPLAYPORT, &[DP_SUBCMD_DRAW_SCREEN], out)
}

/// 编码 `MSP_DISPLAYPORT::OPTIONS (5, font, mode)`
pub fn encode_dp_options(font_index: u8, mode: u8, out: &mut [u8]) -> Option<usize> {
    encode_msp_v1_frame(MSP_DISPLAYPORT, &[DP_SUBCMD_OPTIONS, font_index, mode], out)
}

/// 编码 `MSP_DISPLAYPORT::WRITE_STRING (3, row, col, attr, text)`
pub fn encode_dp_write_string(
    row: u8,
    col: u8,
    attr: u8,
    text: &str,
    out: &mut [u8],
) -> Option<usize> {
    let bytes = text.as_bytes();
    let payload_len = 4usize.checked_add(bytes.len())?;
    if payload_len > 255 {
        return None;
    }
    let total = 6 + payload_len;
    if out.len() < total {
        return None;
    }
    out[0..3].copy_from_slice(&MSP_V1_HEADER);
    out[3] = payload_len as u8;
    out[4] = MSP_DISPLAYPORT;
    out[5] = DP_SUBCMD_WRITE_STRING;
    out[6] = row;
    out[7] = col;
    out[8] = attr;
    out[9..9 + bytes.len()].copy_from_slice(bytes);
    let mut crc = (payload_len as u8) ^ MSP_DISPLAYPORT ^ DP_SUBCMD_WRITE_STRING ^ row ^ col ^ attr;
    for &b in bytes {
        crc ^= b;
    }
    out[9 + bytes.len()] = crc;
    Some(total)
}

/// 零堆分配流式 DisplayPort 画布编码器，将多条 MSP 帧顺序写入调用方 UART 发送缓冲
#[derive(Debug)]
pub struct OsdCanvas<'a> {
    out: &'a mut [u8],
    pos: usize,
    cols: u8,
    rows: u8,
}

impl<'a> OsdCanvas<'a> {
    /// 创建默认 30x16 兼容画布
    pub fn new(out: &'a mut [u8]) -> Self {
        Self::with_dimensions(out, OSD_DEFAULT_COLS, OSD_DEFAULT_ROWS)
    }

    /// 创建指定列数与行数的 DisplayPort 画布（如 HD 50x18）
    pub fn with_dimensions(out: &'a mut [u8], cols: u8, rows: u8) -> Self {
        Self {
            out,
            pos: 0,
            cols: cols.max(20),
            rows: rows.max(12),
        }
    }

    pub const fn cols(&self) -> u8 {
        self.cols
    }

    pub const fn rows(&self) -> u8 {
        self.rows
    }

    pub const fn len(&self) -> usize {
        self.pos
    }

    pub const fn is_empty(&self) -> bool {
        self.pos == 0
    }

    pub const fn remaining(&self) -> usize {
        self.out.len() - self.pos
    }

    pub const fn finish(self) -> usize {
        self.pos
    }

    pub fn heartbeat(&mut self) -> bool {
        if let Some(n) = encode_dp_heartbeat(&mut self.out[self.pos..]) {
            self.pos += n;
            true
        } else {
            false
        }
    }

    pub fn release(&mut self) -> bool {
        if let Some(n) = encode_dp_release(&mut self.out[self.pos..]) {
            self.pos += n;
            true
        } else {
            false
        }
    }

    pub fn clear_screen(&mut self) -> bool {
        if let Some(n) = encode_dp_clear_screen(&mut self.out[self.pos..]) {
            self.pos += n;
            true
        } else {
            false
        }
    }

    pub fn draw_screen(&mut self) -> bool {
        if let Some(n) = encode_dp_draw_screen(&mut self.out[self.pos..]) {
            self.pos += n;
            true
        } else {
            false
        }
    }

    pub fn options(&mut self, font_index: u8, mode: u8) -> bool {
        if let Some(n) = encode_dp_options(font_index, mode, &mut self.out[self.pos..]) {
            self.pos += n;
            true
        } else {
            false
        }
    }

    /// 写入文本，自动按画布边界截断列宽避免越界
    pub fn write_string(&mut self, row: u8, col: u8, attr: u8, text: &str) -> bool {
        if row >= self.rows || col >= self.cols || text.is_empty() {
            return false;
        }
        let max_chars = (self.cols - col) as usize;
        let clipped = clip_ascii(text, max_chars);
        if clipped.is_empty() {
            return false;
        }
        if let Some(n) = encode_dp_write_string(row, col, attr, clipped, &mut self.out[self.pos..])
        {
            self.pos += n;
            true
        } else {
            false
        }
    }

    /// 将完整飞行 HUD（顶栏状态、中心人工地平线、告警/解锁状态、底栏电参/高度/速度）渲染为 DisplayPort 字节序列
    pub fn render_hud(&mut self, telem: &OsdTelemetry<'_>) -> usize {
        if !self.clear_screen() {
            return self.pos;
        }

        // 1. 顶栏（Row 0）：模式 / 卫星数 / RSSI
        let mut line = FixedLine::<48>::new();
        let mode_clipped = clip_ascii(telem.mode_name, 9);
        if mode_clipped.is_empty() {
            line.push_str("MANUAL");
        } else {
            line.push_str(mode_clipped);
        }
        while line.len < 10 {
            line.push_byte(b' ');
        }
        line.push_str("SAT");
        line.push_u32_pad2(telem.gps_sats as u32);
        line.push_str(" RSSI");
        let rssi = telem.rssi_pct.min(100);
        line.push_u32(rssi as u32);
        line.push_byte(b'%');
        self.write_string(0, 1, DP_ATTR_NORMAL, line.as_str());

        // 2. 中心人工地平线（根据俯仰/横滚角偏移三点地平线指示与机头准星）
        let center_row = self.rows / 2;
        let center_col = self.cols / 2;
        let pitch = sanitize_f32(telem.pitch_deg);
        let roll = sanitize_f32(telem.roll_deg);

        // 俯仰偏移：机头上仰 -> 地平线下移（约每 12° 移动 1 行，限幅 ±2 行）
        let pitch_shift = clamp_i32(round_i32(pitch / 12.0), -2, 2);
        // 横滚倾角：右倾 -> 左侧地平线下沉、右侧上抬（限幅 ±2 行）
        let roll_shift = clamp_i32(round_i32(roll / 20.0), -2, 2);

        let min_h_row = 3i32;
        let max_h_row = (self.rows as i32) - 5;
        let base_row = clamp_i32(center_row as i32 + pitch_shift, min_h_row, max_h_row);
        let left_row = clamp_i32(base_row + roll_shift, min_h_row, max_h_row) as u8;
        let right_row = clamp_i32(base_row - roll_shift, min_h_row, max_h_row) as u8;
        let tick = if roll > 18.0 {
            "\\-"
        } else if roll < -18.0 {
            "-/"
        } else {
            "--"
        };

        let left_col = center_col.saturating_sub(6);
        let right_col = center_col.saturating_add(4);
        self.write_string(left_row, left_col, DP_ATTR_NORMAL, tick);
        self.write_string(
            center_row,
            center_col.saturating_sub(1),
            DP_ATTR_NORMAL,
            "-+-",
        );
        self.write_string(right_row, right_col, DP_ATTR_NORMAL, tick);

        // 紧凑俯仰/横滚角数值显示
        let mut att = FixedLine::<24>::new();
        att.push_byte(b'P');
        att.push_signed_int(round_i32(pitch));
        att.push_str(" R");
        att.push_signed_int(round_i32(roll));
        let att_row = center_row
            .saturating_add(3)
            .min(self.rows.saturating_sub(4));
        let att_col = center_col.saturating_sub((att.len as u8) / 2);
        self.write_string(att_row, att_col, DP_ATTR_NORMAL, att.as_str());

        // 3. 告警 / 解锁状态栏（倒数第 3 行居中）
        let warn_row = self.rows.saturating_sub(3);
        if let Some(warn) = telem.warning.filter(|w| !w.is_empty()) {
            let clipped = clip_ascii(warn, (self.cols as usize).saturating_sub(2));
            let col = self.cols.saturating_sub(clipped.len() as u8) / 2;
            self.write_string(warn_row, col, DP_ATTR_BLINK, clipped);
        } else if !telem.armed {
            let msg = "DISARMED";
            let col = self.cols.saturating_sub(msg.len() as u8) / 2;
            self.write_string(warn_row, col, DP_ATTR_NORMAL, msg);
        } else {
            let msg = "ARMED";
            let col = self.cols.saturating_sub(msg.len() as u8) / 2;
            self.write_string(warn_row, col, DP_ATTR_NORMAL, msg);
        }

        // 4. 底栏（倒数第 2 行）：电压 / 电流 / 高度 / 地速
        let mut bottom = FixedLine::<48>::new();
        bottom.push_fixed1(telem.voltage_v.max(0.0));
        bottom.push_str("V ");
        bottom.push_fixed1(telem.current_a.max(0.0));
        bottom.push_str("A H");
        bottom.push_fixed1(telem.alt_m);
        bottom.push_str("M S");
        bottom.push_fixed1(telem.groundspeed_mps.max(0.0));
        let bottom_row = self.rows.saturating_sub(2);
        self.write_string(bottom_row, 1, DP_ATTR_NORMAL, bottom.as_str());

        // 5. 提交刷屏
        self.draw_screen();
        self.pos
    }
}

/// 一步将 [`OsdTelemetry`] 渲染为完整 MSP DisplayPort 字节流（`CLEAR` + HUD 文本 + `DRAW`），
/// 返回写入 `out` 的总字节数，可直接通过 UART DMA 发往 DJI O3 / Walksnail / HDZero 眼镜。
pub fn render_displayport_frame(telem: &OsdTelemetry<'_>, out: &mut [u8]) -> usize {
    let mut canvas = OsdCanvas::new(out);
    canvas.render_hud(telem)
}

// ============================================================================
// 零 Flash 开销定长整数/定点 ASCII 格式化工具（避免拉入 core::fmt::float 表）
// ============================================================================

fn sanitize_f32(v: f32) -> f32 {
    if v.is_finite() {
        v
    } else {
        0.0
    }
}

fn round_i32(v: f32) -> i32 {
    let s = sanitize_f32(v);
    let clamped = s.clamp(-9999.0, 9999.0);
    if clamped >= 0.0 {
        (clamped + 0.5) as i32
    } else {
        (clamped - 0.5) as i32
    }
}

fn clamp_i32(v: i32, lo: i32, hi: i32) -> i32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

fn clip_ascii(s: &str, max_bytes: usize) -> &str {
    let bytes = s.as_bytes();
    let mut n = bytes.len().min(max_bytes);
    while n > 0 && !s.is_char_boundary(n) {
        n -= 1;
    }
    &s[..n]
}

struct FixedLine<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> FixedLine<N> {
    const fn new() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
        }
    }

    fn push_byte(&mut self, b: u8) {
        if self.len < N {
            self.buf[self.len] = b;
            self.len += 1;
        }
    }

    fn push_str(&mut self, s: &str) {
        for &b in s.as_bytes() {
            self.push_byte(b);
        }
    }

    fn push_u32(&mut self, mut val: u32) {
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

    fn push_u32_pad2(&mut self, val: u32) {
        if val < 10 {
            self.push_byte(b'0');
        }
        self.push_u32(val);
    }

    fn push_signed_int(&mut self, val: i32) {
        if val < 0 {
            self.push_byte(b'-');
            self.push_u32(val.unsigned_abs());
        } else {
            self.push_byte(b'+');
            self.push_u32(val as u32);
        }
    }

    /// 格式化为 1 位小数（如 `22.8` / `-3.4`），无需 `core::fmt::float`
    fn push_fixed1(&mut self, val: f32) {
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

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 解析流中的每一条 MSP v1 帧并严格校验 `$M<` 帧头与 XOR 校验和
    fn parse_msp_stream(bytes: &[u8]) -> ([u8; 32], usize, [usize; 32], [usize; 32]) {
        let mut subcmds = [0u8; 32];
        let mut payload_starts = [0usize; 32];
        let mut payload_lens = [0usize; 32];
        let mut count = 0usize;
        let mut pos = 0usize;
        while pos < bytes.len() {
            assert!(pos + 6 <= bytes.len(), "truncated MSP frame at {pos}");
            assert_eq!(&bytes[pos..pos + 3], b"$M<", "bad MSP header at {pos}");
            let len = bytes[pos + 3] as usize;
            let cmd = bytes[pos + 4];
            assert_eq!(cmd, MSP_DISPLAYPORT);
            assert!(pos + 6 + len <= bytes.len(), "payload overflow at {pos}");
            let payload = &bytes[pos + 5..pos + 5 + len];
            let expected_crc = msp_v1_checksum(cmd, payload);
            assert_eq!(bytes[pos + 5 + len], expected_crc, "bad XOR CRC at {pos}");
            assert!(len >= 1);
            subcmds[count] = payload[0];
            payload_starts[count] = pos + 5;
            payload_lens[count] = len;
            count += 1;
            pos += 6 + len;
        }
        assert_eq!(pos, bytes.len());
        (subcmds, count, payload_starts, payload_lens)
    }

    #[test]
    fn individual_displayport_subcommands_have_exact_wire_bytes_and_xor_crc() {
        let mut buf = [0u8; 64];

        // 1 ^ 182 ^ 0 = 183 (0xB7)
        let n = encode_dp_heartbeat(&mut buf).unwrap();
        assert_eq!(&buf[..n], &[b'$', b'M', b'<', 1, 182, 0, 183]);

        // 1 ^ 182 ^ 1 = 182 (0xB6)
        let n = encode_dp_release(&mut buf).unwrap();
        assert_eq!(&buf[..n], &[b'$', b'M', b'<', 1, 182, 1, 182]);

        // 1 ^ 182 ^ 2 = 181 (0xB5)
        let n = encode_dp_clear_screen(&mut buf).unwrap();
        assert_eq!(&buf[..n], &[b'$', b'M', b'<', 1, 182, 2, 181]);

        // 1 ^ 182 ^ 4 = 179 (0xB3)
        let n = encode_dp_draw_screen(&mut buf).unwrap();
        assert_eq!(&buf[..n], &[b'$', b'M', b'<', 1, 182, 4, 179]);

        // 3 ^ 182 ^ 5 ^ 0 ^ 1 = 177 (0xB1)
        let n = encode_dp_options(0, DP_OPTION_HD_50X18, &mut buf).unwrap();
        assert_eq!(&buf[..n], &[b'$', b'M', b'<', 3, 182, 5, 0, 1, 177]);

        // 6 ^ 182 ^ 3 ^ 2 ^ 5 ^ 0 ^ b'O' ^ b'K' = 182
        let expected_crc = msp_v1_checksum(MSP_DISPLAYPORT, &[3, 2, 5, 0, b'O', b'K']);
        let n = encode_dp_write_string(2, 5, DP_ATTR_NORMAL, "OK", &mut buf).unwrap();
        assert_eq!(
            &buf[..n],
            &[
                b'$',
                b'M',
                b'<',
                6,
                182,
                3,
                2,
                5,
                0,
                b'O',
                b'K',
                expected_crc
            ]
        );
    }

    #[test]
    fn osd_canvas_hd_options_heartbeat_and_release_stream_validly() {
        let mut buf = [0u8; 512];
        let mut canvas = OsdCanvas::with_dimensions(&mut buf, 50, 18);
        assert_eq!((canvas.cols(), canvas.rows()), (50, 18));
        assert!(canvas.heartbeat());
        assert!(canvas.options(0, DP_OPTION_HD_50X18));
        canvas.render_hud(&OsdTelemetry {
            armed: true,
            mode_name: "AUTO",
            voltage_v: 24.1,
            current_a: 9.8,
            alt_m: 120.0,
            groundspeed_mps: 12.5,
            roll_deg: 22.0,
            pitch_deg: -14.0,
            gps_sats: 18,
            rssi_pct: 99,
            warning: None,
        });
        assert!(canvas.release());
        let total = canvas.finish();
        let (subcmds, count, _, _) = parse_msp_stream(&buf[..total]);
        assert_eq!(subcmds[0], DP_SUBCMD_HEARTBEAT);
        assert_eq!(subcmds[1], DP_SUBCMD_OPTIONS);
        assert_eq!(subcmds[2], DP_SUBCMD_CLEAR_SCREEN);
        assert_eq!(subcmds[count - 2], DP_SUBCMD_DRAW_SCREEN);
        assert_eq!(subcmds[count - 1], DP_SUBCMD_RELEASE);
    }

    #[test]
    fn render_displayport_frame_emits_valid_hud_sequence() {
        let telem = OsdTelemetry {
            armed: true,
            mode_name: "LOITER",
            voltage_v: 22.8,
            current_a: 14.3,
            alt_m: 35.6,
            groundspeed_mps: 7.4,
            roll_deg: -12.4,
            pitch_deg: 5.2,
            gps_sats: 14,
            rssi_pct: 92,
            warning: Some("LOW BATT"),
        };

        let mut tx = [0u8; 512];
        let n = render_displayport_frame(&telem, &mut tx);
        assert!(n > 80 && n < 256, "unexpected OSD frame size: {n}");

        let (subcmds, count, starts, lens) = parse_msp_stream(&tx[..n]);
        assert!(count >= 7);
        assert_eq!(subcmds[0], DP_SUBCMD_CLEAR_SCREEN);
        assert_eq!(subcmds[count - 1], DP_SUBCMD_DRAW_SCREEN);

        // 检查各关键遥测字段均出现在 WRITE_STRING 帧中
        let mut saw_top = false;
        let mut saw_warning = false;
        let mut saw_bottom = false;
        let mut saw_att = false;
        for i in 1..count - 1 {
            assert_eq!(subcmds[i], DP_SUBCMD_WRITE_STRING);
            let payload = &tx[starts[i]..starts[i] + lens[i]];
            let row = payload[1];
            let attr = payload[3];
            let text = core::str::from_utf8(&payload[4..]).unwrap();
            if row == 0 && text.contains("LOITER") && text.contains("SAT14") && text.contains("92%")
            {
                saw_top = true;
            }
            if text.contains("LOW BATT") && attr == DP_ATTR_BLINK {
                saw_warning = true;
            }
            if text.contains("22.8V")
                && text.contains("14.3A")
                && text.contains("H35.6M")
                && text.contains("S7.4")
            {
                saw_bottom = true;
            }
            if text.contains("P+5") && text.contains("R-12") {
                saw_att = true;
            }
        }
        assert!(saw_top, "missing top status bar");
        assert!(saw_warning, "missing blinking warning banner");
        assert!(saw_bottom, "missing bottom telemetry bar");
        assert!(saw_att, "missing pitch/roll indicator");
    }

    #[test]
    fn render_handles_disarmed_nan_and_small_buffer_without_panic() {
        let telem = OsdTelemetry {
            armed: false,
            mode_name: "STABILIZE",
            voltage_v: f32::NAN,
            current_a: -1.0,
            alt_m: f32::INFINITY,
            groundspeed_mps: f32::NEG_INFINITY,
            roll_deg: f32::NAN,
            pitch_deg: 25.0,
            gps_sats: 0,
            rssi_pct: 150,
            warning: None,
        };

        let mut tx = [0u8; 320];
        let n = render_displayport_frame(&telem, &mut tx);
        let (subcmds, count, starts, lens) = parse_msp_stream(&tx[..n]);
        assert_eq!(subcmds[0], DP_SUBCMD_CLEAR_SCREEN);
        assert_eq!(subcmds[count - 1], DP_SUBCMD_DRAW_SCREEN);
        let mut saw_disarmed = false;
        for i in 1..count - 1 {
            let text = core::str::from_utf8(&tx[starts[i] + 4..starts[i] + lens[i]]).unwrap();
            if text == "DISARMED" {
                saw_disarmed = true;
            }
        }
        assert!(saw_disarmed);

        // 极小缓冲区安全截断且所有已写入帧均保持完整与合法 CRC
        let mut tiny = [0u8; 50];
        let n_tiny = render_displayport_frame(&telem, &mut tiny);
        assert!(n_tiny <= tiny.len());
        let (_, tiny_cnt, _, _) = parse_msp_stream(&tiny[..n_tiny]);
        assert!(tiny_cnt >= 1);
    }
}
