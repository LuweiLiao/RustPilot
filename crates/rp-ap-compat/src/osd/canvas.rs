//! OSD 遥测输入、画布与 HUD 渲染。

use super::text::{clamp_i32, clip_ascii, round_i32, sanitize_f32, FixedLine};
use super::{
    encode_dp_clear_screen, encode_dp_draw_screen, encode_dp_heartbeat, encode_dp_options,
    encode_dp_release, encode_dp_write_string, DP_ATTR_BLINK, DP_ATTR_NORMAL, OSD_DEFAULT_COLS,
    OSD_DEFAULT_ROWS,
};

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
