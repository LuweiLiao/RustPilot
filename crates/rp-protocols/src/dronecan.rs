//! 纯 `no_std` DroneCAN / UAVCAN v0 协议栈（零堆分配、零 `unsafe`）。
//!
//! 严格对齐 UAVCAN v0 / DroneCAN 官方规范（与 `libcanard` 线级兼容）：
//! - 29-bit CAN 扩展帧 ID 编解码（Message / Service）
//! - 尾字节分帧协议（`SOT / EOT / TOGGLE / transfer_id`）与 `CRC-16/CCITT-FALSE`（`0x1021`，初值 `0xFFFF`，支持 `data_type_signature` 种子）
//! - 静态多帧接收重组器 [`TransferReassembler`] 与多帧发送拆分器 [`TransferEncoder`]
//! - 纯 `no_std` IEEE 754 binary16 编解码（[`f16_to_f32`] / [`f32_to_f16`]）
//! - [`DroneCanNode`] 实现 [`CanDeviceProtocol`]：
//!   - 周期发射 1 Hz `uavcan.protocol.NodeStatus`（DTID `341`）
//!   - 编码 `uavcan.equipment.esc.RawCommand`（DTID `1030`，最多 8 路 14-bit 有符号油门）
//!   - 解码 `uavcan.equipment.gnss.Fix2`（`1063`）、`uavcan.equipment.ahrs.MagneticFieldStrength`（`1001`）、
//!     `uavcan.equipment.air_data.StaticPressure`（`1028`）、`uavcan.equipment.power.BatteryInfo`（`1092`）、
//!     `uavcan.protocol.dynamic_node_id.Allocation`（`1`）

use rp_bus::{EventRing, TimestampUs};
use rp_pal::CanFrame;

use crate::CanDeviceProtocol;

// ============================================================================
// 官方 DroneCAN / UAVCAN v0 Data Type ID 与 64-bit Data Type Signature
// ============================================================================

pub const DTID_DYNAMIC_NODE_ID_ALLOCATION: u16 = 1;
pub const SIG_DYNAMIC_NODE_ID_ALLOCATION: u64 = 0x0B2A_8126_20A1_1D40;

pub const DTID_NODE_STATUS: u16 = 341;
pub const SIG_NODE_STATUS: u64 = 0x0F08_68D0_C1A7_C6F1;

pub const DTID_MAGNETIC_FIELD_STRENGTH: u16 = 1001;
pub const SIG_MAGNETIC_FIELD_STRENGTH: u64 = 0xE2A7_D4A9_460B_C2F2;

pub const DTID_STATIC_PRESSURE: u16 = 1028;
pub const SIG_STATIC_PRESSURE: u64 = 0xCDC7_C434_12BD_C89A;

pub const DTID_ESC_RAW_COMMAND: u16 = 1030;
pub const SIG_ESC_RAW_COMMAND: u64 = 0x217F_5C87_D7EC_951D;

pub const DTID_GNSS_FIX2: u16 = 1063;
pub const SIG_GNSS_FIX2: u64 = 0xCA41_E700_0F37_435F;

pub const DTID_BATTERY_INFO: u16 = 1092;
pub const SIG_BATTERY_INFO: u64 = 0x249C_2654_8A71_1966;

/// 多帧传输超时阈值（2 秒）
pub const TRANSFER_TIMEOUT_US: u64 = 2_000_000;

/// NodeStatus 1 Hz 广播周期（微秒）
pub const NODE_STATUS_PERIOD_US: u64 = 1_000_000;

// ============================================================================
// 29-bit CAN 扩展帧 ID 编解码
// ============================================================================

/// DroneCAN / UAVCAN v0 29-bit CAN 扩展标识符语义结构
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct CanId {
    /// 优先级 `0..=31`（0 最高）
    pub priority: u8,
    /// 数据类型 ID（Message 为 16-bit，Service 为 8-bit）
    pub data_type_id: u16,
    /// 源节点 ID（`0..=127`，`0` 表示匿名消息）
    pub source_node_id: u8,
    /// `true` 表示 Service 帧，`false` 表示 Message 广播帧
    pub service_not_msg: bool,
    /// 目标节点 ID（仅 Service 帧有效，`1..=127`）
    pub dest_node_id: u8,
    /// `true` 表示 Service Request，`false` 表示 Service Response（仅 Service 帧有效）
    pub request_not_response: bool,
}

impl CanId {
    pub const fn message(priority: u8, data_type_id: u16, source_node_id: u8) -> Self {
        Self {
            priority: priority & 0x1F,
            data_type_id,
            source_node_id: source_node_id & 0x7F,
            service_not_msg: false,
            dest_node_id: 0,
            request_not_response: false,
        }
    }

    pub const fn service(
        priority: u8,
        service_type_id: u8,
        request_not_response: bool,
        dest_node_id: u8,
        source_node_id: u8,
    ) -> Self {
        Self {
            priority: priority & 0x1F,
            data_type_id: service_type_id as u16,
            source_node_id: source_node_id & 0x7F,
            service_not_msg: true,
            dest_node_id: dest_node_id & 0x7F,
            request_not_response,
        }
    }

    /// 编码为 29-bit CAN 扩展标识符
    pub const fn encode(self) -> u32 {
        let prio = ((self.priority & 0x1F) as u32) << 24;
        let src = (self.source_node_id & 0x7F) as u32;
        if self.service_not_msg {
            let dtid = ((self.data_type_id & 0xFF) as u32) << 16;
            let req = (self.request_not_response as u32) << 15;
            let dst = ((self.dest_node_id & 0x7F) as u32) << 8;
            prio | dtid | req | dst | (1 << 7) | src
        } else {
            let dtid = (self.data_type_id as u32) << 8;
            prio | dtid | src
        }
    }

    /// 从 29-bit CAN 扩展标识符解码
    pub const fn decode(raw: u32) -> Self {
        let priority = ((raw >> 24) & 0x1F) as u8;
        let service_not_msg = ((raw >> 7) & 0x01) != 0;
        let source_node_id = (raw & 0x7F) as u8;
        if service_not_msg {
            Self {
                priority,
                data_type_id: ((raw >> 16) & 0xFF) as u16,
                source_node_id,
                service_not_msg: true,
                dest_node_id: ((raw >> 8) & 0x7F) as u8,
                request_not_response: ((raw >> 15) & 0x01) != 0,
            }
        } else {
            Self {
                priority,
                data_type_id: ((raw >> 8) & 0xFFFF) as u16,
                source_node_id,
                service_not_msg: false,
                dest_node_id: 0,
                request_not_response: false,
            }
        }
    }
}

// ============================================================================
// 尾字节（Tail Byte）与 CRC-16/CCITT-FALSE
// ============================================================================

/// UAVCAN v0 帧尾控制字节
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct TailByte {
    pub sot: bool,
    pub eot: bool,
    pub toggle: bool,
    pub transfer_id: u8,
}

impl TailByte {
    pub const fn encode(self) -> u8 {
        ((self.sot as u8) << 7)
            | ((self.eot as u8) << 6)
            | ((self.toggle as u8) << 5)
            | (self.transfer_id & 0x1F)
    }

    pub const fn decode(raw: u8) -> Self {
        Self {
            sot: (raw & 0x80) != 0,
            eot: (raw & 0x40) != 0,
            toggle: (raw & 0x20) != 0,
            transfer_id: raw & 0x1F,
        }
    }
}

/// 增量计算 `CRC-16/CCITT-FALSE`（多项式 `0x1021`，初值 `0xFFFF`，MSB-first，无反转）
pub fn crc16_ccitt_false_update(mut crc: u16, data: &[u8]) -> u16 {
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// 计算带 `data_type_signature` 种子（小端 8 字节）的 DroneCAN 多帧传输校验和
pub fn transfer_crc16(data_type_signature: u64, payload: &[u8]) -> u16 {
    let seeded = crc16_ccitt_false_update(0xFFFF, &data_type_signature.to_le_bytes());
    crc16_ccitt_false_update(seeded, payload)
}

// ============================================================================
// 纯 no_std IEEE 754 binary16 (float16) 转换
// ============================================================================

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

// ============================================================================
// UAVCAN v0 DSDL 位流标量编解码（与 libcanard 逐位一致）
// ============================================================================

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

// ============================================================================
// 多帧 RX 重组器与 TX 拆分器
// ============================================================================

/// 单流静态多帧传输重组器（零堆分配，支持单帧与多帧 CRC16 校验）
#[derive(Clone, Debug)]
pub struct TransferReassembler<const MAX_PAYLOAD: usize> {
    active: bool,
    expected_toggle: bool,
    transfer_id: u8,
    source_node_id: u8,
    data_type_id: u16,
    expected_crc: u16,
    last_rx_time: TimestampUs,
    len: usize,
    payload: [u8; MAX_PAYLOAD],
    crc_errors: u32,
    toggle_errors: u32,
    overflow_errors: u32,
}

impl<const MAX_PAYLOAD: usize> TransferReassembler<MAX_PAYLOAD> {
    pub const fn new() -> Self {
        Self {
            active: false,
            expected_toggle: false,
            transfer_id: 0,
            source_node_id: 0,
            data_type_id: 0,
            expected_crc: 0,
            last_rx_time: TimestampUs(0),
            len: 0,
            payload: [0u8; MAX_PAYLOAD],
            crc_errors: 0,
            toggle_errors: 0,
            overflow_errors: 0,
        }
    }

    #[inline]
    pub const fn crc_errors(&self) -> u32 {
        self.crc_errors
    }

    #[inline]
    pub const fn toggle_errors(&self) -> u32 {
        self.toggle_errors
    }

    #[inline]
    pub const fn overflow_errors(&self) -> u32 {
        self.overflow_errors
    }

    /// 喂入一帧经典 CAN 帧（1..=8 字节），当完整传输完成且通过 CRC16 校验时返回载荷切片
    pub fn feed_frame(&mut self, frame: &CanFrame, data_type_signature: u64) -> Option<&[u8]> {
        if !frame.extended || frame.len == 0 || frame.len > 8 {
            return None;
        }
        let frame_len = frame.len as usize;
        let tail = TailByte::decode(frame.data[frame_len - 1]);
        let can_id = CanId::decode(frame.id);
        let body_len = frame_len - 1;

        // 1) 单帧传输（SOT=1, EOT=1, TOGGLE=0，无 CRC16）
        if tail.sot && tail.eot {
            if tail.toggle || body_len > MAX_PAYLOAD {
                if body_len > MAX_PAYLOAD {
                    self.overflow_errors = self.overflow_errors.saturating_add(1);
                } else {
                    self.toggle_errors = self.toggle_errors.saturating_add(1);
                }
                self.active = false;
                return None;
            }
            self.payload[..body_len].copy_from_slice(&frame.data[..body_len]);
            self.len = body_len;
            self.active = false;
            self.source_node_id = can_id.source_node_id;
            self.data_type_id = can_id.data_type_id;
            self.transfer_id = tail.transfer_id;
            self.last_rx_time = frame.timestamp;
            return Some(&self.payload[..self.len]);
        }

        // 2) 多帧传输首帧（SOT=1, EOT=0, TOGGLE=0，前 2 字节为小端 CRC16）
        if tail.sot {
            if tail.toggle || body_len < 2 {
                self.toggle_errors = self.toggle_errors.saturating_add(1);
                self.active = false;
                return None;
            }
            let first_data_len = body_len - 2;
            if first_data_len > MAX_PAYLOAD {
                self.overflow_errors = self.overflow_errors.saturating_add(1);
                self.active = false;
                return None;
            }
            self.expected_crc = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            self.payload[..first_data_len].copy_from_slice(&frame.data[2..2 + first_data_len]);
            self.len = first_data_len;
            self.active = true;
            self.expected_toggle = true;
            self.transfer_id = tail.transfer_id;
            self.source_node_id = can_id.source_node_id;
            self.data_type_id = can_id.data_type_id;
            self.last_rx_time = frame.timestamp;
            return None;
        }

        // 3) 多帧后续帧（SOT=0）
        if !self.active {
            return None;
        }
        if frame.timestamp.saturating_sub(self.last_rx_time) > TRANSFER_TIMEOUT_US {
            self.active = false;
            return None;
        }
        if can_id.source_node_id != self.source_node_id
            || can_id.data_type_id != self.data_type_id
            || tail.transfer_id != self.transfer_id
        {
            return None;
        }
        if tail.toggle != self.expected_toggle {
            self.toggle_errors = self.toggle_errors.saturating_add(1);
            self.active = false;
            return None;
        }
        if self.len + body_len > MAX_PAYLOAD {
            self.overflow_errors = self.overflow_errors.saturating_add(1);
            self.active = false;
            return None;
        }

        self.payload[self.len..self.len + body_len].copy_from_slice(&frame.data[..body_len]);
        self.len += body_len;
        self.expected_toggle = !self.expected_toggle;
        self.last_rx_time = frame.timestamp;

        if tail.eot {
            self.active = false;
            let calc_crc = transfer_crc16(data_type_signature, &self.payload[..self.len]);
            if calc_crc == self.expected_crc {
                return Some(&self.payload[..self.len]);
            }
            self.crc_errors = self.crc_errors.saturating_add(1);
        }
        None
    }
}

impl<const MAX_PAYLOAD: usize> Default for TransferReassembler<MAX_PAYLOAD> {
    fn default() -> Self {
        Self::new()
    }
}

/// DroneCAN 多帧发送拆分器（自动管理 5-bit `transfer_id` 滚动）
#[derive(Copy, Clone, Debug, Default)]
pub struct TransferEncoder {
    next_transfer_id: u8,
}

impl TransferEncoder {
    pub const fn new() -> Self {
        Self {
            next_transfer_id: 0,
        }
    }

    #[inline]
    pub const fn next_transfer_id(&self) -> u8 {
        self.next_transfer_id
    }

    /// 将载荷编码为 1 帧或多帧经典 CAN 帧写入 `out`，并推进 `transfer_id`，返回写入帧数
    pub fn encode(
        &mut self,
        can_id: CanId,
        data_type_signature: u64,
        payload: &[u8],
        now: TimestampUs,
        out: &mut [CanFrame],
    ) -> Option<usize> {
        let tid = self.next_transfer_id & 0x1F;
        let count = encode_transfer_with_tid(can_id, data_type_signature, payload, tid, now, out)?;
        self.next_transfer_id = (tid + 1) & 0x1F;
        Some(count)
    }
}

/// 无状态传输分帧编码器（指定 `transfer_id`），返回写入 `out` 的 CAN 帧数量
pub fn encode_transfer_with_tid(
    can_id: CanId,
    data_type_signature: u64,
    payload: &[u8],
    transfer_id: u8,
    now: TimestampUs,
    out: &mut [CanFrame],
) -> Option<usize> {
    let raw_id = can_id.encode();
    let tid = transfer_id & 0x1F;

    // 单帧快速路径（<= 7 字节，无 CRC16）
    if payload.len() <= 7 {
        if out.is_empty() {
            return None;
        }
        let mut data = [0u8; 64];
        data[..payload.len()].copy_from_slice(payload);
        data[payload.len()] = TailByte {
            sot: true,
            eot: true,
            toggle: false,
            transfer_id: tid,
        }
        .encode();
        out[0] = CanFrame {
            id: raw_id,
            extended: true,
            fd: false,
            len: (payload.len() + 1) as u8,
            data,
            timestamp: now,
        };
        return Some(1);
    }

    // 多帧路径：首帧带 2 字节 LE CRC16 + 5 字节载荷，后续每帧最多 7 字节载荷
    let total_stream_bytes = payload.len() + 2;
    let total_frames = total_stream_bytes.div_ceil(7);
    if out.len() < total_frames {
        return None;
    }

    let crc = transfer_crc16(data_type_signature, payload).to_le_bytes();
    let mut offset = 0usize;
    let mut frame_idx = 0usize;
    let mut toggle = false;

    while frame_idx < total_frames {
        let mut data = [0u8; 64];
        let mut written = 0usize;
        if frame_idx == 0 {
            data[0] = crc[0];
            data[1] = crc[1];
            written = 2;
            let take = (payload.len() - offset).min(5);
            data[2..2 + take].copy_from_slice(&payload[offset..offset + take]);
            offset += take;
            written += take;
        } else {
            let take = (payload.len() - offset).min(7);
            data[..take].copy_from_slice(&payload[offset..offset + take]);
            offset += take;
            written += take;
        }

        let sot = frame_idx == 0;
        let eot = frame_idx + 1 == total_frames;
        data[written] = TailByte {
            sot,
            eot,
            toggle,
            transfer_id: tid,
        }
        .encode();

        out[frame_idx] = CanFrame {
            id: raw_id,
            extended: true,
            fd: false,
            len: (written + 1) as u8,
            data,
            timestamp: now,
        };

        toggle = !toggle;
        frame_idx += 1;
    }

    Some(total_frames)
}

// ============================================================================
// 标准 DroneCAN 消息结构体与 DSDL 编解码器
// ============================================================================

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum NodeHealth {
    #[default]
    Ok = 0,
    Warning = 1,
    Error = 2,
    Critical = 3,
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum NodeMode {
    #[default]
    Operational = 0,
    Initialization = 1,
    Maintenance = 2,
    SoftwareUpdate = 3,
    Offline = 7,
}

/// `uavcan.protocol.NodeStatus`（DTID `341`，7 字节载荷）
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct NodeStatus {
    pub uptime_sec: u32,
    pub health: NodeHealth,
    pub mode: NodeMode,
    pub sub_mode: u8,
    pub vendor_specific_status_code: u16,
}

impl NodeStatus {
    pub fn encode(&self) -> [u8; 7] {
        let mut buf = [0u8; 7];
        dsdl_encode_scalar(&mut buf, 0, 32, self.uptime_sec as u64);
        dsdl_encode_scalar(&mut buf, 32, 2, (self.health as u8) as u64);
        dsdl_encode_scalar(&mut buf, 34, 3, (self.mode as u8) as u64);
        dsdl_encode_scalar(&mut buf, 37, 3, (self.sub_mode & 0x07) as u64);
        dsdl_encode_scalar(&mut buf, 40, 16, self.vendor_specific_status_code as u64);
        buf
    }

    pub fn decode(payload: &[u8]) -> Option<Self> {
        if payload.len() < 7 {
            return None;
        }
        let uptime_sec = dsdl_decode_scalar(payload, 0, 32) as u32;
        let health = match dsdl_decode_scalar(payload, 32, 2) as u8 {
            0 => NodeHealth::Ok,
            1 => NodeHealth::Warning,
            2 => NodeHealth::Error,
            _ => NodeHealth::Critical,
        };
        let mode = match dsdl_decode_scalar(payload, 34, 3) as u8 {
            0 => NodeMode::Operational,
            1 => NodeMode::Initialization,
            2 => NodeMode::Maintenance,
            3 => NodeMode::SoftwareUpdate,
            _ => NodeMode::Offline,
        };
        let sub_mode = dsdl_decode_scalar(payload, 37, 3) as u8;
        let vendor_specific_status_code = dsdl_decode_scalar(payload, 40, 16) as u16;
        Some(Self {
            uptime_sec,
            health,
            mode,
            sub_mode,
            vendor_specific_status_code,
        })
    }
}

/// 编码 `uavcan.equipment.esc.RawCommand`（DTID `1030`，最多 8 路 14-bit 有符号油门 `[-8192..=8191]`）
///
/// 返回写入 `out` 的字节长度。
pub fn encode_esc_raw_command(commands: &[i16], out: &mut [u8; 14]) -> usize {
    let count = commands.len().min(8);
    if count == 0 {
        return 0;
    }
    *out = [0u8; 14];
    let mut i = 0usize;
    while i < count {
        let clamped = commands[i].clamp(-8192, 8191);
        let raw14 = (clamped as u16) & 0x3FFF;
        dsdl_encode_scalar(out, i * 14, 14, raw14 as u64);
        i += 1;
    }
    (count * 14).div_ceil(8)
}

/// 解码 `uavcan.equipment.esc.RawCommand` 载荷，最多返回 8 路有符号油门值及有效数量
pub fn decode_esc_raw_command(payload: &[u8]) -> ([i16; 8], usize) {
    let count = ((payload.len() * 8) / 14).min(8);
    let mut cmds = [0i16; 8];
    let mut i = 0usize;
    while i < count {
        let raw = dsdl_decode_scalar(payload, i * 14, 14);
        cmds[i] = sign_extend_i64(raw, 14) as i16;
        i += 1;
    }
    (cmds, count)
}

/// `uavcan.equipment.gnss.Fix2`（DTID `1063`）解码快照
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DroneCanGnssFix2 {
    pub rx_timestamp: TimestampUs,
    pub source_node_id: u8,
    pub gnss_timestamp_us: u64,
    pub gnss_time_standard: u8,
    pub num_leap_seconds: u8,
    /// 经度（1e-8 度）
    pub longitude_deg_1e8: i64,
    /// 纬度（1e-8 度）
    pub latitude_deg_1e8: i64,
    pub height_ellipsoid_mm: i32,
    pub height_msl_mm: i32,
    pub ned_velocity_mps: [f32; 3],
    pub sats_used: u8,
    /// 0=NO_FIX, 1=TIME_ONLY, 2=2D_FIX, 3=3D_FIX
    pub status: u8,
    pub mode: u8,
    pub sub_mode: u8,
    pub pdop: f32,
}

impl DroneCanGnssFix2 {
    /// 编码为官方 `Fix2` DSDL 载荷（无协方差/ECEF 尾部数组，固定 50 字节），便于测试与回环验证
    pub fn encode(&self, out: &mut [u8; 50]) -> usize {
        *out = [0u8; 50];
        dsdl_encode_scalar(out, 0, 56, self.rx_timestamp.as_u64() & 0x00FF_FFFF_FFFF_FFFF);
        dsdl_encode_scalar(out, 56, 56, self.gnss_timestamp_us & 0x00FF_FFFF_FFFF_FFFF);
        dsdl_encode_scalar(out, 112, 3, (self.gnss_time_standard & 0x07) as u64);
        // bits 115..128: void13
        dsdl_encode_scalar(out, 128, 8, self.num_leap_seconds as u64);
        dsdl_encode_scalar(out, 136, 37, (self.longitude_deg_1e8 as u64) & 0x1F_FFFF_FFFF);
        dsdl_encode_scalar(out, 173, 37, (self.latitude_deg_1e8 as u64) & 0x1F_FFFF_FFFF);
        dsdl_encode_scalar(out, 210, 27, (self.height_ellipsoid_mm as u64) & 0x07FF_FFFF);
        dsdl_encode_scalar(out, 237, 27, (self.height_msl_mm as u64) & 0x07FF_FFFF);
        dsdl_encode_scalar(out, 264, 32, self.ned_velocity_mps[0].to_bits() as u64);
        dsdl_encode_scalar(out, 296, 32, self.ned_velocity_mps[1].to_bits() as u64);
        dsdl_encode_scalar(out, 328, 32, self.ned_velocity_mps[2].to_bits() as u64);
        dsdl_encode_scalar(out, 360, 6, (self.sats_used & 0x3F) as u64);
        dsdl_encode_scalar(out, 366, 2, (self.status & 0x03) as u64);
        dsdl_encode_scalar(out, 368, 4, (self.mode & 0x0F) as u64);
        dsdl_encode_scalar(out, 372, 6, (self.sub_mode & 0x3F) as u64);
        // covariance len = 0 (6 bits at 378..384)
        dsdl_encode_scalar(out, 378, 6, 0);
        // pdop (float16 at bit 384..400 = bytes 48..50)
        dsdl_encode_scalar(out, 384, 16, f32_to_f16(self.pdop) as u64);
        50
    }

    pub fn decode(payload: &[u8], source_node_id: u8, rx_timestamp: TimestampUs) -> Option<Self> {
        // 最小载荷（无 covariance 与 ecef）：48 + 2 (pdop) = 50 字节
        if payload.len() < 50 {
            return None;
        }
        let gnss_timestamp_us = dsdl_decode_scalar(payload, 56, 56);
        let gnss_time_standard = dsdl_decode_scalar(payload, 112, 3) as u8;
        let num_leap_seconds = dsdl_decode_scalar(payload, 128, 8) as u8;
        let longitude_deg_1e8 = sign_extend_i64(dsdl_decode_scalar(payload, 136, 37), 37);
        let latitude_deg_1e8 = sign_extend_i64(dsdl_decode_scalar(payload, 173, 37), 37);
        let height_ellipsoid_mm = sign_extend_i64(dsdl_decode_scalar(payload, 210, 27), 27) as i32;
        let height_msl_mm = sign_extend_i64(dsdl_decode_scalar(payload, 237, 27), 27) as i32;
        let vn = f32::from_bits(dsdl_decode_scalar(payload, 264, 32) as u32);
        let ve = f32::from_bits(dsdl_decode_scalar(payload, 296, 32) as u32);
        let vd = f32::from_bits(dsdl_decode_scalar(payload, 328, 32) as u32);
        let sats_used = dsdl_decode_scalar(payload, 360, 6) as u8;
        let status = dsdl_decode_scalar(payload, 366, 2) as u8;
        let mode = dsdl_decode_scalar(payload, 368, 4) as u8;
        let sub_mode = dsdl_decode_scalar(payload, 372, 6) as u8;
        let cov_len = dsdl_decode_scalar(payload, 378, 6) as usize;
        let pdop_bit = 384 + cov_len * 16;
        if payload.len() * 8 < pdop_bit + 16 {
            return None;
        }
        let pdop = f16_to_f32(dsdl_decode_scalar(payload, pdop_bit, 16) as u16);

        Some(Self {
            rx_timestamp,
            source_node_id,
            gnss_timestamp_us,
            gnss_time_standard,
            num_leap_seconds,
            longitude_deg_1e8,
            latitude_deg_1e8,
            height_ellipsoid_mm,
            height_msl_mm,
            ned_velocity_mps: [vn, ve, vd],
            sats_used,
            status,
            mode,
            sub_mode,
            pdop,
        })
    }
}

/// `uavcan.equipment.ahrs.MagneticFieldStrength`（DTID `1001`，3× IEEE754 float16 -> Gauss / μT）
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DroneCanMag {
    pub rx_timestamp: TimestampUs,
    pub source_node_id: u8,
    /// 三轴磁场强度（Gauss）
    pub magnetic_field_ga: [f32; 3],
}

impl DroneCanMag {
    /// 转换为微特斯拉（μT，1 Gauss = 100 μT）
    #[inline]
    pub fn magnetic_field_ut(&self) -> [f32; 3] {
        [
            self.magnetic_field_ga[0] * 100.0,
            self.magnetic_field_ga[1] * 100.0,
            self.magnetic_field_ga[2] * 100.0,
        ]
    }

    pub fn encode_ga(ga: [f32; 3]) -> [u8; 6] {
        let mut buf = [0u8; 6];
        buf[0..2].copy_from_slice(&f32_to_f16(ga[0]).to_le_bytes());
        buf[2..4].copy_from_slice(&f32_to_f16(ga[1]).to_le_bytes());
        buf[4..6].copy_from_slice(&f32_to_f16(ga[2]).to_le_bytes());
        buf
    }

    pub fn decode(payload: &[u8], source_node_id: u8, rx_timestamp: TimestampUs) -> Option<Self> {
        if payload.len() < 6 {
            return None;
        }
        let gx = f16_to_f32(u16::from_le_bytes([payload[0], payload[1]]));
        let gy = f16_to_f32(u16::from_le_bytes([payload[2], payload[3]]));
        let gz = f16_to_f32(u16::from_le_bytes([payload[4], payload[5]]));
        Some(Self {
            rx_timestamp,
            source_node_id,
            magnetic_field_ga: [gx, gy, gz],
        })
    }
}

/// `uavcan.equipment.air_data.StaticPressure`（DTID `1028`，f32 Pa + f16 方差）
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DroneCanStaticPressure {
    pub rx_timestamp: TimestampUs,
    pub source_node_id: u8,
    pub static_pressure_pa: f32,
    pub static_pressure_variance: f32,
}

impl DroneCanStaticPressure {
    pub fn encode(pressure_pa: f32, variance: f32) -> [u8; 6] {
        let mut buf = [0u8; 6];
        buf[0..4].copy_from_slice(&pressure_pa.to_le_bytes());
        buf[4..6].copy_from_slice(&f32_to_f16(variance).to_le_bytes());
        buf
    }

    pub fn decode(payload: &[u8], source_node_id: u8, rx_timestamp: TimestampUs) -> Option<Self> {
        if payload.len() < 6 {
            return None;
        }
        let static_pressure_pa =
            f32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
        let static_pressure_variance = f16_to_f32(u16::from_le_bytes([payload[4], payload[5]]));
        Some(Self {
            rx_timestamp,
            source_node_id,
            static_pressure_pa,
            static_pressure_variance,
        })
    }
}

/// `uavcan.equipment.power.BatteryInfo`（DTID `1092`）解码快照
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct DroneCanBatteryInfo {
    pub rx_timestamp: TimestampUs,
    pub source_node_id: u8,
    pub temperature_k: f32,
    pub voltage_v: f32,
    pub current_a: f32,
    pub average_power_10sec_w: f32,
    pub remaining_capacity_wh: f32,
    pub full_charge_capacity_wh: f32,
    pub hours_to_full_charge: f32,
    pub status_flags: u16,
    pub state_of_health_pct: u8,
    pub remaining_pct: u8,
    pub state_of_charge_pct_stdev: u8,
    pub battery_id: u8,
    pub model_instance_id: u32,
}

impl DroneCanBatteryInfo {
    /// 编码为 23 字节 `BatteryInfo` DSDL 载荷（不含可选 `model_name`）
    pub fn encode(&self, out: &mut [u8; 23]) -> usize {
        *out = [0u8; 23];
        dsdl_encode_scalar(out, 0, 16, f32_to_f16(self.temperature_k) as u64);
        dsdl_encode_scalar(out, 16, 16, f32_to_f16(self.voltage_v) as u64);
        dsdl_encode_scalar(out, 32, 16, f32_to_f16(self.current_a) as u64);
        dsdl_encode_scalar(out, 48, 16, f32_to_f16(self.average_power_10sec_w) as u64);
        dsdl_encode_scalar(out, 64, 16, f32_to_f16(self.remaining_capacity_wh) as u64);
        dsdl_encode_scalar(out, 80, 16, f32_to_f16(self.full_charge_capacity_wh) as u64);
        dsdl_encode_scalar(out, 96, 16, f32_to_f16(self.hours_to_full_charge) as u64);
        dsdl_encode_scalar(out, 112, 11, (self.status_flags & 0x07FF) as u64);
        dsdl_encode_scalar(out, 123, 7, (self.state_of_health_pct & 0x7F) as u64);
        dsdl_encode_scalar(out, 130, 7, (self.remaining_pct & 0x7F) as u64);
        dsdl_encode_scalar(out, 137, 7, (self.state_of_charge_pct_stdev & 0x7F) as u64);
        dsdl_encode_scalar(out, 144, 8, self.battery_id as u64);
        dsdl_encode_scalar(out, 152, 32, self.model_instance_id as u64);
        23
    }

    pub fn decode(payload: &[u8], source_node_id: u8, rx_timestamp: TimestampUs) -> Option<Self> {
        if payload.len() < 23 {
            return None;
        }
        Some(Self {
            rx_timestamp,
            source_node_id,
            temperature_k: f16_to_f32(dsdl_decode_scalar(payload, 0, 16) as u16),
            voltage_v: f16_to_f32(dsdl_decode_scalar(payload, 16, 16) as u16),
            current_a: f16_to_f32(dsdl_decode_scalar(payload, 32, 16) as u16),
            average_power_10sec_w: f16_to_f32(dsdl_decode_scalar(payload, 48, 16) as u16),
            remaining_capacity_wh: f16_to_f32(dsdl_decode_scalar(payload, 64, 16) as u16),
            full_charge_capacity_wh: f16_to_f32(dsdl_decode_scalar(payload, 80, 16) as u16),
            hours_to_full_charge: f16_to_f32(dsdl_decode_scalar(payload, 96, 16) as u16),
            status_flags: dsdl_decode_scalar(payload, 112, 11) as u16,
            state_of_health_pct: dsdl_decode_scalar(payload, 123, 7) as u8,
            remaining_pct: dsdl_decode_scalar(payload, 130, 7) as u8,
            state_of_charge_pct_stdev: dsdl_decode_scalar(payload, 137, 7) as u8,
            battery_id: dsdl_decode_scalar(payload, 144, 8) as u8,
            model_instance_id: dsdl_decode_scalar(payload, 152, 32) as u32,
        })
    }
}

/// `uavcan.protocol.dynamic_node_id.Allocation`（DTID `1`）解码快照
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct DroneCanAllocation {
    pub rx_timestamp: TimestampUs,
    pub source_node_id: u8,
    pub allocated_node_id: u8,
    pub first_part_of_unique_id: bool,
    pub unique_id: [u8; 16],
    pub unique_id_len: u8,
}

impl DroneCanAllocation {
    pub fn encode(&self, out: &mut [u8; 17]) -> usize {
        let len = (self.unique_id_len as usize).min(16);
        out[0] = ((self.allocated_node_id & 0x7F) << 1) | (self.first_part_of_unique_id as u8);
        out[1..1 + len].copy_from_slice(&self.unique_id[..len]);
        1 + len
    }

    pub fn decode(payload: &[u8], source_node_id: u8, rx_timestamp: TimestampUs) -> Option<Self> {
        if payload.is_empty() {
            return None;
        }
        let allocated_node_id = (payload[0] >> 1) & 0x7F;
        let first_part_of_unique_id = (payload[0] & 0x01) != 0;
        let uid_len = (payload.len() - 1).min(16);
        let mut unique_id = [0u8; 16];
        unique_id[..uid_len].copy_from_slice(&payload[1..1 + uid_len]);
        Some(Self {
            rx_timestamp,
            source_node_id,
            allocated_node_id,
            first_part_of_unique_id,
            unique_id,
            unique_id_len: uid_len as u8,
        })
    }
}

// ============================================================================
// DroneCanNode（实现 CanDeviceProtocol）
// ============================================================================

/// 完整纯 `no_std` DroneCAN 飞控节点实现（零堆分配）
#[derive(Clone, Debug)]
pub struct DroneCanNode {
    node_id: u8,
    health: NodeHealth,
    mode: NodeMode,
    sub_mode: u8,
    vendor_status: u16,
    boot_time: Option<TimestampUs>,
    last_node_status_tx: Option<TimestampUs>,
    node_status_enc: TransferEncoder,
    esc_cmd_enc: TransferEncoder,
    tx_queue: EventRing<CanFrame, 32>,
    rx_fix2: TransferReassembler<128>,
    rx_mag: TransferReassembler<64>,
    rx_baro: TransferReassembler<16>,
    rx_batt: TransferReassembler<64>,
    rx_alloc: TransferReassembler<32>,
    last_fix2: Option<DroneCanGnssFix2>,
    last_mag: Option<DroneCanMag>,
    last_static_pressure: Option<DroneCanStaticPressure>,
    last_battery: Option<DroneCanBatteryInfo>,
    last_allocation: Option<DroneCanAllocation>,
    rx_frames: u32,
    tx_frames: u32,
}

impl DroneCanNode {
    pub fn new(node_id: u8) -> Self {
        Self {
            node_id: node_id.clamp(1, 127),
            health: NodeHealth::Ok,
            mode: NodeMode::Operational,
            sub_mode: 0,
            vendor_status: 0,
            boot_time: None,
            last_node_status_tx: None,
            node_status_enc: TransferEncoder::new(),
            esc_cmd_enc: TransferEncoder::new(),
            tx_queue: EventRing::new(),
            rx_fix2: TransferReassembler::new(),
            rx_mag: TransferReassembler::new(),
            rx_baro: TransferReassembler::new(),
            rx_batt: TransferReassembler::new(),
            rx_alloc: TransferReassembler::new(),
            last_fix2: None,
            last_mag: None,
            last_static_pressure: None,
            last_battery: None,
            last_allocation: None,
            rx_frames: 0,
            tx_frames: 0,
        }
    }

    #[inline]
    pub const fn node_id(&self) -> u8 {
        self.node_id
    }

    #[inline]
    pub fn set_health(&mut self, health: NodeHealth) {
        self.health = health;
    }

    #[inline]
    pub fn set_mode(&mut self, mode: NodeMode) {
        self.mode = mode;
    }

    #[inline]
    pub fn set_sub_mode(&mut self, sub_mode: u8) {
        self.sub_mode = sub_mode & 0x07;
    }

    #[inline]
    pub fn set_vendor_status(&mut self, code: u16) {
        self.vendor_status = code;
    }

    /// 将最多 8 路电调 14-bit 有符号指令（`-8192..=8191`）编码为 `esc.RawCommand (1030)` 并入队发送
    pub fn queue_esc_raw_command(&mut self, commands: &[i16], now: TimestampUs) -> usize {
        let mut payload = [0u8; 14];
        let payload_len = encode_esc_raw_command(commands, &mut payload);
        if payload_len == 0 {
            return 0;
        }
        let can_id = CanId::message(5, DTID_ESC_RAW_COMMAND, self.node_id);
        let mut frames = [CanFrame::default(); 4];
        let Some(n) = self.esc_cmd_enc.encode(
            can_id,
            SIG_ESC_RAW_COMMAND,
            &payload[..payload_len],
            now,
            &mut frames,
        ) else {
            return 0;
        };
        let mut pushed = 0usize;
        for f in &frames[..n] {
            if self.tx_queue.push(*f) {
                pushed += 1;
            }
        }
        pushed
    }

    #[inline]
    pub const fn last_fix2(&self) -> Option<DroneCanGnssFix2> {
        self.last_fix2
    }

    #[inline]
    pub const fn last_mag(&self) -> Option<DroneCanMag> {
        self.last_mag
    }

    #[inline]
    pub const fn last_static_pressure(&self) -> Option<DroneCanStaticPressure> {
        self.last_static_pressure
    }

    #[inline]
    pub const fn last_battery(&self) -> Option<DroneCanBatteryInfo> {
        self.last_battery
    }

    #[inline]
    pub const fn last_allocation(&self) -> Option<DroneCanAllocation> {
        self.last_allocation
    }

    #[inline]
    pub const fn rx_frames(&self) -> u32 {
        self.rx_frames
    }

    #[inline]
    pub const fn tx_frames(&self) -> u32 {
        self.tx_frames
    }

    #[inline]
    pub const fn tx_queue_len(&self) -> usize {
        self.tx_queue.len()
    }
}

impl Default for DroneCanNode {
    fn default() -> Self {
        Self::new(10)
    }
}

impl CanDeviceProtocol for DroneCanNode {
    fn on_rx_frame(&mut self, frame: &CanFrame) {
        if !frame.extended || frame.len == 0 || frame.len > 8 {
            return;
        }
        self.rx_frames = self.rx_frames.saturating_add(1);
        let id = CanId::decode(frame.id);
        if id.service_not_msg {
            return;
        }

        // 匿名消息（source_node_id == 0）的真实 DTID 仅占低 2 位（例如 dynamic_node_id.Allocation = 1）
        let effective_dtid = if id.source_node_id == 0 {
            id.data_type_id & 0x0003
        } else {
            id.data_type_id
        };

        match effective_dtid {
            DTID_GNSS_FIX2 => {
                if let Some(payload) = self.rx_fix2.feed_frame(frame, SIG_GNSS_FIX2) {
                    if let Some(fix) =
                        DroneCanGnssFix2::decode(payload, id.source_node_id, frame.timestamp)
                    {
                        self.last_fix2 = Some(fix);
                    }
                }
            }
            DTID_MAGNETIC_FIELD_STRENGTH => {
                if let Some(payload) = self.rx_mag.feed_frame(frame, SIG_MAGNETIC_FIELD_STRENGTH) {
                    if let Some(mag) =
                        DroneCanMag::decode(payload, id.source_node_id, frame.timestamp)
                    {
                        self.last_mag = Some(mag);
                    }
                }
            }
            DTID_STATIC_PRESSURE => {
                if let Some(payload) = self.rx_baro.feed_frame(frame, SIG_STATIC_PRESSURE) {
                    if let Some(baro) =
                        DroneCanStaticPressure::decode(payload, id.source_node_id, frame.timestamp)
                    {
                        self.last_static_pressure = Some(baro);
                    }
                }
            }
            DTID_BATTERY_INFO => {
                if let Some(payload) = self.rx_batt.feed_frame(frame, SIG_BATTERY_INFO) {
                    if let Some(batt) =
                        DroneCanBatteryInfo::decode(payload, id.source_node_id, frame.timestamp)
                    {
                        self.last_battery = Some(batt);
                    }
                }
            }
            DTID_DYNAMIC_NODE_ID_ALLOCATION => {
                if let Some(payload) = self
                    .rx_alloc
                    .feed_frame(frame, SIG_DYNAMIC_NODE_ID_ALLOCATION)
                {
                    if let Some(alloc) =
                        DroneCanAllocation::decode(payload, id.source_node_id, frame.timestamp)
                    {
                        self.last_allocation = Some(alloc);
                    }
                }
            }
            _ => {}
        }
    }

    fn next_tx_frame(&mut self, now: TimestampUs) -> Option<CanFrame> {
        let boot = *self.boot_time.get_or_insert(now);
        let due_status = match self.last_node_status_tx {
            None => true,
            Some(last) => now.saturating_sub(last) >= NODE_STATUS_PERIOD_US,
        };

        if due_status {
            let status = NodeStatus {
                uptime_sec: (now.saturating_sub(boot) / 1_000_000) as u32,
                health: self.health,
                mode: self.mode,
                sub_mode: self.sub_mode,
                vendor_specific_status_code: self.vendor_status,
            };
            let payload = status.encode();
            let can_id = CanId::message(16, DTID_NODE_STATUS, self.node_id);
            let mut frames = [CanFrame::default(); 1];
            if self
                .node_status_enc
                .encode(can_id, SIG_NODE_STATUS, &payload, now, &mut frames)
                == Some(1)
                && self.tx_queue.push(frames[0])
            {
                self.last_node_status_tx = Some(now);
            }
        }

        let frame = self.tx_queue.pop();
        if frame.is_some() {
            self.tx_frames = self.tx_frames.saturating_add(1);
        }
        frame
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn can_id_roundtrip_message_and_service() {
        let msg = CanId::message(12, DTID_GNSS_FIX2, 42);
        let raw_msg = msg.encode();
        assert_eq!(CanId::decode(raw_msg), msg);
        assert_eq!((raw_msg >> 29), 0);

        let srv = CanId::service(7, 1, true, 125, 10);
        let raw_srv = srv.encode();
        assert_eq!(CanId::decode(raw_srv), srv);
        assert!(CanId::decode(raw_srv).service_not_msg);
        assert!(CanId::decode(raw_srv).request_not_response);
    }

    #[test]
    fn crc16_ccitt_false_matches_standard_vector() {
        assert_eq!(crc16_ccitt_false_update(0xFFFF, b"123456789"), 0x29B1);
    }

    #[test]
    fn f16_f32_conversion_handles_normal_subnormal_and_specials() {
        for &v in &[0.0f32, -0.0, 1.0, -2.0, 0.5, 0.45, 22.25, 65504.0, -0.000_061_035_156] {
            let h = f32_to_f16(v);
            let back = f16_to_f32(h);
            let tol = (v.abs() * 1e-3).max(1e-6);
            assert!((back - v).abs() <= tol, "v={v}, h=0x{h:04X}, back={back}");
        }
        // 精确次正规数 2^-24 = 0x0001
        assert!((f16_to_f32(0x0001) - 5.960_464_5e-8).abs() < 1e-12);
        assert_eq!(f32_to_f16(f32::INFINITY), 0x7C00);
        assert_eq!(f32_to_f16(f32::NEG_INFINITY), 0xFC00);
        assert!(f16_to_f32(0x7C00).is_infinite());
        assert!(f16_to_f32(0x7E00).is_nan());
        assert!(f16_to_f32(f32_to_f16(f32::NAN)).is_nan());
    }

    #[test]
    fn transfer_single_and_multiframe_roundtrip_and_crc_check() {
        let mut enc = TransferEncoder::new();
        let mut rx = TransferReassembler::<64>::new();
        let id = CanId::message(8, DTID_ESC_RAW_COMMAND, 10);

        // 1) 单帧（5 字节）
        let mut frames = [CanFrame::default(); 8];
        let n1 = enc
            .encode(id, SIG_ESC_RAW_COMMAND, &[1, 2, 3, 4, 5], TimestampUs(100), &mut frames)
            .unwrap();
        assert_eq!(n1, 1);
        let out1 = rx.feed_frame(&frames[0], SIG_ESC_RAW_COMMAND).unwrap();
        assert_eq!(out1, &[1, 2, 3, 4, 5]);

        // 2) 多帧（19 字节 -> (19+2)/7 = 3 帧）
        let payload: [u8; 19] = [
            0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
        ];
        let n2 = enc
            .encode(id, SIG_ESC_RAW_COMMAND, &payload, TimestampUs(200), &mut frames)
            .unwrap();
        assert_eq!(n2, 3);
        assert!(rx.feed_frame(&frames[0], SIG_ESC_RAW_COMMAND).is_none());
        assert!(rx.feed_frame(&frames[1], SIG_ESC_RAW_COMMAND).is_none());
        let out2 = rx.feed_frame(&frames[2], SIG_ESC_RAW_COMMAND).unwrap();
        assert_eq!(out2, &payload);

        // 3) CRC 破坏必须拒收
        frames[1].data[2] ^= 0x80;
        assert!(rx.feed_frame(&frames[0], SIG_ESC_RAW_COMMAND).is_none());
        assert!(rx.feed_frame(&frames[1], SIG_ESC_RAW_COMMAND).is_none());
        assert!(rx.feed_frame(&frames[2], SIG_ESC_RAW_COMMAND).is_none());
        assert_eq!(rx.crc_errors(), 1);

        // 4) Toggle 位跳变错误必须拒收
        frames[1].data[2] ^= 0x80; // 恢复数据
        frames[1].data[(frames[1].len - 1) as usize] ^= 0x20; // 破坏 TOGGLE
        assert!(rx.feed_frame(&frames[0], SIG_ESC_RAW_COMMAND).is_none());
        assert!(rx.feed_frame(&frames[1], SIG_ESC_RAW_COMMAND).is_none());
        assert!(rx.feed_frame(&frames[2], SIG_ESC_RAW_COMMAND).is_none());
        assert_eq!(rx.toggle_errors(), 1);
    }

    #[test]
    fn dronecan_node_emits_nodestatus_and_esc_raw_command() {
        let mut node = DroneCanNode::new(11);
        node.set_health(NodeHealth::Ok);
        node.set_mode(NodeMode::Operational);
        node.set_vendor_status(0x1234);

        // 首次调用即发射 t=0 的 NodeStatus
        let f0 = node.next_tx_frame(TimestampUs(5_000_000)).expect("status frame 0");
        assert_eq!(CanId::decode(f0.id).data_type_id, DTID_NODE_STATUS);
        assert_eq!(f0.len, 8); // 7 bytes payload + 1 tail byte
        let st0 = NodeStatus::decode(&f0.data[..7]).unwrap();
        assert_eq!(st0.uptime_sec, 0);
        assert_eq!(st0.health, NodeHealth::Ok);
        assert_eq!(st0.mode, NodeMode::Operational);
        assert_eq!(st0.vendor_specific_status_code, 0x1234);

        // 未满 1 秒不再重复发射 NodeStatus
        assert!(node.next_tx_frame(TimestampUs(5_999_999)).is_none());

        // 满 1 秒发射 uptime=1 的 NodeStatus
        let f1 = node.next_tx_frame(TimestampUs(6_000_000)).expect("status frame 1");
        let st1 = NodeStatus::decode(&f1.data[..7]).unwrap();
        assert_eq!(st1.uptime_sec, 1);

        // 发送 8 路 ESC RawCommand（14 字节 -> 多帧传输）
        let cmds: [i16; 8] = [0, 1000, 4096, 8191, -1, -2048, -8192, 2500];
        let queued = node.queue_esc_raw_command(&cmds, TimestampUs(6_100_000));
        assert_eq!(queued, 3); // (14+2)/7 = 3 帧

        let mut rx = TransferReassembler::<32>::new();
        let mut decoded_payload = [0u8; 14];
        let mut got_len = 0;
        while let Some(f) = node.next_tx_frame(TimestampUs(6_100_000)) {
            if let Some(p) = rx.feed_frame(&f, SIG_ESC_RAW_COMMAND) {
                decoded_payload[..p.len()].copy_from_slice(p);
                got_len = p.len();
            }
        }
        assert_eq!(got_len, 14);
        let (back, cnt) = decode_esc_raw_command(&decoded_payload[..got_len]);
        assert_eq!(cnt, 8);
        assert_eq!(back, cmds);
    }

    #[test]
    fn dronecan_node_decodes_fix2_mag_baro_battery_and_allocation() {
        let mut node = DroneCanNode::new(10);
        let mut enc = TransferEncoder::new();
        let mut frames = [CanFrame::default(); 16];

        // 1) Fix2 (multi-frame 50 bytes)
        let fix_tx = DroneCanGnssFix2 {
            rx_timestamp: TimestampUs(1_000_000),
            source_node_id: 50,
            gnss_timestamp_us: 1_700_000_000_000_000,
            gnss_time_standard: 2,
            num_leap_seconds: 18,
            longitude_deg_1e8: 11_640_740_000,
            latitude_deg_1e8: 3_990_420_000,
            height_ellipsoid_mm: 68_000,
            height_msl_mm: 50_000,
            ned_velocity_mps: [10.5, -2.25, 0.5],
            sats_used: 18,
            status: 3,
            mode: 1,
            sub_mode: 0,
            pdop: 1.25,
        };
        let mut fix_buf = [0u8; 50];
        let fix_len = fix_tx.encode(&mut fix_buf);
        let n_fix = enc
            .encode(
                CanId::message(10, DTID_GNSS_FIX2, 50),
                SIG_GNSS_FIX2,
                &fix_buf[..fix_len],
                TimestampUs(1_000_000),
                &mut frames,
            )
            .unwrap();
        assert!(n_fix >= 8);
        for f in &frames[..n_fix] {
            node.on_rx_frame(f);
        }
        let fix_rx = node.last_fix2().expect("fix2 decoded");
        assert_eq!(fix_rx.source_node_id, 50);
        assert_eq!(fix_rx.latitude_deg_1e8, 3_990_420_000);
        assert_eq!(fix_rx.longitude_deg_1e8, 11_640_740_000);
        assert_eq!(fix_rx.height_msl_mm, 50_000);
        assert_eq!(fix_rx.sats_used, 18);
        assert_eq!(fix_rx.status, 3);
        assert!((fix_rx.ned_velocity_mps[0] - 10.5).abs() < 1e-4);
        assert!((fix_rx.pdop - 1.25).abs() < 1e-2);

        // 2) MagneticFieldStrength (6 bytes single frame)
        let mag_buf = DroneCanMag::encode_ga([0.25, -0.10, 0.45]);
        let n_mag = enc
            .encode(
                CanId::message(10, DTID_MAGNETIC_FIELD_STRENGTH, 51),
                SIG_MAGNETIC_FIELD_STRENGTH,
                &mag_buf,
                TimestampUs(1_010_000),
                &mut frames,
            )
            .unwrap();
        assert_eq!(n_mag, 1);
        node.on_rx_frame(&frames[0]);
        let mag = node.last_mag().expect("mag decoded");
        assert!((mag.magnetic_field_ga[0] - 0.25).abs() < 1e-3);
        assert!((mag.magnetic_field_ga[1] - (-0.10)).abs() < 1e-3);
        assert!((mag.magnetic_field_ga[2] - 0.45).abs() < 1e-3);
        let ut = mag.magnetic_field_ut();
        assert!((ut[2] - 45.0).abs() < 0.1);

        // 3) StaticPressure (6 bytes single frame)
        let baro_buf = DroneCanStaticPressure::encode(101_325.0, 2.5);
        let n_baro = enc
            .encode(
                CanId::message(10, DTID_STATIC_PRESSURE, 52),
                SIG_STATIC_PRESSURE,
                &baro_buf,
                TimestampUs(1_020_000),
                &mut frames,
            )
            .unwrap();
        assert_eq!(n_baro, 1);
        node.on_rx_frame(&frames[0]);
        let baro = node.last_static_pressure().expect("baro decoded");
        assert!((baro.static_pressure_pa - 101_325.0).abs() < 1e-2);
        assert!((baro.static_pressure_variance - 2.5).abs() < 1e-2);

        // 4) BatteryInfo (23 bytes multi-frame)
        let batt_tx = DroneCanBatteryInfo {
            rx_timestamp: TimestampUs(1_030_000),
            source_node_id: 53,
            temperature_k: 300.0,
            voltage_v: 24.5,
            current_a: 18.25,
            average_power_10sec_w: 447.0,
            remaining_capacity_wh: 120.0,
            full_charge_capacity_wh: 150.0,
            hours_to_full_charge: 0.0,
            status_flags: 1,
            state_of_health_pct: 98,
            remaining_pct: 80,
            state_of_charge_pct_stdev: 2,
            battery_id: 0,
            model_instance_id: 0xAABB_CCDD,
        };
        let mut batt_buf = [0u8; 23];
        batt_tx.encode(&mut batt_buf);
        let n_batt = enc
            .encode(
                CanId::message(15, DTID_BATTERY_INFO, 53),
                SIG_BATTERY_INFO,
                &batt_buf,
                TimestampUs(1_030_000),
                &mut frames,
            )
            .unwrap();
        assert_eq!(n_batt, 4);
        for f in &frames[..n_batt] {
            node.on_rx_frame(f);
        }
        let batt = node.last_battery().expect("battery decoded");
        assert!((batt.voltage_v - 24.5).abs() < 0.05);
        assert!((batt.current_a - 18.25).abs() < 0.05);
        assert_eq!(batt.remaining_pct, 80);
        assert_eq!(batt.state_of_health_pct, 98);
        assert_eq!(batt.model_instance_id, 0xAABB_CCDD);

        // 5) Dynamic Node ID Allocation (匿名单帧 DTID=1)
        let alloc_tx = DroneCanAllocation {
            rx_timestamp: TimestampUs(1_040_000),
            source_node_id: 0,
            allocated_node_id: 42,
            first_part_of_unique_id: true,
            unique_id: [1, 2, 3, 4, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            unique_id_len: 6,
        };
        let mut alloc_buf = [0u8; 17];
        let alloc_len = alloc_tx.encode(&mut alloc_buf);
        // 匿名消息包含 14-bit discriminator + 2-bit DTID (1)
        let anon_dtid = (0x1234 << 2) | DTID_DYNAMIC_NODE_ID_ALLOCATION;
        let n_alloc = enc
            .encode(
                CanId::message(30, anon_dtid, 0),
                SIG_DYNAMIC_NODE_ID_ALLOCATION,
                &alloc_buf[..alloc_len],
                TimestampUs(1_040_000),
                &mut frames,
            )
            .unwrap();
        assert_eq!(n_alloc, 1);
        node.on_rx_frame(&frames[0]);
        let alloc = node.last_allocation().expect("allocation decoded");
        assert_eq!(alloc.allocated_node_id, 42);
        assert!(alloc.first_part_of_unique_id);
        assert_eq!(alloc.unique_id_len, 6);
        assert_eq!(&alloc.unique_id[..6], &[1, 2, 3, 4, 5, 6]);

        // 6) 南半球/西半球负经纬高（int37/int27 符号扩展）+ 多流交织接收测试（Fix2 与 BatteryInfo 帧交替到达）
        let fix_sw = DroneCanGnssFix2 {
            rx_timestamp: TimestampUs(2_000_000),
            source_node_id: 50,
            longitude_deg_1e8: -12_241_940_000, // -122.4194 deg
            latitude_deg_1e8: -3_386_880_000,   // -33.8688 deg
            height_ellipsoid_mm: -380_000,
            height_msl_mm: -400_000,
            ned_velocity_mps: [-1.5, 2.5, -0.25],
            sats_used: 12,
            status: 3,
            pdop: 1.5,
            ..DroneCanGnssFix2::default()
        };
        let mut fix_sw_buf = [0u8; 50];
        let sw_len = fix_sw.encode(&mut fix_sw_buf);
        let mut f_fix = [CanFrame::default(); 16];
        let nf = enc
            .encode(
                CanId::message(10, DTID_GNSS_FIX2, 50),
                SIG_GNSS_FIX2,
                &fix_sw_buf[..sw_len],
                TimestampUs(2_000_000),
                &mut f_fix,
            )
            .unwrap();
        let mut f_bat = [CanFrame::default(); 8];
        let nb = enc
            .encode(
                CanId::message(15, DTID_BATTERY_INFO, 53),
                SIG_BATTERY_INFO,
                &batt_buf,
                TimestampUs(2_000_000),
                &mut f_bat,
            )
            .unwrap();
        let max_n = nf.max(nb);
        for i in 0..max_n {
            if i < nf {
                node.on_rx_frame(&f_fix[i]);
            }
            if i < nb {
                node.on_rx_frame(&f_bat[i]);
            }
        }
        let got_sw = node.last_fix2().unwrap();
        assert_eq!(got_sw.longitude_deg_1e8, -12_241_940_000);
        assert_eq!(got_sw.latitude_deg_1e8, -3_386_880_000);
        assert_eq!(got_sw.height_ellipsoid_mm, -380_000);
        assert_eq!(got_sw.height_msl_mm, -400_000);
    }
}
