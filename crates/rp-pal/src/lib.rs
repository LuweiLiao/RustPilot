#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 跨平台飞控硬件契约层（Platform Abstraction Layer）。
//!
//! STM32H7 / NXP i.MX RT1062 & RT1176 / GD32H757 / Linux SITL 均实现本层 Trait，
//! 上层算法与驱动严禁直接依赖具体芯片 HAL 类型。

pub mod dshot;
pub mod storage;

pub use dshot::{
    decode_bdshot_erpm, encode_bdshot_frame, encode_dshot_frame, throttle_from_normalized,
    DShotRate, DSHOT_MAX_THROTTLE, DSHOT_MIN_THROTTLE,
};
pub use storage::AsyncBlockDevice512;

use rp_bus::TimestampUs;

/// 32 字节对齐的 DMA 专用缓冲区（契合 Cortex-M7 Cache Line 对齐约束）。
/// 在具体板级 BSP 中配合 `#[link_section = ".dma_nocache"]` 放置于 MPU Non-Cacheable 区域。
#[repr(C, align(32))]
#[derive(Clone, Debug)]
pub struct DmaBuf<const N: usize> {
    pub data: [u8; N],
}

impl<const N: usize> DmaBuf<N> {
    pub const fn new() -> Self {
        Self { data: [0u8; N] }
    }

    #[inline(always)]
    pub fn as_slice(&self) -> &[u8] {
        &self.data
    }

    #[inline(always)]
    pub fn as_mut_slice(&mut self) -> &mut [u8] {
        &mut self.data
    }
}

impl<const N: usize> Default for DmaBuf<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// 全局硬件单调微秒时钟契约
pub trait MonotonicClock {
    fn now_us(&self) -> TimestampUs;
}

/// 带硬件时间戳的高速 IMU SPI-DMA 总线契约
pub trait ImuSpiBus {
    type Error;

    fn transfer_imu_dma(&mut self, tx: &[u8], rx: &mut [u8]) -> Result<TimestampUs, Self::Error>;
}

/// 执行器输出协议类型（按定时器分组配置）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum OutputProtocol {
    Pwm { freq_hz: u16 },
    OneShot125,
    DShot300 { bidirectional: bool },
    DShot600 { bidirectional: bool },
}

/// 执行器底层硬件输出契约（支持 PWM / DShot / 双向 DShot eRPM 回传）
pub trait ActuatorHardware {
    type Error;

    fn configure_group(&mut self, group_id: u8, proto: OutputProtocol) -> Result<(), Self::Error>;
    fn write_pwm_frame(&mut self, pwm_us: &[u16; 16]) -> Result<(), Self::Error>;
    fn read_erpm(&self, channel: usize) -> Option<u32>;
}

/// 标准 CAN / CAN-FD 帧（服务 DroneCAN 与 VESC CAN）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CanFrame {
    pub id: u32,
    pub extended: bool,
    pub fd: bool,
    pub len: u8,
    pub data: [u8; 64],
    pub timestamp: TimestampUs,
}

impl Default for CanFrame {
    fn default() -> Self {
        Self {
            id: 0,
            extended: true,
            fd: false,
            len: 0,
            data: [0u8; 64],
            timestamp: TimestampUs(0),
        }
    }
}

/// CAN / CAN-FD 总线契约
pub trait CanFdBus {
    type Error;

    fn try_send(&mut self, frame: &CanFrame) -> Result<(), Self::Error>;
    fn try_recv(&mut self) -> Result<Option<CanFrame>, Self::Error>;
}

/// 非阻塞异步/缓冲串口契约（服务 MAVLink、GPS UBX、CRSF、SBUS）
pub trait SerialPort {
    type Error;

    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error>;
    fn write(&mut self, data: &[u8]) -> Result<usize, Self::Error>;
    fn flush(&mut self) -> Result<(), Self::Error>;
}

/// 掉电安全非易失参数存储契约（内部 Flash 双区或外部 FRAM）
pub trait ParamNvStore {
    type Error;

    fn capacity_bytes(&self) -> usize;
    fn read(&mut self, offset: usize, buf: &mut [u8]) -> Result<(), Self::Error>;
    fn write_sector(&mut self, offset: usize, data: &[u8]) -> Result<(), Self::Error>;
    fn erase_sector(&mut self, offset: usize) -> Result<(), Self::Error>;
}

/// 块设备存储契约（服务 SDMMC 4-bit DataFlash `.bin` 高速落盘）
pub trait BlockStorage {
    type Error;

    fn write_block(&mut self, block_index: u32, data: &[u8; 512]) -> Result<(), Self::Error>;
    fn sync(&mut self) -> Result<(), Self::Error>;
}

/// 硬件安全看门狗契约
pub trait SafetyWatchdog {
    fn feed(&mut self);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dma_buf_is_32_byte_aligned() {
        assert_eq!(core::mem::align_of::<DmaBuf<64>>(), 32);
    }
}
