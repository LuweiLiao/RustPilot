//! 存储介质契约。

/// 异步 512 字节块设备抽象（供 STM32H7 `SDMMC1` IDMA 异步落盘任务零阻塞调用）。
///
/// 方法签名与 `rp_logger::AsyncBlockDevice512` 一致，便于 HAL 后续改为依赖本 Trait。
#[allow(async_fn_in_trait)]
pub trait AsyncBlockDevice512 {
    type Error;

    async fn read_sector(&mut self, lba: u32, buf: &mut [u8; 512]) -> Result<(), Self::Error>;
    async fn write_sector(&mut self, lba: u32, buf: &[u8; 512]) -> Result<(), Self::Error>;
}
