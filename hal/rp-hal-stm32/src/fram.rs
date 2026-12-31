#[cfg(not(feature = "stm32h743"))]
mod host {
    pub const FRAM_CAPACITY_BYTES: usize = 32 * 1024;
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum FramError {
        OutOfBounds,
        Spi,
    }
    pub const fn is_fm25v02_id(id: &[u8; 9]) -> bool {
        id[0] == 0x7f
            && id[1] == 0x7f
            && id[2] == 0x7f
            && id[3] == 0x7f
            && id[4] == 0x7f
            && id[5] == 0x7f
            && id[6] == 0xc2
            && id[7] == 0x22
    }
}
#[cfg(not(feature = "stm32h743"))]
pub use host::*;
#[cfg(feature = "stm32h743")]
mod hw {
    //! CUAV X7+ 板载 SPI2 32 KiB FRAM 驱动（Cypress / Ramtron `FM25V02A`, `CS = PF5`）。
    //!
    //! ## 硬件协议约束（FM25V02A Datasheet）
    //! - 容量：32,768 字节（15-bit 有效地址 `0x0000..=0x7FFF`，按 16-bit 大端发送）
    //! - 支持 SPI Mode 0 与 Mode 3（当前 SPI2 使用 Mode 3：`IdleHigh` + `CaptureOnSecondTransition`）
    //! - 指令集：`WREN = 0x06`, `WRDI = 0x04`, `RDSR = 0x05`, `READ = 0x03`, `WRITE = 0x02`, `RDID = 0x9F`
    //! - 每次 `WRITE` 结束后芯片自动清除 WEL（Write Enable Latch），因此每个分片写入前都必须重新发送 `WREN`
    //! - 片选拉高恢复时间 `t_D >= 40 ns`（480 MHz 下至少 20 周期；本驱动在每次片选拉高后插入 48 周期 ≈ 100 ns 保护）
    //! - 严禁大栈缓冲或堆分配：固定按 128 字节小块分片（单次栈占用仅 131 字节），单笔 CS 低电平内完成整个指令+数据帧，
    //!   规避 STM32H7 SPI 多次 `blocking_write`/`blocking_read` 切换 `SPE` 引入的时钟毛刺。

    use cortex_m::asm::delay;
    use embassy_stm32::gpio::Output;
    use embassy_stm32::mode::Blocking;
    use embassy_stm32::spi::mode::Master;
    use embassy_stm32::spi::{Error as SpiError, Spi};
    use rp_params::journal::{
        ByteStorage, ExtendedParamStorage, JournalError, LoadReport, ParamStorage, SaveReport,
        SlotPair,
    };
    use rp_params::{CoreParams, ExtendedParams};

    /// `FM25V02A` 总容量：32 KiB (32,768 字节)
    pub const FRAM_CAPACITY_BYTES: usize = 32 * 1024;

    /// 无堆分片传输块大小（64~256 字节区间内，单次 SPI 栈缓冲 = 3 + 128 = 131 字节）
    const CHUNK_SIZE: usize = 128;

    /// 480 MHz Cortex-M7 下 48 周期 ≈ 100 ns，满足 FM25V02A 片选恢复时间 `t_D >= 40 ns`
    const CS_DESELECT_DELAY_CYCLES: u32 = 48;

    const CMD_WREN: u8 = 0x06;
    const CMD_WRDI: u8 = 0x04;
    const CMD_RDSR: u8 = 0x05;
    const CMD_READ: u8 = 0x03;
    const CMD_WRITE: u8 = 0x02;
    const CMD_RDID: u8 = 0x9F;

    /// FRAM 驱动错误类型
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum FramError {
        /// 读写区间超出 32 KiB 容量边界
        OutOfBounds,
        /// SPI2 总线传输错误
        Spi(SpiError),
    }

    /// CUAV X7+ 板载 SPI2 32 KiB FRAM 驱动封装
    #[allow(missing_debug_implementations)]
    pub struct Fram32k<'d> {
        spi: Spi<'d, Blocking, Master>,
        cs: Output<'d>,
    }

    impl<'d> Fram32k<'d> {
        /// 接管 SPI2 总线与 `PF5` 片选脚，确保片选初始为高电平
        pub fn new(spi: Spi<'d, Blocking, Master>, mut cs: Output<'d>) -> Self {
            cs.set_high();
            delay(CS_DESELECT_DELAY_CYCLES);
            Self { spi, cs }
        }

        /// 释放并归还底层 SPI2 与 CS 资源
        pub fn into_parts(self) -> (Spi<'d, Blocking, Master>, Output<'d>) {
            (self.spi, self.cs)
        }

        /// 借用底层 SPI2 总线（用于同总线其他片选外设如 SPI2 RM3100 共享复用）
        pub fn spi_mut(&mut self) -> &mut Spi<'d, Blocking, Master> {
            &mut self.spi
        }

        /// 返回 FRAM 容量（32,768 字节）
        pub const fn capacity_bytes(&self) -> usize {
            FRAM_CAPACITY_BYTES
        }

        /// 构造适配 32 KiB FRAM 的 A/B 双槽参数持久化引擎（Slot A = 0..16K, Slot B = 16K..32K）
        pub const fn param_storage() -> ParamStorage {
            ParamStorage::for_fram_32k()
        }

        pub const fn extended_param_storage() -> ExtendedParamStorage {
            ExtendedParamStorage::for_fram_32k()
        }

        /// 读取 9 字节 JEDEC 器件 ID（`RDID = 0x9F`）
        /// Cypress / Ramtron `FM25V02A` 典型返回：`7F 7F 7F 7F 7F 7F C2 22 08`
        pub fn read_id(&mut self) -> Result<[u8; 9], FramError> {
            let mut buf = [0u8; 10];
            buf[0] = CMD_RDID;
            self.cs.set_low();
            let res = self.spi.blocking_transfer_in_place(&mut buf);
            self.cs.set_high();
            delay(CS_DESELECT_DELAY_CYCLES);
            res.map_err(FramError::Spi)?;

            let mut id = [0u8; 9];
            id.copy_from_slice(&buf[1..10]);
            Ok(id)
        }

        /// 判断 `RDID` 返回值是否为合法的 Cypress / Ramtron 256Kbit FRAM（`FM25V02` / `FM25V02A`）
        pub const fn is_fm25v02_id(id: &[u8; 9]) -> bool {
            // Bank 7 continuation bytes (6x 0x7F) + Cypress/Ramtron ID 0xC2 + Family/Density 0x22
            id[0] == 0x7F
                && id[1] == 0x7F
                && id[2] == 0x7F
                && id[3] == 0x7F
                && id[4] == 0x7F
                && id[5] == 0x7F
                && id[6] == 0xC2
                && id[7] == 0x22
        }

        /// 读取 FRAM 状态寄存器（`RDSR = 0x05`）
        pub fn read_status(&mut self) -> Result<u8, FramError> {
            let mut buf = [CMD_RDSR, 0x00];
            self.cs.set_low();
            let res = self.spi.blocking_transfer_in_place(&mut buf);
            self.cs.set_high();
            delay(CS_DESELECT_DELAY_CYCLES);
            res.map_err(FramError::Spi)?;
            Ok(buf[1])
        }

        /// 发送写使能指令（`WREN = 0x06`）
        pub fn write_enable(&mut self) -> Result<(), FramError> {
            let cmd = [CMD_WREN];
            self.cs.set_low();
            let res = self.spi.blocking_write(&cmd);
            self.cs.set_high();
            delay(CS_DESELECT_DELAY_CYCLES);
            res.map_err(FramError::Spi)
        }

        /// 发送写禁止指令（`WRDI = 0x04`）
        pub fn write_disable(&mut self) -> Result<(), FramError> {
            let cmd = [CMD_WRDI];
            self.cs.set_low();
            let res = self.spi.blocking_write(&cmd);
            self.cs.set_high();
            delay(CS_DESELECT_DELAY_CYCLES);
            res.map_err(FramError::Spi)
        }

        /// 分片读取任意长度字节（按 128 字节小块无堆传输）
        pub fn read_bytes(&mut self, offset: usize, buf: &mut [u8]) -> Result<(), FramError> {
            let end = offset
                .checked_add(buf.len())
                .ok_or(FramError::OutOfBounds)?;
            if end > FRAM_CAPACITY_BYTES {
                return Err(FramError::OutOfBounds);
            }

            let mut xfer = [0u8; 3 + CHUNK_SIZE];
            let mut cur_addr = offset;
            for chunk in buf.chunks_mut(CHUNK_SIZE) {
                let n = chunk.len();
                let [hi, lo] = (cur_addr as u16).to_be_bytes();
                xfer[0] = CMD_READ;
                xfer[1] = hi;
                xfer[2] = lo;
                xfer[3..3 + n].fill(0);

                self.cs.set_low();
                let res = self.spi.blocking_transfer_in_place(&mut xfer[..3 + n]);
                self.cs.set_high();
                delay(CS_DESELECT_DELAY_CYCLES);
                res.map_err(FramError::Spi)?;

                chunk.copy_from_slice(&xfer[3..3 + n]);
                cur_addr += n;
            }
            Ok(())
        }

        /// 分片写入任意长度字节（每片先发 `WREN = 0x06`，再发 `WRITE = 0x02 + 16-bit addr + data`）
        pub fn write_bytes(&mut self, offset: usize, data: &[u8]) -> Result<(), FramError> {
            let end = offset
                .checked_add(data.len())
                .ok_or(FramError::OutOfBounds)?;
            if end > FRAM_CAPACITY_BYTES {
                return Err(FramError::OutOfBounds);
            }

            let mut tx = [0u8; 3 + CHUNK_SIZE];
            let mut cur_addr = offset;
            for chunk in data.chunks(CHUNK_SIZE) {
                let n = chunk.len();
                self.write_enable()?;

                let [hi, lo] = (cur_addr as u16).to_be_bytes();
                tx[0] = CMD_WRITE;
                tx[1] = hi;
                tx[2] = lo;
                tx[3..3 + n].copy_from_slice(chunk);

                self.cs.set_low();
                let res = self.spi.blocking_write(&tx[..3 + n]);
                self.cs.set_high();
                delay(CS_DESELECT_DELAY_CYCLES);
                res.map_err(FramError::Spi)?;

                cur_addr += n;
            }
            Ok(())
        }

        /// 便捷方法：从 FRAM A/B 双槽校验并恢复 `CoreParams`
        pub fn load_params(
            &mut self,
            params: &mut CoreParams,
        ) -> Result<LoadReport, JournalError<FramError>> {
            Self::param_storage().load(self, params)
        }

        /// 便捷方法：将 `CoreParams` 掉电安全写入 FRAM 较旧/无效槽
        pub fn save_params(
            &mut self,
            params: &CoreParams,
        ) -> Result<SaveReport, JournalError<FramError>> {
            Self::param_storage().save(self, params)
        }

        pub fn load_extended_params(
            &mut self,
            params: &mut ExtendedParams,
        ) -> Result<LoadReport, JournalError<FramError>> {
            Self::extended_param_storage().load(self, params)
        }

        pub fn save_extended_params(
            &mut self,
            params: &ExtendedParams,
        ) -> Result<SaveReport, JournalError<FramError>> {
            Self::extended_param_storage().save(self, params)
        }

        /// 便捷方法：检查 FRAM A/B 两槽当前 CRC32 与序列号状态（用于启动诊断日志）
        pub fn inspect_param_slots(&mut self) -> Result<SlotPair, JournalError<FramError>> {
            Self::param_storage().inspect_slots(self)
        }
    }

    impl ByteStorage for Fram32k<'_> {
        type Error = FramError;

        fn read(&mut self, offset: usize, buf: &mut [u8]) -> Result<(), Self::Error> {
            self.read_bytes(offset, buf)
        }

        fn write(&mut self, offset: usize, data: &[u8]) -> Result<(), Self::Error> {
            self.write_bytes(offset, data)
        }
    }
}
#[cfg(feature = "stm32h743")]
pub use hw::*;
