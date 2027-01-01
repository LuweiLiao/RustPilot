//! `board.toml` 的强类型结构。未知字段一律报错，避免拼错的键被静默忽略。

use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardSpec {
    pub board: BoardHeader,
    pub memory: MemorySpec,
    pub flash: Option<FlashSpec>,
    pub clocks: Option<ClockSpec>,
    #[serde(default)]
    pub imu: Vec<ImuSpec>,
    #[serde(default)]
    pub uart: Vec<UartSpec>,
    #[serde(default)]
    pub can: Vec<CanSpec>,
    #[serde(default)]
    pub pwm_group: Vec<PwmGroupSpec>,
    pub storage: Option<StorageSpec>,
}

impl BoardSpec {
    pub fn is_host_sim(&self) -> bool {
        self.board.topology == "host-sim"
    }

    pub fn is_stm32(&self) -> bool {
        self.board.arch.starts_with("stm32")
    }

    pub fn is_stm32h7(&self) -> bool {
        self.board.arch.starts_with("stm32h7")
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardHeader {
    pub name: String,
    /// 对外显示的板名；缺省时使用 `name`。
    pub display_name: Option<String>,
    pub arch: String,
    pub topology: String,
    /// ArduPilot `APJ_BOARD_ID`。
    #[serde(default)]
    pub board_id: u16,
    #[serde(default)]
    pub hse_hz: u32,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MemorySpec {
    #[serde(default)]
    pub itcm_kb: u32,
    #[serde(default)]
    pub dtcm_kb: u32,
    pub axi_sram_kb: Option<u32>,
    pub sram123_kb: Option<u32>,
    pub sram4_kb: Option<u32>,
    pub dma_nocache_kb: u32,
    #[serde(default)]
    pub script_arena_kb: u32,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FlashSpec {
    pub flash_origin: u32,
    pub flash_kb: u32,
    /// 写入 `SCB->VTOR` 的向量表绝对地址。
    pub vtor_offset: u32,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClockSpec {
    pub m7_core_hz: u32,
    pub m4_core_hz: Option<u32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuSpec {
    pub id: u8,
    pub driver: String,
    pub bus: String,
    pub cs_pin: String,
    pub drdy_pin: Option<String>,
    pub dma_tx: Option<String>,
    pub dma_rx: Option<String>,
    pub rotation: String,
    pub sample_rate_hz: u32,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UartSpec {
    pub ap_serial_index: u8,
    pub periph: String,
    pub tx_pin: Option<String>,
    pub rx_pin: Option<String>,
    pub dma_tx: Option<String>,
    pub dma_rx: Option<String>,
    pub default_protocol: Option<String>,
    pub default_baud: Option<u32>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CanSpec {
    pub index: u8,
    pub periph: String,
    pub tx_pin: String,
    pub rx_pin: String,
    #[serde(default)]
    pub fd_capable: bool,
    /// 固件是否实际初始化该外设；`false` 表示仅硬件上存在。
    #[serde(default = "yes")]
    pub driven: bool,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PwmGroupSpec {
    pub group: u8,
    pub timer: String,
    pub channels: Vec<u8>,
    pub pins: Vec<String>,
    #[serde(default)]
    pub dshot_capable: bool,
    /// DShot 突发传输占用的定时器更新 DMA 通道。
    pub dma_up: Option<String>,
    #[serde(default = "yes")]
    pub driven: bool,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StorageSpec {
    pub param_backend: String,
    pub log_backend: String,
}

fn yes() -> bool {
    true
}
