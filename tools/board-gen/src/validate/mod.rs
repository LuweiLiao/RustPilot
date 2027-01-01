//! 跨领域硬件安全规则。每条错误以 `[Rnn]` 规则号开头。
//!
//! | 规则 | 内容 | 模块 |
//! |---|---|---|
//! | R01 | 引脚独占 | `pins` |
//! | R02 | DMA 通道独占 | `dma` |
//! | R03 | STM32H7 `SPI6` 只能用 `BDMA` 且需要 SRAM4 | `dma` |
//! | R04 | 定时器单一角色 | `timers` |
//! | R05 | SERVO 编号范围、唯一性与引脚数量 | `timers` |
//! | R06 | MPU non-cacheable 区域大小为 2 的幂 | `memory` |
//! | R07 | Flash / VTOR 布局 | `memory` |
//! | R08 | `ap_serial_index` 唯一且在 0..=9 | `ids` |
//! | R09 | 时钟合理性 | `clocks` |
//! | R10 | IMU 编号、安装方向、采样率 | `ids` |
//! | R11 | CAN 总线号与外设唯一 | `ids` |
//! | R12 | 内存区域预算 | `memory` |

use std::collections::BTreeMap;

use crate::schema::BoardSpec;

mod clocks;
mod dma;
mod ids;
mod memory;
mod pins;
mod timers;

/// 返回全部违规项，而不是只报第一个。
pub fn validate_board(spec: &BoardSpec) -> Result<(), Vec<String>> {
    let mut errors = Vec::new();
    pins::check(spec, &mut errors);
    dma::check(spec, &mut errors);
    timers::check(spec, &mut errors);
    memory::check(spec, &mut errors);
    clocks::check(spec, &mut errors);
    ids::check(spec, &mut errors);
    if errors.is_empty() {
        Ok(())
    } else {
        Err(errors)
    }
}

/// 独占资源登记表。资源名不区分大小写。
#[derive(Default)]
struct Claims(BTreeMap<String, String>);

impl Claims {
    fn claim(&mut self, errors: &mut Vec<String>, kind: &str, key: &str, owner: String) {
        if let Some(prev) = self.0.insert(key.to_ascii_uppercase(), owner.clone()) {
            errors.push(format!("{kind} conflict on `{key}`: `{prev}` vs `{owner}`"));
        }
    }
}
