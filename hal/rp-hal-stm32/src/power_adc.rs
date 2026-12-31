#[cfg(not(feature = "stm32h743"))]
mod host {
    pub const ADC_VREF_V: f32 = 3.3;
    pub const ADC_MAX_COUNTS: f32 = 4095.;
    pub const VDD_5V_DIVIDER_SCALE: f32 = 2.;
    pub const VDD_3V3_DIVIDER_SCALE: f32 = 2.;
    pub const VSERVO_DIVIDER_SCALE: f32 = 3.;
    pub const LPF_ALPHA: f32 = 0.15;
    #[derive(Copy, Clone, Debug, Default, PartialEq)]
    pub struct PowerReadings {
        pub battery_v: f32,
        pub battery_a: f32,
        pub vdd5_v: f32,
        pub vdd3v3_v: f32,
        pub vservo_v: f32,
        pub timestamp_us: u64,
    }
    #[derive(Copy, Clone, Debug, PartialEq)]
    pub struct PowerCalibration {
        pub volt_mult: f32,
        pub amp_per_volt: f32,
        pub amp_offset_v: f32,
    }
    impl Default for PowerCalibration {
        fn default() -> Self {
            Self {
                volt_mult: 18.,
                amp_per_volt: 24.,
                amp_offset_v: 0.,
            }
        }
    }
    pub fn raw_to_volts(r: u16) -> f32 {
        (r as f32).min(4095.) * 3.3 / 4095.
    }
    pub fn lpf_step(p: f32, m: f32, a: f32) -> f32 {
        p + a * (m - p)
    }
}
#[cfg(not(feature = "stm32h743"))]
pub use host::*;

#[cfg(feature = "stm32h743")]
mod hw {
    //! CUAV X7+ 板载 `ADC1` 五路电源与电压/电流监控驱动（基于 `embassy-stm32 0.6.0` `adc_v4`）。
    //!
    //! ## 硬件引脚映射（严格对齐 `CUAV-X7/hwdef.dat` & STM32H743BI）
    //! - `PA0` (`ADC1_INP16`) = `BATT_VOLTAGE_SENS`：外部电源模块直连（`SCALE = 1`，乘以 `BATT_VOLT_MULT`）
    //! - `PA1` (`ADC1_INP17`) = `BATT_CURRENT_SENS`：外部电源模块电流脚（`SCALE = 1`，`(v - BATT_AMP_OFFSET) * BATT_AMP_PERVLT`）
    //! - `PC5` (`ADC1_INP8`)  = `VDD_5V_SENS`：板载 `1/2` 分压（真实 5V 轨电压 = `v_adc * 2.0`）
    //! - `PC1` (`ADC1_INP11`) = `SCALED_V3V3`：板载 `1/2` 分压（真实 3.3V 轨电压 = `v_adc * 2.0`）
    //! - `PB1` (`ADC1_INP5`)  = `FMU_SERVORAIL_VCC_SENS`：板载 `1/3` 分压（真实舵机轨电压 = `v_adc * 3.0`）
    //!
    //! ## STM32H743 `adc_v4` 关键硬件约束
    //! - 采用 `Resolution::BITS12`（`4095.0` 满量程，`Vref = 3.3 V`）配合 `SampleTime::CYCLES64_5`，
    //!   兼容 STM32H743 Rev Y / Rev V 全部硅片批次，避免 16-bit 升压时钟约束与高阻分压源采样欠充。
    //! - **RCC 时钟集成提示**：STM32H7 `D3CCIPR.ADCSEL` 复位默认为 `PLL2_P`；在 `main.rs` 中需保证
    //!   `config.rcc.mux.adcsel` 指向有效时钟源（例如 `Adcsel::PER` 或已启用的 `PLL2_P` / `PLL3_R`），
    //!   否则 `Adc::new_with_config` 读到 0 Hz 时钟会触发时钟校验断言。

    #![allow(dead_code)]

    use core::cell::Cell;

    use embassy_stm32::adc::{Adc, AdcConfig, Resolution, SampleTime};
    use embassy_stm32::peripherals::{ADC1, PA0, PA1, PB1, PC1, PC5};
    use embassy_stm32::Peri;
    use embassy_sync::blocking_mutex::CriticalSectionMutex;
    use embassy_time::{Duration, Instant, Timer};
    use rp_bus::{BatteryStatus, TimestampUs};

    /// STM32H743 CUAV X7+ 模拟参考电压（V）
    pub const ADC_VREF_V: f32 = 3.3;

    /// `Resolution::BITS12` 满量程计数（`2^12 - 1 = 4095`）
    pub const ADC_MAX_COUNTS: f32 = 4095.0;

    /// 板载 `VDD_5V_SENS` (`PC5`) 硬件分压倍率（1/2 分压 -> `×2.0`）
    pub const VDD_5V_DIVIDER_SCALE: f32 = 2.0;

    /// 板载 `SCALED_V3V3` (`PC1`) 硬件分压倍率（1/2 分压 -> `×2.0`）
    pub const VDD_3V3_DIVIDER_SCALE: f32 = 2.0;

    /// 板载 `FMU_SERVORAIL_VCC_SENS` (`PB1`) 硬件分压倍率（1/3 分压 -> `×3.0`）
    pub const VSERVO_DIVIDER_SCALE: f32 = 3.0;

    /// 一阶指数低通滤波系数（20 Hz 采样下约 0.5 Hz 截止，平滑电机母线纹波）
    pub const LPF_ALPHA: f32 = 0.15;

    /// `power_adc_task` 默认采样周期（50 ms = 20 Hz）
    pub const POLL_INTERVAL_MS: u64 = 50;

    /// 判定已接入有效动力电池（区分仅 USB 供电 `PA0 ≈ 0 V`）的电压有效窗口（V）
    pub const BATT_HEALTHY_MIN_V: f32 = 3.0;
    pub const BATT_HEALTHY_MAX_V: f32 = 65.0;

    /// CUAV X7+ 标配 HV_PM 模拟电源模块默认标定系数（可由 `set_power_calibration` 动态热更新）
    pub const DEFAULT_BATT_VOLT_MULT: f32 = 18.0;
    pub const DEFAULT_BATT_AMP_PERVLT: f32 = 24.0;
    pub const DEFAULT_BATT_AMP_OFFSET_V: f32 = 0.0;

    /// 五路电源轨与动力电池 ADC 滤波读数快照
    #[derive(Copy, Clone, Debug, PartialEq)]
    pub struct PowerReadings {
        /// 主动力电池电压（V，`PA0 * BATT_VOLT_MULT`）
        pub batt_voltage_v: f32,
        /// 主动力电池电流（A，`(PA1 - BATT_AMP_OFFSET) * BATT_AMP_PERVLT`）
        pub batt_current_a: f32,
        /// 板载 5V 主供电轨电压（V，`PC5 * 2.0`）
        pub vdd_5v_v: f32,
        /// 板载 3.3V 核心供电轨电压（V，`PC1 * 2.0`）
        pub vdd_3v3_v: f32,
        /// 舵机母线供电轨电压（V，`PB1 * 3.0`）
        pub vservo_v: f32,
        /// 主电池接入且处于合理电压窗口内（`3.0..=65.0 V`）
        pub batt_healthy: bool,
        /// 采样单调微秒时间戳（μs）
        pub timestamp_us: u64,
    }

    impl PowerReadings {
        /// 编译期全零初始快照（供静态临界区槽位初始化）
        pub const fn zeroed() -> Self {
            Self {
                batt_voltage_v: 0.0,
                batt_current_a: 0.0,
                vdd_5v_v: 0.0,
                vdd_3v3_v: 0.0,
                vservo_v: 0.0,
                batt_healthy: false,
                timestamp_us: 0,
            }
        }

        /// 转换为飞控总线 `BatteryStatus`（按 `[low_volt, full_volt]` 线性估算剩余百分比）
        pub fn to_battery_status(self, low_volt: f32, full_volt: f32) -> BatteryStatus {
            let remaining_pct =
                if !self.batt_healthy || !low_volt.is_finite() || !full_volt.is_finite() {
                    0
                } else if full_volt <= low_volt {
                    100
                } else {
                    let frac =
                        ((self.batt_voltage_v - low_volt) / (full_volt - low_volt)).clamp(0.0, 1.0);
                    (frac * 100.0 + 0.5) as u8
                };

            BatteryStatus {
                timestamp: TimestampUs(self.timestamp_us),
                voltage_v: self.batt_voltage_v,
                current_a: self.batt_current_a,
                remaining_pct,
                healthy: self.batt_healthy,
            }
        }
    }

    impl Default for PowerReadings {
        fn default() -> Self {
            Self::zeroed()
        }
    }

    /// 模拟电源模块动态标定系数（与 ArduPilot `BATT_VOLT_MULT` / `BATT_AMP_PERVLT` / `BATT_AMP_OFFSET` 对齐）
    #[derive(Copy, Clone, Debug, PartialEq)]
    pub struct PowerCalibration {
        pub volt_mult: f32,
        pub amp_per_volt: f32,
        pub amp_offset_v: f32,
    }

    impl PowerCalibration {
        pub const fn const_default() -> Self {
            Self {
                volt_mult: DEFAULT_BATT_VOLT_MULT,
                amp_per_volt: DEFAULT_BATT_AMP_PERVLT,
                amp_offset_v: DEFAULT_BATT_AMP_OFFSET_V,
            }
        }
    }

    impl Default for PowerCalibration {
        fn default() -> Self {
            Self::const_default()
        }
    }

    // ============================================================================
    // 跨优先级无阻塞共享槽位（零堆分配、短临界区 O(1) 读写）
    // ============================================================================

    static POWER_READINGS: CriticalSectionMutex<Cell<PowerReadings>> =
        CriticalSectionMutex::new(Cell::new(PowerReadings::zeroed()));

    static POWER_CALIBRATION: CriticalSectionMutex<Cell<PowerCalibration>> =
        CriticalSectionMutex::new(Cell::new(PowerCalibration::const_default()));

    /// 发布最新一帧电源 ADC 滤波读数（可供 1 kHz 实时环、MAVLink 与 OSD 无阻塞读取）
    #[inline]
    pub fn publish_power_readings(readings: PowerReadings) {
        POWER_READINGS.lock(|c| c.set(readings));
    }

    /// 无阻塞读取最新一帧电源 ADC 滤波读数
    #[inline]
    pub fn read_power_readings() -> PowerReadings {
        POWER_READINGS.lock(|c| c.get())
    }

    /// 热更新模拟电源模块标定参数（在启动加载参数或 MAVLink `PARAM_SET` 时调用）
    #[inline]
    pub fn set_power_calibration(volt_mult: f32, amp_per_volt: f32, amp_offset_v: f32) {
        let cal = PowerCalibration {
            volt_mult: if volt_mult.is_finite() && volt_mult >= 0.0 {
                volt_mult
            } else {
                DEFAULT_BATT_VOLT_MULT
            },
            amp_per_volt: if amp_per_volt.is_finite() && amp_per_volt >= 0.0 {
                amp_per_volt
            } else {
                DEFAULT_BATT_AMP_PERVLT
            },
            amp_offset_v: if amp_offset_v.is_finite() {
                amp_offset_v
            } else {
                DEFAULT_BATT_AMP_OFFSET_V
            },
        };
        POWER_CALIBRATION.lock(|c| c.set(cal));
    }

    /// 读取当前生效的模拟电源模块标定系数
    #[inline]
    pub fn read_power_calibration() -> PowerCalibration {
        POWER_CALIBRATION.lock(|c| c.get())
    }

    // ============================================================================
    // CUAV X7+ `ADC1` 五通道驱动封装
    // ============================================================================

    /// CUAV X7+ 五路电源与电压/电流监控驱动（`ADC1`: `PA0`, `PA1`, `PC5`, `PC1`, `PB1`）
    #[allow(missing_debug_implementations)]
    pub struct Stm32PowerAdc<'d> {
        adc: Adc<'d, ADC1>,
        batt_v_pin: Peri<'d, PA0>,
        batt_i_pin: Peri<'d, PA1>,
        vdd_5v_pin: Peri<'d, PC5>,
        vdd_3v3_pin: Peri<'d, PC1>,
        vservo_pin: Peri<'d, PB1>,
        initialized: bool,
        filt_batt_v: f32,
        filt_batt_i: f32,
        filt_vdd_5v: f32,
        filt_vdd_3v3: f32,
        filt_vservo: f32,
    }

    impl<'d> Stm32PowerAdc<'d> {
        /// 初始化 `ADC1`（12-bit `Resolution::BITS12`）并接管 5 路模拟监测引脚
        pub fn new(
            adc1: Peri<'d, ADC1>,
            batt_v_pa0: Peri<'d, PA0>,
            batt_i_pa1: Peri<'d, PA1>,
            vdd_5v_pc5: Peri<'d, PC5>,
            vdd_3v3_pc1: Peri<'d, PC1>,
            vservo_pb1: Peri<'d, PB1>,
        ) -> Self {
            let cfg = AdcConfig {
                resolution: Some(Resolution::BITS12),
                ..Default::default()
            };
            let adc = Adc::new_with_config(adc1, cfg);

            Self {
                adc,
                batt_v_pin: batt_v_pa0,
                batt_i_pin: batt_i_pa1,
                vdd_5v_pin: vdd_5v_pc5,
                vdd_3v3_pin: vdd_3v3_pc1,
                vservo_pin: vservo_pb1,
                initialized: false,
                filt_batt_v: 0.0,
                filt_batt_i: 0.0,
                filt_vdd_5v: 0.0,
                filt_vdd_3v3: 0.0,
                filt_vservo: 0.0,
            }
        }

        /// 重置一阶指数低通滤波器，使下一次 `sample` 立即收敛到新标定值
        pub fn reset_filter(&mut self) {
            self.initialized = false;
        }

        /// 依次阻塞采样全部 5 路 `ADC1` 通道并施加一阶指数低通滤波（`alpha = 0.15`）
        /// - `volt_mult`：`BATT_VOLT_MULT`（乘以 `PA0` 电压）
        /// - `amp_per_volt`：`BATT_AMP_PERVLT`（乘以 `PA1 - amp_offset_v`）
        /// - `amp_offset_v`：`BATT_AMP_OFFSET`（电流传感器零偏电压，V）
        pub fn sample(
            &mut self,
            volt_mult: f32,
            amp_per_volt: f32,
            amp_offset_v: f32,
            now_us: u64,
        ) -> PowerReadings {
            let raw_batt_v = self
                .adc
                .blocking_read(&mut self.batt_v_pin, SampleTime::CYCLES810_5);
            let raw_batt_i = self
                .adc
                .blocking_read(&mut self.batt_i_pin, SampleTime::CYCLES810_5);
            let raw_vdd_5v = self
                .adc
                .blocking_read(&mut self.vdd_5v_pin, SampleTime::CYCLES810_5);
            let raw_vdd_3v3 = self
                .adc
                .blocking_read(&mut self.vdd_3v3_pin, SampleTime::CYCLES810_5);
            let raw_vservo = self
                .adc
                .blocking_read(&mut self.vservo_pin, SampleTime::CYCLES810_5);

            let v_pa0 = raw_to_volts(raw_batt_v);
            let v_pa1 = raw_to_volts(raw_batt_i);
            let v_pc5 = raw_to_volts(raw_vdd_5v);
            let v_pc1 = raw_to_volts(raw_vdd_3v3);
            let v_pb1 = raw_to_volts(raw_vservo);

            let safe_volt_mult = if volt_mult.is_finite() && volt_mult >= 0.0 {
                volt_mult
            } else {
                0.0
            };
            let safe_amp_per_volt = if amp_per_volt.is_finite() && amp_per_volt >= 0.0 {
                amp_per_volt
            } else {
                0.0
            };
            let safe_amp_offset = if amp_offset_v.is_finite() {
                amp_offset_v
            } else {
                0.0
            };

            let meas_batt_v = (v_pa0 * safe_volt_mult).max(0.0);
            let meas_batt_i = ((v_pa1 - safe_amp_offset) * safe_amp_per_volt).max(0.0);
            let meas_vdd_5v = v_pc5 * VDD_5V_DIVIDER_SCALE;
            let meas_vdd_3v3 = v_pc1 * VDD_3V3_DIVIDER_SCALE;
            let meas_vservo = v_pb1 * VSERVO_DIVIDER_SCALE;

            if !self.initialized {
                self.filt_batt_v = meas_batt_v;
                self.filt_batt_i = meas_batt_i;
                self.filt_vdd_5v = meas_vdd_5v;
                self.filt_vdd_3v3 = meas_vdd_3v3;
                self.filt_vservo = meas_vservo;
                self.initialized = true;
            } else {
                self.filt_batt_v = lpf_step(self.filt_batt_v, meas_batt_v, LPF_ALPHA);
                self.filt_batt_i = lpf_step(self.filt_batt_i, meas_batt_i, LPF_ALPHA);
                self.filt_vdd_5v = lpf_step(self.filt_vdd_5v, meas_vdd_5v, LPF_ALPHA);
                self.filt_vdd_3v3 = lpf_step(self.filt_vdd_3v3, meas_vdd_3v3, LPF_ALPHA);
                self.filt_vservo = lpf_step(self.filt_vservo, meas_vservo, LPF_ALPHA);
            }

            let batt_healthy =
                self.filt_batt_v >= BATT_HEALTHY_MIN_V && self.filt_batt_v <= BATT_HEALTHY_MAX_V;

            PowerReadings {
                batt_voltage_v: self.filt_batt_v,
                batt_current_a: self.filt_batt_i,
                vdd_5v_v: self.filt_vdd_5v,
                vdd_3v3_v: self.filt_vdd_3v3,
                vservo_v: self.filt_vservo,
                batt_healthy,
                timestamp_us: now_us,
            }
        }
    }

    /// 20 Hz 电源轨与电池 ADC 后台轮询任务（运行于 Thread Mode，零阻塞 1 kHz 实时环）
    pub async fn run_power_adc_loop(mut power_adc: Stm32PowerAdc<'static>) -> ! {
        loop {
            let cal = read_power_calibration();
            let now_us = Instant::now().as_micros();
            let readings =
                power_adc.sample(cal.volt_mult, cal.amp_per_volt, cal.amp_offset_v, now_us);
            publish_power_readings(readings);
            Timer::after(Duration::from_millis(POLL_INTERVAL_MS)).await;
        }
    }

    /// 12-bit ADC 原始计数换算为引脚电压（`[0.0, 3.3] V`）
    #[inline(always)]
    fn raw_to_volts(raw: u16) -> f32 {
        let counts = (raw as f32).min(ADC_MAX_COUNTS);
        (counts * ADC_VREF_V) / ADC_MAX_COUNTS
    }

    /// 一阶指数低通滤波递推：`y[k] = y[k-1] + alpha * (x[k] - y[k-1])`
    #[inline(always)]
    fn lpf_step(prev: f32, meas: f32, alpha: f32) -> f32 {
        prev + alpha * (meas - prev)
    }
}
#[cfg(feature = "stm32h743")]
pub use hw::*;
