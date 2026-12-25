use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllPDiv, PllPreDiv, PllQDiv, PllSource, Sysclk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::Config;

use crate::config::power::{ADC_MAX_COUNTS, ADC_VREF_V, VBUS_DIVIDER_RATIO};

#[cfg(all(feature = "hse-25mhz", feature = "hse-8mhz"))]
compile_error!("Выберите только одну фичу кварца: `hse-25mhz` или `hse-8mhz`.");

#[cfg(not(any(feature = "hse-25mhz", feature = "hse-8mhz")))]
compile_error!("Укажите фичу кварца: `hse-25mhz` или `hse-8mhz`.");

/// Конфигурация тактирования STM32F411CEU6 (WeAct BlackPill):
/// - `SYSCLK = 96 МГц` (одинаково для HSE 8 МГц и 25 МГц!)
/// - `APB1 = 48 МГц` (таймеры `TIM2/TIM3` тактируются 96 МГц)
/// - `APB2 = 96 МГц` (таймер `TIM1` тактируется 96 МГц)
/// - `PLL48 = 48 МГц` (точный клок для `USB_OTG_FS`)
pub fn rcc_config() -> Config {
    let mut cfg = Config::default();

    #[cfg(feature = "hse-25mhz")]
    let (hse_hz, prediv) = (Hertz(25_000_000), PllPreDiv::DIV25);

    #[cfg(feature = "hse-8mhz")]
    let (hse_hz, prediv) = (Hertz(8_000_000), PllPreDiv::DIV8);

    cfg.rcc.hse = Some(Hse {
        freq: hse_hz,
        mode: HseMode::Oscillator,
    });
    cfg.rcc.pll_src = PllSource::HSE;
    cfg.rcc.pll = Some(Pll {
        prediv,
        mul: embassy_stm32::rcc::PllMul::MUL192,
        divp: Some(PllPDiv::DIV2), // 192 / 2 = 96 МГц
        divq: Some(PllQDiv::DIV4), // 192 / 4 = 48 МГц (USB)
        divr: None,
    });
    cfg.rcc.sys = Sysclk::PLL1_P;
    cfg.rcc.ahb_pre = AHBPrescaler::DIV1;
    cfg.rcc.apb1_pre = APBPrescaler::DIV2;
    cfg.rcc.apb2_pre = APBPrescaler::DIV1;
    cfg
}

/// Переводит 12-битный отсчёт АЦП с `PA0` в напряжение силовой шины (В).
#[inline]
pub fn adc_to_vbus_volts(raw: u16) -> f32 {
    (raw as f32 / ADC_MAX_COUNTS) * ADC_VREF_V * VBUS_DIVIDER_RATIO
}
