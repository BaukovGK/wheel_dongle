//! Единый файл конфигурации подпроекта `stm32f411-foc`.
//!
//! Все настраиваемые константы (частоты ШИМ/FOC, делитель V_BUS, параметры моторов 2805/2204,
//! раскладка 16 каналов CD74HC4067, слоты W25Q64 Flash и USB-C отладка) собраны здесь.

use wheel_protocol::config::UART_BAUD_RATE;

use crate::mux::MuxChannelKind;

/// Частоты, периоды и тайминги жёсткого RT-контура и сервисных задач.
pub mod timing {
    /// Частота Center-Aligned SVPWM для драйверов MS8313 (выше порога слышимости).
    pub const PWM_FREQ_HZ: u32 = 25_000;
    /// Частота жёсткого RT-контура FOC + гаптики (2 кГц = бюджет 500 мкс).
    pub const FOC_LOOP_HZ: u32 = 2_000;
    pub const FOC_DT_S: f32 = 1.0 / (FOC_LOOP_HZ as f32);
    pub const FOC_BUDGET_US: u32 = 1_000_000 / FOC_LOOP_HZ;

    /// Делитель частоты телеметрии UART (`2000 Гц / 8 = 250 Гц`).
    pub const TELEMETRY_DIVIDER: u32 = 8;
    /// Частота фонового опроса `ADC1` (`V_BUS` + `CD74HC4067`).
    pub const ADC_MUX_LOOP_HZ: u32 = 100;
    /// Делитель мигания heartbeat-светодиода `PC13` (`100 Гц / 25 = 4 переключения/с`).
    pub const HEARTBEAT_DIVIDER: u32 = 25;
    /// Таймаут Watchdog связи с хостом M5Dial/ESP32 (мс).
    pub const HOST_WATCHDOG_MS: u64 = 200;
}

/// Скорости интерфейсов и размеры DMA-буферов.
pub mod comms {
    use super::UART_BAUD_RATE;

    /// Скорость `USART2` (`PA2`/`PA3`) к M5Dial / WeAct ESP32-S3-B.
    pub const HOST_UART_BAUD: u32 = UART_BAUD_RATE;
    /// Размер аппаратного кольцевого DMA1-буфера `USART2_RX`.
    pub const UART_RX_RING_BYTES: usize = 256;
    /// Частота обеих независимых шин `I2C1` / `I2C2` для AS5600 (Fast Mode 400 кГц).
    pub const I2C_AS5600_FREQ_HZ: u32 = 400_000;
    /// Частота `SPI1` (`PA4..PA7`) для встроенной 8 МБ W25Q64 NOR Flash.
    pub const SPI_FLASH_FREQ_HZ: u32 = 8_000_000;
}

/// Измерение и защиты силовой шины `V_BUS` (после повышающего Boost DC-DC).
pub mod power {
    /// Резисторы делителя напряжения на `PA0` (`V_BUS -> R_TOP -> PA0 -> R_BOT -> GND`).
    pub const VBUS_R_TOP_KOHM: f32 = 100.0;
    pub const VBUS_R_BOT_KOHM: f32 = 10.0;
    pub const VBUS_DIVIDER_RATIO: f32 = (VBUS_R_TOP_KOHM + VBUS_R_BOT_KOHM) / VBUS_R_BOT_KOHM;

    pub const ADC_VREF_V: f32 = 3.3;
    pub const ADC_MAX_COUNTS: f32 = 4095.0;

    /// Допустимое окно напряжения силовой шины моторов (мВ).
    pub const VBUS_MIN_MV: u32 = 7_500;
    pub const VBUS_MAX_MV: u32 = 28_000;
    pub const VBUS_INITIAL_MV: u32 = 12_000;
    pub const VBUS_EMA_ALPHA: f32 = 0.20;
}

/// Параметры BLDC-моторов (2805 140KV и 2204 260KV, оба 12N14P) и автокалибровки FOC.
pub mod motors {
    use super::timing::FOC_LOOP_HZ;

    pub const STEER_POLE_PAIRS: u8 = 7;
    pub const THROTTLE_POLE_PAIRS: u8 = 7;

    /// Напряжения выравнивания ротора при автокалибровке FOC:
    /// - 2805 140KV (руль, ~10..12 Ом): 2.5 В (~0.2 А)
    /// - 2204 260KV (курок, ~5.6..8 Ом): 1.8 В (~0.25 А)
    pub const STEER_CALIB_ALIGN_VOLTS: f32 = 2.5;
    pub const THROTTLE_CALIB_ALIGN_VOLTS: f32 = 1.8;

    /// Частота среза ФНЧ угловой скорости (Гц) — подавляет шум квантования AS5600.
    pub const VELOCITY_CUTOFF_HZ: f32 = 60.0;

    /// Длительность фаз автокалибровки FOC (в тиках 2 кГц цикла).
    pub const CALIB_ALIGN_TICKS: u32 = (FOC_LOOP_HZ * 400) / 1000; // 400 мс
    pub const CALIB_SWEEP_TICKS: u32 = (FOC_LOOP_HZ * 600) / 1000; // 600 мс
    pub const CALIB_RETURN_TICKS: u32 = (FOC_LOOP_HZ * 300) / 1000; // 300 мс

    /// Допуски проверки механического хода за 1 электрический оборот.
    pub const CALIB_STALL_MIN_RATIO: f32 = 0.40;
    pub const CALIB_POLE_TOL_MIN: f32 = 0.72;
    pub const CALIB_POLE_TOL_MAX: f32 = 1.28;
}

/// Конфигурация 16-канального мультиплексора `CD74HC4067` (`PA15/PB3/PB8/PB15` + `PA1`).
pub mod mux {
    use super::MuxChannelKind;

    /// Время установления сигнала на выходе CD74HC4067 через делитель 10 кОм (мкс).
    pub const SETTLE_US: u64 = 20;
    /// Количество подряд идущих подтверждений для антидребезга тумблеров.
    pub const DEBOUNCE_SAMPLES: u8 = 3;

    /// Пороги АЦП (12 бит, 0..4095) с гистерезисом для 2-позиционных тумблеров.
    pub const SW2_LOW_ADC: u16 = 1400;
    pub const SW2_HIGH_ADC: u16 = 2700;

    /// Пороги АЦП (12 бит) с гистерезисом для 3-позиционных тумблеров (0 В / 1.65 В / 3.3 В).
    pub const SW3_LOW_ADC: u16 = 900;
    pub const SW3_MID_MIN_ADC: u16 = 1350;
    pub const SW3_MID_MAX_ADC: u16 = 2750;
    pub const SW3_HIGH_ADC: u16 = 3200;

    /// Коэффициент EMA-фильтрации для аналоговых потенциометров (`AnalogPot`).
    pub const ANALOG_EMA_ALPHA: f32 = 0.25;

    /// Декларативная раскладка входов `C0..C15` мультиплексора CD74HC4067:
    /// - `C0..C3`: четыре 3-позиционных тумблера (КПП/дифференциал/свет/режим) -> `aux[0..3]`
    /// - `C4..C7`: четыре 2-позиционных тумблера/кнопки -> `buttons[0..3]` + `aux[4..7]`
    /// - `C8..C15`: резерв (можно назначить `AnalogPot` или дополнительные кнопки)
    pub const CHANNEL_LAYOUT: [MuxChannelKind; 16] = [
        MuxChannelKind::Switch3Pos {
            aux_slot: 0,
            invert: false,
        },
        MuxChannelKind::Switch3Pos {
            aux_slot: 1,
            invert: false,
        },
        MuxChannelKind::Switch3Pos {
            aux_slot: 2,
            invert: false,
        },
        MuxChannelKind::Switch3Pos {
            aux_slot: 3,
            invert: false,
        },
        MuxChannelKind::Switch2Pos {
            button_bit: 0,
            aux_slot: Some(4),
            invert: false,
        },
        MuxChannelKind::Switch2Pos {
            button_bit: 1,
            aux_slot: Some(5),
            invert: false,
        },
        MuxChannelKind::Switch2Pos {
            button_bit: 2,
            aux_slot: Some(6),
            invert: false,
        },
        MuxChannelKind::Switch2Pos {
            button_bit: 3,
            aux_slot: Some(7),
            invert: false,
        },
        MuxChannelKind::Unused,
        MuxChannelKind::Unused,
        MuxChannelKind::Unused,
        MuxChannelKind::Unused,
        MuxChannelKind::Unused,
        MuxChannelKind::Unused,
        MuxChannelKind::Unused,
        MuxChannelKind::Unused,
    ];
}

/// Параметры энергонезависимой памяти `W25Q64` (8 МБ SPI1 NOR Flash, A/B ping-pong секторы).
pub mod storage {
    pub const FLASH_MAGIC: u32 = 0x5748_4431; // "WHD1"
    pub const FLASH_SCHEMA_VERSION: u16 = 1;
    pub const SLOT_A_ADDR: u32 = 0x0000_0000;
    pub const SLOT_B_ADDR: u32 = 0x0000_1000;
    pub const PAGE_SIZE: usize = 256;
    pub const MAX_SLOT_BYTES: usize = 512;
}

/// Параметры отладочной USB-C консоли (`feature = "debug-usb"`).
#[cfg(feature = "debug-usb")]
pub mod usb_debug {
    pub const USB_VID: u16 = 0x1209;
    pub const USB_PID: u16 = 0xF0C1;
    pub const USB_MANUFACTURER: &str = "WheelDongle";
    pub const USB_PRODUCT: &str = "STM32F411 FOC Debug Console";
    pub const USB_SERIAL: &str = "WD-F411-01";
    pub const USB_MAX_POWER_MA: u16 = 100;

    pub const STREAM_HZ: u64 = 10;
    pub const TEST_PULSE_MV: i16 = 1_500;
    pub const TEST_PULSE_DECAY_MS: u16 = 80;
}
