//! Единый файл конфигурации подпроекта `m5dial-host` (M5Dial и WeAct ESP32-S3-B).
//!
//! Все настройки интерфейсов (UART/I2C/SPI), USB-C HID, датчика батареи INA219,
//! таймингов энкодера/кнопки/тачскрина FT3267 и частоты обновления экрана собраны здесь.

use wheel_protocol::config::UART_BAUD_RATE;

/// Скорости шин и тайминги связи с подпроектом `stm32f411-foc`.
pub mod comms {
    use super::UART_BAUD_RATE;

    /// Скорость `UART1` (Port B: `GPIO 1`/`GPIO 2`) к STM32F411 (синхронизирована через `protocol`).
    pub const STM_UART_BAUD: u32 = UART_BAUD_RATE;
    /// Частота отправки Keepalive / FFB кадров на STM32 (Гц).
    pub const STM_KEEPALIVE_HZ: u64 = 50;
    /// Начальная задержка перед отправкой стартового профиля на STM32 (мс).
    pub const STM_STARTUP_DELAY_MS: u64 = 250;
    /// Таймаут индикации потери связи `NO STM` на экране (мс).
    pub const STM_RX_TIMEOUT_MS: u64 = 500;

    /// Частота внешнего `I2C0` Port A (`GPIO 13`/`15`, датчик батареи INA219), кГц.
    pub const I2C_PORT_A_KHZ: u32 = 400;
    /// Частота внутреннего `I2C1` (`GPIO 11`/`12`, тачскрин FT3267), кГц.
    #[cfg(feature = "board-m5dial")]
    pub const I2C_INTERNAL_KHZ: u32 = 400;
    /// Частота `SPI2` круглого TFT-дисплея GC9A01, МГц.
    #[cfg(feature = "board-m5dial")]
    pub const SPI_DISPLAY_MHZ: u32 = 40;
}

/// Идентификаторы и параметры нативного USB-C OTG HID-джойстика (`GPIO 19`/`20`).
pub mod usb_hid {
    pub const USB_VID: u16 = 0x1209;
    pub const USB_PID: u16 = 0xF0C2;
    pub const USB_MANUFACTURER: &str = "WheelDongle";
    pub const USB_PRODUCT: &str = "WheelDongle FOC Racing Wheel";
    pub const USB_SERIAL: &str = "WD-S3-01";
    pub const USB_MAX_POWER_MA: u16 = 250;
    /// Период опроса ПК (4 мс = 250 Гц).
    pub const HID_POLL_MS: u8 = 4;
}

/// Параметры датчика напряжения/тока АКБ `INA219` на Port A.
pub mod battery {
    /// 7-битный I2C-адрес модуля INA219 (`A0=GND`, `A1=GND`).
    pub const INA219_ADDR: u8 = 0x40;
    /// Сопротивление шунта на модуле INA219 (мОм; стандартный R100 = 100 мОм -> до 3.2 А).
    pub const INA219_SHUNT_MOHM: u16 = 100;
    /// Частота опроса INA219 (Гц).
    pub const POLL_HZ: u64 = 4;
    /// Число подряд идущих критических замеров (8 × 250 мс = 2 с) до автоотключения моторов.
    pub const CRITICAL_BATTERY_STREAK: u8 = 8;
}

/// Тайминги пользовательского ввода (кольцо энкодера, кнопка экрана / BOOT, тачскрин FT3267).
pub mod input {
    /// Частота опроса квадратурного кольца M5Dial (`GPIO 40`/`41`), Гц.
    #[cfg(feature = "board-m5dial")]
    pub const ENCODER_POLL_HZ: u64 = 1_000;
    /// Число квадратурных переходов на 1 тактильный щелчок (у кольца M5Dial 1 переход = 1 щелчок).
    #[cfg(feature = "board-m5dial")]
    pub const ENCODER_STEPS_PER_DETENT: i8 = 1;
    /// Частота опроса кнопки BOOT (`GPIO 0`) на WeAct ESP32-S3-B, Гц.
    #[cfg(feature = "board-weact-s3b")]
    pub const WEACT_BTN_POLL_HZ: u64 = 200;

    pub const BTN_LONG_PRESS_MS: u64 = 700;
    pub const BTN_BOOTLOADER_HOLD_MS: u64 = 4_000;
    pub const BTN_DOUBLE_CLICK_MS: u64 = 350;
    pub const BTN_DEBOUNCE_MS: u64 = 30;

    /// 7-битный адрес и частота опроса тачскрина FT3267 (внутренний I2C1).
    #[cfg(feature = "board-m5dial")]
    pub const FT3267_ADDR: u8 = 0x38;
    #[cfg(feature = "board-m5dial")]
    pub const TOUCH_POLL_HZ: u64 = 50;
}

/// Параметры главного цикла интеграции и дисплея GC9A01.
pub mod ui {
    pub const MAIN_LOOP_HZ: u64 = 100;
    #[cfg(feature = "board-m5dial")]
    pub const DISPLAY_WIDTH: u16 = 240;
    #[cfg(feature = "board-m5dial")]
    pub const DISPLAY_HEIGHT: u16 = 240;
    /// Делитель фоновой перерисовки дисплея (`100 Гц / 10 = 10 Гц`, плюс мгновенно по событию).
    #[cfg(feature = "board-m5dial")]
    pub const DISPLAY_REFRESH_DIV: u32 = 10;
    /// Включить звуковые подтверждения пьезо-баззера M5Dial (`GPIO 3`).
    #[cfg(feature = "board-m5dial")]
    pub const BUZZER_ENABLED: bool = true;
    /// Делитель лога статуса в консоль (`100 Гц / 200 = раз в 2 секунды`).
    pub const LOG_STATUS_DIV: u32 = 200;
}

/// Параметры беспроводного Bluetooth LE HID-джойстика (HOGP, фича `ble-hid`).
#[allow(dead_code)]
pub mod ble_hid {
    /// Имя Bluetooth-устройства, видимое в Windows / Android / iOS / Linux (<= 15 байт для AD-пакета).
    pub const BLE_DEVICE_NAME: &str = "WheelDongle BLE";
    /// Версия прошивки в PnP ID (`0x0100` = v1.0.0).
    pub const BLE_HID_VERSION: u16 = 0x0100;
    /// Максимальная частота отправки GATT-уведомлений HID (Гц; соответствует интервалу ~10 мс).
    pub const BLE_NOTIFY_HZ: u64 = 100;
    /// Запрашиваемый минимальный интервал соединения BLE (мкс; 7500 мкс = 7.5 мс, минимум стандарта BLE).
    pub const BLE_CONN_MIN_US: u64 = 7_500;
    /// Запрашиваемый максимальный интервал соединения BLE (мкс; 15000 мкс = 15 мс).
    pub const BLE_CONN_MAX_US: u64 = 15_000;
    /// Интервал рекламы BLE при ожидании сопряжения (мс).
    pub const BLE_ADV_INTERVAL_MS: u64 = 100;
    /// Размер кучи `esp-alloc` для контроллера BLE `esp-wifi` (байт; 72 КБ — рекомендация Espressif).
    pub const BLE_HEAP_BYTES: usize = 72 * 1024;
    /// Статический случайный адрес BLE (два старших бита MSB `0xD0` = `11`, по стандарту BLE Core).
    /// Фиксированный адрес позволяет ОС запоминать сопряжение (Bonding) между перезагрузками.
    pub const BLE_STATIC_ADDR: [u8; 6] = [0xC2, 0xF0, 0x09, 0x12, 0x57, 0xD0];
}

/// Параметры радиоканала ESP-NOW к колёсному транспорту.
pub mod radio {
    /// Частота отправки пакетов управления `RadioControlPacket` в режиме `RC` / `HYB` (Гц).
    pub const ESPNOW_TX_HZ: u64 = 100;
    /// MAC-адрес приёмника на машине (`FF:FF:FF:FF:FF:FF` — широковещательный для быстрого старта без биндинга).
    pub const PEER_MAC: [u8; 6] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF];
}
