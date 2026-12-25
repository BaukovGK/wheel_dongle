//! Общие константы контракта между подпроектами `stm32f411-foc` и `m5dial-host`.
//! Изменение значений здесь автоматически синхронизирует оба контроллера.

/// Единая скорость шины UART между STM32F411 (USART2) и ESP32-S3 (UART1).
pub const UART_BAUD_RATE: u32 = 1_000_000;

/// Максимальный размер одного сериализованного пакета до COBS (включая 2 байта CRC-16).
pub const MAX_RAW_PACKET_SIZE: usize = 192;
/// Максимальный размер кадра после COBS + завершающий разделитель `0x00`.
pub const MAX_WIRE_FRAME_SIZE: usize = MAX_RAW_PACKET_SIZE + (MAX_RAW_PACKET_SIZE / 254) + 2;

/// Максимальное нормализованное значение логической оси (`-32767..=+32767`).
pub const AXIS_NORM_MAX: i16 = 32_767;

/// Безопасные верхние границы live-тюнинга напряжения моторов (под Mini FOC MS8313):
/// - Руль (2805 140KV, R ≈ 10..12 Ом): до 7.5 В
/// - Курок (2204 260KV, R ≈ 5.6..8 Ом): до 4.5 В
pub const STEER_MAX_VOLT_LIMIT: f32 = 7.5;
pub const THROTTLE_MAX_VOLT_LIMIT: f32 = 4.5;
pub const MIN_VOLT_LIMIT: f32 = 1.0;

/// Границы параметров live-тюнинга (единые для UI M5Dial и отладочной консоли STM32).
pub const TUNING_RANGE_MIN_DEG: f32 = 15.0;
pub const TUNING_RANGE_MAX_DEG: f32 = 540.0;
pub const TUNING_SPRING_MAX: f32 = 6.0;
pub const TUNING_WALL_MIN: f32 = 2.0;
pub const TUNING_WALL_MAX: f32 = 35.0;
pub const TUNING_DAMP_MAX: f32 = 0.4;
pub const TUNING_FRICTION_MAX: f32 = 0.8;
pub const TUNING_EXPO_MIN: f32 = -0.8;
pub const TUNING_EXPO_MAX: f32 = 0.85;

/// Опорные пороги одного элемента Li-Ion (мВ) для расчёта % заряда и защит.
pub const BATTERY_CELL_EMPTY_MV: u16 = 3_000;
pub const BATTERY_CELL_CRITICAL_MV: u16 = 3_100;
pub const BATTERY_CELL_LOW_WARN_MV: u16 = 3_350;
pub const BATTERY_CELL_FULL_MV: u16 = 4_180;
