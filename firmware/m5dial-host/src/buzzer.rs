#![cfg(feature = "board-m5dial")]

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::Timer;
use esp_hal::gpio::Output;

use crate::config::ui::BUZZER_ENABLED;

/// Короткие звуковые паттерны встроенного пьезо-баззера M5Dial (`GPIO 3`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BeepKind {
    /// Короткий тихий щелчок энкодера / кнопки (3 мс).
    Tick,
    /// Подтверждение сохранения профиля / смены режима (двойной короткий бип).
    Confirm,
    /// Предупреждение E-STOP или критического разряда АКБ.
    Alert,
}

static BEEP_QUEUE: Channel<CriticalSectionRawMutex, BeepKind, 4> = Channel::new();

pub struct BuzzerBridge;

impl BuzzerBridge {
    #[inline]
    pub fn play(kind: BeepKind) {
        if BUZZER_ENABLED {
            let _ = BEEP_QUEUE.try_send(kind);
        }
    }
}

/// Фоновая задача генерации тонов на пьезо-баззере M5Dial (`GPIO 3`).
#[embassy_executor::task]
pub async fn buzzer_task(mut pin: Output<'static>) {
    pin.set_low();
    loop {
        match BEEP_QUEUE.receive().await {
            BeepKind::Tick => {
                tone_burst(&mut pin, 2_500, 3).await;
            }
            BeepKind::Confirm => {
                tone_burst(&mut pin, 2_200, 25).await;
                Timer::after_millis(30).await;
                tone_burst(&mut pin, 3_000, 35).await;
            }
            BeepKind::Alert => {
                for _ in 0..3 {
                    tone_burst(&mut pin, 1_800, 60).await;
                    Timer::after_millis(40).await;
                }
            }
        }
    }
}

async fn tone_burst(pin: &mut Output<'_>, freq_hz: u64, duration_ms: u64) {
    let half_period_us = (500_000 / freq_hz.max(200)).max(50);
    let cycles = (duration_ms * 1_000) / (half_period_us * 2);
    for _ in 0..cycles.max(1) {
        pin.set_high();
        Timer::after_micros(half_period_us).await;
        pin.set_low();
        Timer::after_micros(half_period_us).await;
    }
}
