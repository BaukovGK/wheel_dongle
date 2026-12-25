use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Ticker};
use esp_hal::gpio::Input;
use wheel_host_core::TouchGesture;

use crate::config::input::{
    BTN_BOOTLOADER_HOLD_MS, BTN_DEBOUNCE_MS, BTN_DOUBLE_CLICK_MS, BTN_LONG_PRESS_MS,
};
#[cfg(feature = "board-m5dial")]
use crate::config::input::{ENCODER_POLL_HZ, ENCODER_STEPS_PER_DETENT};
#[cfg(feature = "board-weact-s3b")]
use crate::config::input::WEACT_BTN_POLL_HZ;

/// События пользовательского ввода (кольцо энкодера + кнопка экрана / BOOT + жесты FT3267).
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InputEvent {
    /// Поворот кольца M5Dial на `delta` щелчков (±1..).
    EncoderTurn(i32),
    /// Короткое нажатие кнопки (< 700 мс).
    ButtonClick,
    /// Длинное нажатие кнопки (>= 700 мс): смена режима или возврат на дашборд.
    ButtonLongPress,
    /// Сверхдлинное удержание кнопки (>= 4 с): аварийный вход в ROM USB Download Bootloader.
    ButtonBootloaderHold,
    /// Двойной клик (< 350 мс): мгновенный E-Stop.
    ButtonDoubleClick,
    /// Жест ёмкостного тачскрина FT3267 (тап или смахивание в 4 направлениях).
    Touch(TouchGesture),
}

static INPUT_QUEUE: Channel<CriticalSectionRawMutex, InputEvent, 16> = Channel::new();

pub struct InputBridge;

impl InputBridge {
    #[inline]
    pub fn try_pop() -> Option<InputEvent> {
        INPUT_QUEUE.try_receive().ok()
    }

    #[cfg(feature = "board-m5dial")]
    #[inline]
    pub fn try_push(ev: InputEvent) {
        let _ = INPUT_QUEUE.try_send(ev);
    }
}

/// Таблица переходов квадратурного энкодера (код Грея, устойчив к дребезгу контактов).
#[cfg(feature = "board-m5dial")]
const QUAD_LUT: [i8; 16] = [
    0, -1, 1, 0, // prev = 00
    1, 0, 0, -1, // prev = 01
    -1, 0, 0, 1, // prev = 10
    0, 1, -1, 0, // prev = 11
];

/// Задача опроса поворотного кольца M5Dial (`GPIO 40`/`41`, 64 щелчка/оборот, 1 переход/щелчок) и кнопки (`GPIO 42`).
#[cfg(feature = "board-m5dial")]
#[embassy_executor::task]
pub async fn m5dial_input_task(
    enc_a: Input<'static>,
    enc_b: Input<'static>,
    btn: Input<'static>,
) {
    let mut ticker = Ticker::every(Duration::from_hz(ENCODER_POLL_HZ));
    let mut prev_ab: u8 = ((enc_a.is_high() as u8) << 1) | (enc_b.is_high() as u8);
    let mut sample_ab: u8 = prev_ab;
    let mut stable_ticks: u8 = 2;
    let mut quad_accum: i8 = 0;

    let mut btn_fsm = ButtonFsm::new();

    loop {
        ticker.next().await;

        let raw_ab: u8 = ((enc_a.is_high() as u8) << 1) | (enc_b.is_high() as u8);
        if raw_ab != sample_ab {
            sample_ab = raw_ab;
            stable_ticks = 0;
        } else if stable_ticks < 2 {
            stable_ticks += 1;
            if stable_ticks == 2 && sample_ab != prev_ab {
                let idx = ((prev_ab << 2) | sample_ab) as usize;
                prev_ab = sample_ab;

                let step = QUAD_LUT[idx];
                if step != 0 {
                    quad_accum += step;
                    if quad_accum >= ENCODER_STEPS_PER_DETENT {
                        quad_accum = 0;
                        let _ = INPUT_QUEUE.try_send(InputEvent::EncoderTurn(1));
                    } else if quad_accum <= -ENCODER_STEPS_PER_DETENT {
                        quad_accum = 0;
                        let _ = INPUT_QUEUE.try_send(InputEvent::EncoderTurn(-1));
                    }
                }
            }
        }

        if let Some(ev) = btn_fsm.update(btn.is_low(), Instant::now()) {
            let _ = INPUT_QUEUE.try_send(ev);
        }
    }
}

/// Упрощённая задача ввода для макетки WeAct ESP32-S3-B (кнопка BOOT `GPIO 0`).
#[cfg(feature = "board-weact-s3b")]
#[embassy_executor::task]
pub async fn weact_input_task(btn: Input<'static>) {
    let mut ticker = Ticker::every(Duration::from_hz(WEACT_BTN_POLL_HZ));
    let mut btn_fsm = ButtonFsm::new();

    loop {
        ticker.next().await;
        if let Some(ev) = btn_fsm.update(btn.is_low(), Instant::now()) {
            let _ = INPUT_QUEUE.try_send(ev);
        }
    }
}

/// Конечный автомат кнопки: короткий клик, длинное нажатие, двойной клик.
struct ButtonFsm {
    pressed: bool,
    press_start: Instant,
    long_fired: bool,
    boot_fired: bool,
    pending_single: Option<Instant>,
}

impl ButtonFsm {
    const fn new() -> Self {
        Self {
            pressed: false,
            press_start: Instant::MIN,
            long_fired: false,
            boot_fired: false,
            pending_single: None,
        }
    }

    fn update(&mut self, is_down: bool, now: Instant) -> Option<InputEvent> {
        if is_down && !self.pressed {
            self.pressed = true;
            self.press_start = now;
            self.long_fired = false;
            self.boot_fired = false;
            return None;
        }

        if is_down && self.pressed {
            let held = now.saturating_duration_since(self.press_start);
            if !self.long_fired && held >= Duration::from_millis(BTN_LONG_PRESS_MS) {
                self.long_fired = true;
                self.pending_single = None;
                return Some(InputEvent::ButtonLongPress);
            }
            if !self.boot_fired && held >= Duration::from_millis(BTN_BOOTLOADER_HOLD_MS) {
                self.boot_fired = true;
                return Some(InputEvent::ButtonBootloaderHold);
            }
            return None;
        }

        if !is_down && self.pressed {
            self.pressed = false;
            let held = now.saturating_duration_since(self.press_start);
            if self.long_fired || held < Duration::from_millis(BTN_DEBOUNCE_MS) {
                return None;
            }
            if let Some(prev_release) = self.pending_single.take() {
                if now.saturating_duration_since(prev_release)
                    <= Duration::from_millis(BTN_DOUBLE_CLICK_MS)
                {
                    return Some(InputEvent::ButtonDoubleClick);
                }
            }
            self.pending_single = Some(now);
            return None;
        }

        if let Some(release_at) = self.pending_single {
            if now.saturating_duration_since(release_at)
                > Duration::from_millis(BTN_DOUBLE_CLICK_MS)
            {
                self.pending_single = None;
                return Some(InputEvent::ButtonClick);
            }
        }
        None
    }
}
