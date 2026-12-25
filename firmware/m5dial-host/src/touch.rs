#![cfg(feature = "board-m5dial")]

use embassy_time::{Duration, Ticker};
use esp_hal::gpio::Input;
use esp_hal::i2c::master::I2c;
use esp_hal::Blocking;
use log::info;
use wheel_host_core::GestureRecognizer;

use crate::config::input::{FT3267_ADDR, TOUCH_POLL_HZ};
use crate::input::{InputBridge, InputEvent};

const REG_TD_STATUS: u8 = 0x02;

/// Компактный драйвер ёмкостного тачскрина FT3267 (240×240) для M5Dial.
pub struct Ft3267Touch<'d> {
    i2c: I2c<'d, Blocking>,
}

impl<'d> Ft3267Touch<'d> {
    pub fn new(i2c: I2c<'d, Blocking>) -> Self {
        Self { i2c }
    }

    /// Считывает координаты первой точки касания `(x, y)` или `None`, если палец отпущен.
    pub fn read_point(&mut self) -> Option<(u16, u16)> {
        let mut buf = [0u8; 5];
        embedded_hal::i2c::I2c::write_read(&mut self.i2c, FT3267_ADDR, &[REG_TD_STATUS], &mut buf)
            .ok()?;

        let touch_points = buf[0] & 0x0F;
        if touch_points == 0 {
            return None;
        }
        let x = ((((buf[1] & 0x0F) as u16) << 8) | (buf[2] as u16)).min(239);
        let y = ((((buf[3] & 0x0F) as u16) << 8) | (buf[4] as u16)).min(239);
        Some((x, y))
    }
}

/// Фоновая задача опроса тачскрина FT3267 (50 Гц) с распознаванием тапов и свайпов 4 направлений.
#[embassy_executor::task]
pub async fn ft3267_touch_task(i2c: I2c<'static, Blocking>, touch_int: Input<'static>) {
    let mut touch = Ft3267Touch::new(i2c);
    let mut recognizer = GestureRecognizer::new();
    let mut ticker = Ticker::every(Duration::from_hz(TOUCH_POLL_HZ));
    let mut tracking = false;

    info!("FT3267 capacitive touch ready on internal I2C1 (GPIO11/12, INT=GPIO14)");

    loop {
        ticker.next().await;

        // Опрашиваем I2C, когда INT активен (LOW) или пока отслеживаем отпускание пальца
        let sample = if touch_int.is_low() || tracking {
            touch.read_point()
        } else {
            None
        };
        tracking = sample.is_some();

        if let Some(gesture) = recognizer.update(sample) {
            InputBridge::try_push(InputEvent::Touch(gesture));
        }
    }
}
