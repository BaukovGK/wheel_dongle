use wheel_protocol::{
    AxisId, FfbFrame, ImpulseEffect, RadioControlPacket, RadioTelemetryPacket, RumbleEffect,
    TelemetryFast,
};

/// Режим вывода управляющих сигналов аппаратуры.
///
/// Примечание: BLE HID и ESP-NOW используют общий радиомодуль 2.4 ГГц ESP32-S3,
/// поэтому они разведены в отдельные взаимоисключающие режимы (`BLE` vs `RC`/`HYB`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputMode {
    /// Только проводной USB-C HID джойстик для ПК (250 Гц).
    UsbHid,
    /// Беспроводной Bluetooth LE джойстик (BLE HOGP) для ПК, Android, iOS, macOS, Linux.
    BleHid,
    /// Управление колёсным транспортом по ESP-NOW.
    EspNow,
    /// Одновременный вывод (USB-C HID + радиоканал ESP-NOW / телеметрия).
    Hybrid,
}

impl OutputMode {
    pub const fn short_label(self) -> &'static str {
        match self {
            Self::UsbHid => "USB",
            Self::BleHid => "BLE",
            Self::EspNow => "RC",
            Self::Hybrid => "HYB",
        }
    }

    pub const fn next(self) -> Self {
        match self {
            Self::UsbHid => Self::BleHid,
            Self::BleHid => Self::EspNow,
            Self::EspNow => Self::Hybrid,
            Self::Hybrid => Self::UsbHid,
        }
    }

    pub const fn uses_usb(self) -> bool {
        matches!(self, Self::UsbHid | Self::Hybrid)
    }

    pub const fn uses_ble(self) -> bool {
        matches!(self, Self::BleHid)
    }

    pub const fn uses_esp_now(self) -> bool {
        matches!(self, Self::EspNow | Self::Hybrid)
    }
}

/// Состояние подключения Bluetooth LE HID (HOGP) джойстика.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BleLinkState {
    /// Радио BLE выключено или режим `BLE` не выбран (либо прошивка собрана без фичи `ble-hid`).
    #[default]
    Disabled,
    /// Режим рекламы/поиска (устройство видно как `WheelDongle BLE` для сопряжения).
    Advertising,
    /// Активное подключение к ПК / телефону / планшету.
    Connected,
}

impl BleLinkState {
    pub const fn short_label(self) -> &'static str {
        match self {
            Self::Disabled => "OFF",
            Self::Advertising => "ADV",
            Self::Connected => "OK",
        }
    }
}

/// Формирует управляющий радиопакет ESP-NOW из телеметрии осей STM32 и тумблеров CD74HC4067.
pub fn build_radio_control(t: &TelemetryFast, seq: u16, profile_id: u8) -> RadioControlPacket {
    RadioControlPacket {
        seq,
        steer: t.steer_norm,
        throttle: t.throttle_norm,
        aux: [t.aux[0], t.aux[1], t.aux[2], t.aux[3]],
        buttons: t.buttons_mask,
        profile_id,
    }
}

/// Преобразует телеметрию колёсного транспорта (ESP-NOW RX) в кадр тактильной отдачи FFB
/// для отправки на STM32F411.
pub fn telemetry_to_ffb(rt: &RadioTelemetryPacket, seq: u16) -> FfbFrame {
    let speed_abs = rt.speed_cm_s.unsigned_abs();
    let steer_gain_pct = (100u32 + (speed_abs as u32 * 80) / 1000).min(200) as u8;
    let steer_const_mv = ((rt.steering_load as i32 * 1500) / 1000).clamp(-2000, 2000) as i16;

    let throttle_rumble = if rt.wheel_slip_pct > 15 {
        RumbleEffect {
            freq_hz_x10: 280,
            amplitude_mv: ((rt.wheel_slip_pct as u16) * 8).min(800),
            duration_ms: 120,
        }
    } else {
        RumbleEffect::default()
    };

    let steer_impulse = if rt.impact_mg > 1500 {
        ImpulseEffect {
            force_mv: ((rt.impact_mg as i32 / 2).min(2000)) as i16,
            decay_ms: 60,
        }
    } else {
        ImpulseEffect::default()
    };

    let mut frame = FfbFrame {
        seq,
        steer_const_mv,
        throttle_const_mv: 0,
        steer_gain_pct,
        rumble: [RumbleEffect::default(); 2],
        impulse: [ImpulseEffect::default(); 2],
    };
    frame.rumble[AxisId::Throttle.index()] = throttle_rumble;
    frame.impulse[AxisId::Steering.index()] = steer_impulse;
    frame
}
