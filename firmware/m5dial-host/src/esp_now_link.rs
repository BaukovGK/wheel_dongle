use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Ticker};
use log::{debug, info};
use wheel_host_core::{build_radio_control, telemetry_to_ffb};
use wheel_protocol::{
    encode_frame, RadioControlPacket, RadioTelemetryPacket, TelemetryFast, MAX_WIRE_FRAME_SIZE,
};

use crate::config::radio::{ESPNOW_TX_HZ, PEER_MAC};
use crate::stm_link::StmLink;

/// Последний пакет управления, предназначенный для отправки по ESP-NOW (в режимах `RC` / `HYB`).
static RADIO_TX_SIGNAL: Signal<CriticalSectionRawMutex, RadioControlPacket> = Signal::new();

/// Входящий пакет телеметрии от колёсного транспорта (для трансляции в FFB на STM32).
static RADIO_RX_SIGNAL: Signal<CriticalSectionRawMutex, RadioTelemetryPacket> = Signal::new();

/// Высокоуровневый интерфейс радиоканала ESP-NOW (модульный блок конструктора).
///
/// На Этапе 5 внутрь `esp_now_task` подключается транспорт `esp-wifi::esp_now` —
/// весь остальной код хоста (`main.rs`, `ui.rs`, `stm_link.rs`) при этом не меняется.
pub struct RadioBridge;

impl RadioBridge {
    #[inline]
    pub fn publish_control(t: &TelemetryFast, seq: u16, profile_id: u8) {
        let pkt = build_radio_control(t, seq, profile_id);
        RADIO_TX_SIGNAL.signal(pkt);
    }

    #[allow(dead_code)]
    #[inline]
    pub fn push_vehicle_telemetry(rt: RadioTelemetryPacket) {
        RADIO_RX_SIGNAL.signal(rt);
    }
}

/// Фоновая задача радиоканала ESP-NOW: упаковывает `RadioControlPacket` и транслирует
/// обратную телеметрию от машины в `FfbFrame` для `stm32f411-foc`.
#[embassy_executor::task]
pub async fn esp_now_task() {
    info!(
        "ESP-NOW RadioBridge ready (target {:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X} @ {} Hz)",
        PEER_MAC[0], PEER_MAC[1], PEER_MAC[2], PEER_MAC[3], PEER_MAC[4], PEER_MAC[5], ESPNOW_TX_HZ
    );

    let mut ticker = Ticker::every(Duration::from_hz(ESPNOW_TX_HZ));
    let mut ffb_seq: u16 = 0;
    let mut wire = [0u8; MAX_WIRE_FRAME_SIZE];

    loop {
        ticker.next().await;

        // 1. Сериализуем свежий пакет управления (готов к передаче через esp_now.send_async)
        if let Some(ctrl) = RADIO_TX_SIGNAL.try_take() {
            if let Ok(len) = encode_frame(&ctrl, &mut wire) {
                debug!(
                    "ESP-NOW TX seq={} steer={} thr={} ({} bytes)",
                    ctrl.seq, ctrl.steer, ctrl.throttle, len
                );
            }
        }

        // 2. Если пришла телеметрия с машины -> мгновенно пересчитываем FFB для STM32
        if let Some(vt) = RADIO_RX_SIGNAL.try_take() {
            ffb_seq = ffb_seq.wrapping_add(1);
            let ffb = telemetry_to_ffb(&vt, ffb_seq);
            StmLink::send_ffb(ffb);
        }
    }
}
