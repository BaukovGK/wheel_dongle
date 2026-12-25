use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Ticker};
use esp_hal::uart::{UartRx, UartTx};
use esp_hal::Async;
use log::{info, warn};
use wheel_protocol::{
    decode_frame, encode_frame, AxisConfig, AxisId, FfbFrame, HostToStm, StmToHost, StreamDecoder,
    SystemCommand, TelemetryFast, MAX_WIRE_FRAME_SIZE,
};

use crate::config::comms::{STM_KEEPALIVE_HZ, STM_STARTUP_DELAY_MS};

static LATEST_TELEMETRY: Signal<CriticalSectionRawMutex, TelemetryFast> = Signal::new();
static STM_TX_QUEUE: Channel<CriticalSectionRawMutex, HostToStm, 8> = Channel::new();

/// Высокоуровневый интерфейс связи хоста (M5Dial / WeAct S3-B) с контроллером STM32F411.
pub struct StmLink;

impl StmLink {
    /// Забирает последний пришедший пакет телеметрии (неблокирующе).
    pub fn try_take_telemetry() -> Option<TelemetryFast> {
        LATEST_TELEMETRY.try_take()
    }

    /// Ожидает следующий пакет телеметрии от STM32 (250 Гц).
    #[allow(dead_code)]
    pub async fn wait_telemetry() -> TelemetryFast {
        LATEST_TELEMETRY.wait().await
    }

    pub fn send_axis_config(cfg: AxisConfig) {
        let _ = STM_TX_QUEUE.try_send(HostToStm::SetAxisConfig(cfg));
    }

    pub fn send_ffb(ffb: FfbFrame) {
        let _ = STM_TX_QUEUE.try_send(HostToStm::Ffb(ffb));
    }

    pub fn enable_motors(seq: u16, enabled: bool) {
        let _ = STM_TX_QUEUE.try_send(HostToStm::Command {
            seq,
            cmd: SystemCommand::EnableMotors(enabled),
        });
    }

    pub fn set_center(seq: u16, axis: AxisId) {
        let _ = STM_TX_QUEUE.try_send(HostToStm::Command {
            seq,
            cmd: SystemCommand::SetMechanicalCenter(axis),
        });
    }

    pub fn start_calibration(seq: u16, axis: AxisId) {
        let _ = STM_TX_QUEUE.try_send(HostToStm::Command {
            seq,
            cmd: SystemCommand::StartFocCalibration(axis),
        });
    }

    pub fn emergency_stop(seq: u16) {
        let _ = STM_TX_QUEUE.try_send(HostToStm::Command {
            seq,
            cmd: SystemCommand::EmergencyStop,
        });
    }

    pub fn save_to_flash(seq: u16) {
        let _ = STM_TX_QUEUE.try_send(HostToStm::Command {
            seq,
            cmd: SystemCommand::SaveCalibrationToFlash,
        });
    }
}

/// Асинхронная задача отправки COBS+CRC кадров на STM32F411.
#[embassy_executor::task]
pub async fn stm_tx_task(mut tx: UartTx<'static, Async>) {
    let mut wire = [0u8; MAX_WIRE_FRAME_SIZE];
    loop {
        let msg = STM_TX_QUEUE.receive().await;
        if let Ok(len) = encode_frame(&msg, &mut wire) {
            let _ = embedded_io_async::Write::write_all(&mut tx, &wire[..len]).await;
        }
    }
}

/// Асинхронная задача приёма телеметрии от STM32F411 по UART1 (1 Мбит/с).
#[embassy_executor::task]
pub async fn stm_rx_task(mut rx: UartRx<'static, Async>) {
    let mut decoder = StreamDecoder::<MAX_WIRE_FRAME_SIZE>::new();
    let mut chunk = [0u8; 64];

    loop {
        match embedded_io_async::Read::read(&mut rx, &mut chunk).await {
            Ok(n) => {
                for &b in &chunk[..n] {
                    if let Some(Ok(frame)) = decoder.push_byte(b) {
                        match decode_frame::<StmToHost>(frame) {
                            Ok(StmToHost::Telemetry(t)) => LATEST_TELEMETRY.signal(t),
                            Ok(StmToHost::Ack { seq, ok, code }) => {
                                info!("STM Ack seq={} ok={} code={}", seq, ok, code);
                            }
                            Ok(StmToHost::CalibStatus { axis, state }) => {
                                info!("STM Calib {:?}: {:?}", axis, state);
                            }
                            Ok(StmToHost::Pong(n)) => info!("STM Pong 0x{:08X}", n),
                            Err(_) => warn!("Invalid STM32 UART frame"),
                        }
                    }
                }
            }
            Err(_) => decoder.reset(),
        }
    }
}

/// Поддерживает 50 Гц Keepalive / FFB-поток к STM32 (защищает от срабатывания Watchdog).
#[embassy_executor::task]
pub async fn keepalive_task(initial_steering: AxisConfig, initial_throttle: AxisConfig) {
    embassy_time::Timer::after(Duration::from_millis(STM_STARTUP_DELAY_MS)).await;
    StmLink::send_axis_config(initial_steering);
    StmLink::send_axis_config(initial_throttle);
    StmLink::enable_motors(1, true);

    let mut ticker = Ticker::every(Duration::from_hz(STM_KEEPALIVE_HZ));
    let mut seq: u16 = 0;
    loop {
        ticker.next().await;
        seq = seq.wrapping_add(1);
        StmLink::send_ffb(FfbFrame {
            seq,
            ..FfbFrame::default()
        });
    }
}
