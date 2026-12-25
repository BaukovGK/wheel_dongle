use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use defmt::warn;
use embassy_stm32::mode::Async;
use embassy_stm32::usart::{RingBufferedUartRx, UartTx};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::Instant;
use static_cell::StaticCell;
use wheel_protocol::{
    decode_frame, encode_frame, AxisConfig, AxisId, FfbFrame, HostToStm, StmToHost, StreamDecoder,
    SystemCommand, MAX_WIRE_FRAME_SIZE,
};

use crate::config::comms::UART_RX_RING_BYTES;
use crate::config::timing::HOST_WATCHDOG_MS;
use crate::debug::LoopStats;

/// События управления от хоста (M5Dial / WeAct ESP32-S3-B) или USB-C консоли отладки.
pub enum ControlEvent {
    SetConfig(AxisConfig),
    SetFfb(FfbFrame),
    SetCenter(AxisId),
    StartCalibration(AxisId),
    RequestSaveFlash { seq: u16 },
    EmergencyStop,
}

static MOTORS_ENABLED: AtomicBool = AtomicBool::new(cfg!(feature = "standalone-bench"));
static LAST_HOST_RX_MS: AtomicU32 = AtomicU32::new(0);
static HOST_SEEN: AtomicBool = AtomicBool::new(false);

static CMD_QUEUE: Channel<CriticalSectionRawMutex, ControlEvent, 8> = Channel::new();
static TX_QUEUE: Channel<CriticalSectionRawMutex, StmToHost, 8> = Channel::new();

/// Статический кольцевой DMA-буфер для `USART2_RX` (DMA1 Stream5).
pub static UART_RX_DMA_BUF: StaticCell<[u8; UART_RX_RING_BYTES]> = StaticCell::new();

/// Читаемый неблокирующий интерфейс связи с хостом для использования внутри RT-контура FOC.
pub struct HostBridge;

impl HostBridge {
    /// Забирает очередное событие от хоста или отладочной консоли без блокировок.
    #[inline]
    pub fn try_pop_event() -> Option<ControlEvent> {
        CMD_QUEUE.try_receive().ok()
    }

    /// Ставит событие управления в очередь RT-контура (используется и UART, и USB-CLI).
    #[cfg(feature = "debug-usb")]
    #[inline]
    pub fn try_push_event(evt: ControlEvent) {
        let _ = CMD_QUEUE.try_send(evt);
    }

    /// Неблокирующе ставит пакет телеметрии / статуса в очередь DMA-отправки.
    #[inline]
    pub fn try_send(msg: StmToHost) {
        let _ = TX_QUEUE.try_send(msg);
    }

    /// Разрешены ли приводы (читается за 1 инструкцию из атомика).
    #[inline]
    pub fn motors_enabled() -> bool {
        MOTORS_ENABLED.load(Ordering::Relaxed)
    }

    #[cfg(feature = "debug-usb")]
    #[inline]
    pub fn set_motors_enabled(en: bool) {
        MOTORS_ENABLED.store(en, Ordering::Relaxed);
    }

    /// Проверка Watchdog связи с хостом (`standalone-bench` и активный debug-override всегда `true`).
    #[inline]
    pub fn is_host_alive() -> bool {
        if cfg!(feature = "standalone-bench") || LoopStats::is_debug_override_active() {
            return true;
        }
        if !HOST_SEEN.load(Ordering::Relaxed) {
            return false;
        }
        let now_ms = Instant::now().as_millis() as u32;
        now_ms.wrapping_sub(LAST_HOST_RX_MS.load(Ordering::Relaxed)) < (HOST_WATCHDOG_MS as u32)
    }
}

/// Асинхронная DMA-задача отправки кадров `StmToHost` по `USART2`.
#[embassy_executor::task]
pub async fn uart_tx_task(mut tx: UartTx<'static, Async>) {
    let mut wire = [0u8; MAX_WIRE_FRAME_SIZE];
    loop {
        let msg = TX_QUEUE.receive().await;
        if let Ok(len) = encode_frame(&msg, &mut wire) {
            let _ = tx.write(&wire[..len]).await;
        }
    }
}

/// Асинхронная задача приёма `HostToStm` через кольцевой DMA-буфер `RingBufferedUartRx`.
#[embassy_executor::task]
pub async fn uart_rx_task(mut rx: RingBufferedUartRx<'static>) {
    let mut decoder = StreamDecoder::<MAX_WIRE_FRAME_SIZE>::new();
    let mut chunk = [0u8; 64];

    loop {
        match rx.read(&mut chunk).await {
            Ok(n) => {
                for &b in &chunk[..n] {
                    if let Some(Ok(frame)) = decoder.push_byte(b) {
                        match decode_frame::<HostToStm>(frame) {
                            Ok(msg) => dispatch_host_message(msg),
                            Err(_) => {
                                LoopStats::inc_uart_crc_error();
                                warn!("CRC/COBS error on host UART");
                            }
                        }
                    }
                }
            }
            Err(_) => {
                decoder.reset();
            }
        }
    }
}

fn dispatch_host_message(msg: HostToStm) {
    LAST_HOST_RX_MS.store(Instant::now().as_millis() as u32, Ordering::Relaxed);
    HOST_SEEN.store(true, Ordering::Relaxed);

    match msg {
        HostToStm::Ffb(ffb) => {
            let _ = CMD_QUEUE.try_send(ControlEvent::SetFfb(ffb));
        }
        HostToStm::SetAxisConfig(cfg) => {
            let ok = CMD_QUEUE.try_send(ControlEvent::SetConfig(cfg)).is_ok();
            HostBridge::try_send(StmToHost::Ack {
                seq: 0,
                ok,
                code: if ok { 0 } else { 2 },
            });
        }
        HostToStm::Command { seq, cmd } => match cmd {
            SystemCommand::EnableMotors(en) => {
                MOTORS_ENABLED.store(en, Ordering::Relaxed);
                HostBridge::try_send(StmToHost::Ack {
                    seq,
                    ok: true,
                    code: 0,
                });
            }
            SystemCommand::SetMechanicalCenter(axis) => {
                let _ = CMD_QUEUE.try_send(ControlEvent::SetCenter(axis));
                HostBridge::try_send(StmToHost::Ack {
                    seq,
                    ok: true,
                    code: 0,
                });
            }
            SystemCommand::StartFocCalibration(axis) => {
                let _ = CMD_QUEUE.try_send(ControlEvent::StartCalibration(axis));
                HostBridge::try_send(StmToHost::Ack {
                    seq,
                    ok: true,
                    code: 0,
                });
            }
            SystemCommand::EmergencyStop => {
                MOTORS_ENABLED.store(false, Ordering::Relaxed);
                let _ = CMD_QUEUE.try_send(ControlEvent::EmergencyStop);
                HostBridge::try_send(StmToHost::Ack {
                    seq,
                    ok: true,
                    code: 0,
                });
            }
            SystemCommand::Ping(nonce) => {
                HostBridge::try_send(StmToHost::Pong(nonce));
            }
            SystemCommand::SaveCalibrationToFlash => {
                let _ = CMD_QUEUE.try_send(ControlEvent::RequestSaveFlash { seq });
            }
        },
    }
}
