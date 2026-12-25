use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use wheel_protocol::StatusFlags;

#[cfg(feature = "debug-usb")]
use core::fmt::Write as _;
#[cfg(feature = "debug-usb")]
use embassy_futures::select::{select, Either};
#[cfg(feature = "debug-usb")]
use embassy_stm32::peripherals::USB_OTG_FS;
#[cfg(feature = "debug-usb")]
use embassy_stm32::usb::Driver;
#[cfg(feature = "debug-usb")]
use embassy_time::{Duration, Ticker};
#[cfg(feature = "debug-usb")]
use embassy_usb::class::cdc_acm::CdcAcmClass;
#[cfg(feature = "debug-usb")]
use embassy_usb::UsbDevice;
#[cfg(feature = "debug-usb")]
use heapless::String;
#[cfg(feature = "debug-usb")]
use wheel_protocol::config::{
    MIN_VOLT_LIMIT, STEER_MAX_VOLT_LIMIT, THROTTLE_MAX_VOLT_LIMIT, TUNING_DAMP_MAX,
    TUNING_RANGE_MAX_DEG, TUNING_RANGE_MIN_DEG, TUNING_SPRING_MAX,
};
#[cfg(feature = "debug-usb")]
use wheel_protocol::{AxisConfig, AxisId, FfbFrame, ImpulseEffect};

#[cfg(feature = "debug-usb")]
use crate::config::usb_debug::{STREAM_HZ, TEST_PULSE_DECAY_MS, TEST_PULSE_MV};
#[cfg(feature = "debug-usb")]
use crate::link::{ControlEvent, HostBridge};
#[cfg(feature = "debug-usb")]
use crate::mux::AuxBridge;
#[cfg(feature = "debug-usb")]
use crate::storage::StorageBridge;

/// Lock-free счётчики производительности жёсткого RT-цикла FOC (обновляются за ~5 тактов).
pub struct LoopStats;

static LAST_EXEC_US: AtomicU32 = AtomicU32::new(0);
static MAX_EXEC_US: AtomicU32 = AtomicU32::new(0);
static OVERRUNS: AtomicU32 = AtomicU32::new(0);
static I2C_ERRORS: AtomicU32 = AtomicU32::new(0);
static UART_CRC_ERRORS: AtomicU32 = AtomicU32::new(0);
static FLASH_PRESENT: AtomicBool = AtomicBool::new(false);
static DEBUG_KEEP_ALIVE: AtomicBool = AtomicBool::new(false);

impl LoopStats {
    #[inline]
    pub fn record_tick(exec_us: u32, budget_us: u32) {
        LAST_EXEC_US.store(exec_us, Ordering::Relaxed);
        let prev = MAX_EXEC_US.load(Ordering::Relaxed);
        if exec_us > prev {
            MAX_EXEC_US.store(exec_us, Ordering::Relaxed);
        }
        if exec_us > budget_us {
            OVERRUNS.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[inline]
    pub fn inc_i2c_error() {
        I2C_ERRORS.fetch_add(1, Ordering::Relaxed);
    }

    #[inline]
    pub fn inc_uart_crc_error() {
        UART_CRC_ERRORS.fetch_add(1, Ordering::Relaxed);
    }

    #[inline]
    pub fn set_flash_present(present: bool) {
        FLASH_PRESENT.store(present, Ordering::Relaxed);
    }

    #[inline]
    pub fn is_debug_override_active() -> bool {
        DEBUG_KEEP_ALIVE.load(Ordering::Relaxed)
    }

    #[cfg(feature = "debug-usb")]
    pub fn reset_peaks() {
        MAX_EXEC_US.store(0, Ordering::Relaxed);
        OVERRUNS.store(0, Ordering::Relaxed);
        I2C_ERRORS.store(0, Ordering::Relaxed);
        UART_CRC_ERRORS.store(0, Ordering::Relaxed);
    }
}

/// Расширенный снимок состояния осей для отладочной консоли и графиков Teleplot.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, Default)]
pub struct DebugSnapshot {
    pub steer_raw: u16,
    pub throttle_raw: u16,
    pub steer_deg_x10: i16,
    pub throttle_deg_x10: i16,
    pub steer_uq_mv: i16,
    pub throttle_uq_mv: i16,
    pub v_bus_mv: u16,
    pub thermal_pct: [u8; 2],
    pub status: StatusFlags,
}

static LATEST_DEBUG: Signal<CriticalSectionRawMutex, DebugSnapshot> = Signal::new();

#[inline]
pub fn publish_debug_snapshot(snap: DebugSnapshot) {
    LATEST_DEBUG.signal(snap);
}

#[cfg(feature = "debug-usb")]
pub type StmUsbDriver = Driver<'static, USB_OTG_FS>;

/// Фоновая задача стека `embassy-usb` (выполняется в thread-mode, не мешает FOC).
#[cfg(feature = "debug-usb")]
#[embassy_executor::task]
pub async fn usb_device_task(mut usb: UsbDevice<'static, StmUsbDriver>) {
    usb.run().await;
}

/// Интерактивная USB-C консоль отладки (CDC-ACM) для стендовой настройки без ESP32.
#[cfg(feature = "debug-usb")]
#[embassy_executor::task]
pub async fn usb_console_task(mut class: CdcAcmClass<'static, StmUsbDriver>) {
    let mut rx_pkt = [0u8; 64];
    let mut line_buf = [0u8; 96];
    let mut line_len: usize = 0;

    let mut steer_cfg = AxisConfig::default_steering();
    let mut throttle_cfg = AxisConfig::default_throttle();
    let mut streaming = false;
    let mut stream_ticker = Ticker::every(Duration::from_hz(STREAM_HZ));
    let mut latest = DebugSnapshot::default();

    loop {
        class.wait_connection().await;
        let _ = write_str(
            &mut class,
            "\r\n=== WheelDongle STM32F411 FOC Debug Console ===\r\nType 'help' for commands.\r\n> ",
        )
        .await;

        loop {
            if let Some(s) = LATEST_DEBUG.try_take() {
                latest = s;
            }

            let event = if streaming {
                match select(class.read_packet(&mut rx_pkt), stream_ticker.next()).await {
                    Either::First(res) => Either::First(res),
                    Either::Second(()) => Either::Second(()),
                }
            } else {
                Either::First(class.read_packet(&mut rx_pkt).await)
            };

            match event {
                Either::First(Ok(n)) => {
                    for &b in &rx_pkt[..n] {
                        match b {
                            b'\r' | b'\n' => {
                                if line_len > 0 {
                                    let _ = write_str(&mut class, "\r\n").await;
                                    if let Ok(cmd_str) = core::str::from_utf8(&line_buf[..line_len])
                                    {
                                        handle_cli_line(
                                            cmd_str.trim(),
                                            &mut class,
                                            &latest,
                                            &mut steer_cfg,
                                            &mut throttle_cfg,
                                            &mut streaming,
                                        )
                                        .await;
                                    }
                                    line_len = 0;
                                    let _ = write_str(&mut class, "> ").await;
                                }
                            }
                            0x08 | 0x7F => {
                                if line_len > 0 {
                                    line_len -= 1;
                                    let _ = write_str(&mut class, "\x08 \x08").await;
                                }
                            }
                            0x20..=0x7E => {
                                if line_len < line_buf.len() {
                                    line_buf[line_len] = b;
                                    line_len += 1;
                                    let _ = class.write_packet(&[b]).await;
                                }
                            }
                            _ => {}
                        }
                    }
                }
                Either::First(Err(_)) => {
                    // USB отключён — сбрасываем стрим и ждём переподключения
                    streaming = false;
                    line_len = 0;
                    break;
                }
                Either::Second(()) => {
                    if let Some(s) = LATEST_DEBUG.try_take() {
                        latest = s;
                    }
                    let mut out = String::<192>::new();
                    let _ = write!(
                        out,
                        ">s_deg:{}.{} >t_deg:{}.{} >s_uq:{} >t_uq:{} >vbus:{} >loop_us:{}\r\n",
                        latest.steer_deg_x10 / 10,
                        (latest.steer_deg_x10 % 10).abs(),
                        latest.throttle_deg_x10 / 10,
                        (latest.throttle_deg_x10 % 10).abs(),
                        latest.steer_uq_mv,
                        latest.throttle_uq_mv,
                        latest.v_bus_mv,
                        LAST_EXEC_US.load(Ordering::Relaxed),
                    );
                    if write_str(&mut class, out.as_str()).await.is_err() {
                        streaming = false;
                        break;
                    }
                }
            }
        }
    }
}

#[cfg(feature = "debug-usb")]
async fn handle_cli_line(
    line: &str,
    class: &mut CdcAcmClass<'static, StmUsbDriver>,
    snap: &DebugSnapshot,
    steer_cfg: &mut AxisConfig,
    throttle_cfg: &mut AxisConfig,
    streaming: &mut bool,
) {
    let mut parts = line.split_whitespace();
    let Some(cmd) = parts.next() else {
        return;
    };

    match cmd {
        "help" => {
            let _ = write_str(
                class,
                "Commands:\r\n\
                 \x20 status             - full axes, Vbus, thermal, Flash & RT timing\r\n\
                 \x20 aux                - CD74HC4067 16-ch raw ADC & decoded switches\r\n\
                 \x20 stream on|off      - 10 Hz Teleplot telemetry stream\r\n\
                 \x20 en 1|0 | stop      - enable/disable motors or E-Stop\r\n\
                 \x20 cal s|t            - run FOC auto-calibration (steer/throttle)\r\n\
                 \x20 zero s|t           - set current angle as 0 deg center\r\n\
                 \x20 save | wipe        - save or erase W25Q64 Flash (A/B slots)\r\n\
                 \x20 preset pistol|sim  - switch steering preset\r\n\
                 \x20 range s|t <deg>    - live-tune endstop range (deg)\r\n\
                 \x20 spring s|t <k1>    - live-tune spring stiffness (V/rad)\r\n\
                 \x20 damp s|t <b>       - live-tune viscous damping\r\n\
                 \x20 vlim s|t <volts>   - live-tune max motor voltage\r\n\
                 \x20 pulse s|t          - test 1.5V impulse on axis\r\n\
                 \x20 reset_stats        - clear max_us/overrun counters\r\n",
            )
            .await;
        }
        "status" => {
            let mut out = String::<384>::new();
            let _ = write!(
                out,
                "Steer: raw={} deg={}.{} uq={}mV therm={}% cal={}\r\n\
                 Throt: raw={} deg={}.{} uq={}mV therm={}% cal={}\r\n\
                 Power: Vbus={}mV motors_en={} flags=0x{:04X} flash={}\r\n\
                 RT 2kHz: last={}us max={}us overruns={} i2c_err={} crc_err={}\r\n",
                snap.steer_raw,
                snap.steer_deg_x10 / 10,
                (snap.steer_deg_x10 % 10).abs(),
                snap.steer_uq_mv,
                snap.thermal_pct[0],
                snap.status.contains(StatusFlags::STEER_CALIBRATED),
                snap.throttle_raw,
                snap.throttle_deg_x10 / 10,
                (snap.throttle_deg_x10 % 10).abs(),
                snap.throttle_uq_mv,
                snap.thermal_pct[1],
                snap.status.contains(StatusFlags::THROTTLE_CALIBRATED),
                snap.v_bus_mv,
                snap.status.contains(StatusFlags::MOTORS_ENABLED),
                snap.status.0,
                FLASH_PRESENT.load(Ordering::Relaxed),
                LAST_EXEC_US.load(Ordering::Relaxed),
                MAX_EXEC_US.load(Ordering::Relaxed),
                OVERRUNS.load(Ordering::Relaxed),
                I2C_ERRORS.load(Ordering::Relaxed),
                UART_CRC_ERRORS.load(Ordering::Relaxed),
            );
            let _ = write_str(class, out.as_str()).await;
        }
        "aux" => {
            let btns = AuxBridge::buttons_mask();
            let aux = AuxBridge::aux_channels();
            let raw = AuxBridge::raw_adc_snapshot();
            let mut out = String::<384>::new();
            let _ = write!(
                out,
                "Buttons: 0x{:04X}\r\n\
                 AUX[0..3]: [{}, {}, {}, {}]\r\n\
                 AUX[4..7]: [{}, {}, {}, {}]\r\n\
                 RAW C0..C7:  [{}, {}, {}, {}, {}, {}, {}, {}]\r\n\
                 RAW C8..C15: [{}, {}, {}, {}, {}, {}, {}, {}]\r\n",
                btns,
                aux[0], aux[1], aux[2], aux[3],
                aux[4], aux[5], aux[6], aux[7],
                raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], raw[6], raw[7],
                raw[8], raw[9], raw[10], raw[11], raw[12], raw[13], raw[14], raw[15],
            );
            let _ = write_str(class, out.as_str()).await;
        }
        "stream" => match parts.next() {
            Some("on") => {
                *streaming = true;
                let _ = write_str(class, "Stream ON (10 Hz Teleplot)\r\n").await;
            }
            Some("off") => {
                *streaming = false;
                let _ = write_str(class, "Stream OFF\r\n").await;
            }
            _ => {
                let _ = write_str(class, "Usage: stream on|off\r\n").await;
            }
        },
        "en" => match parts.next() {
            Some("1") => {
                DEBUG_KEEP_ALIVE.store(true, Ordering::Relaxed);
                HostBridge::set_motors_enabled(true);
                let _ = write_str(class, "Motors ENABLED (debug keepalive active)\r\n").await;
            }
            Some("0") => {
                DEBUG_KEEP_ALIVE.store(false, Ordering::Relaxed);
                HostBridge::set_motors_enabled(false);
                let _ = write_str(class, "Motors DISABLED\r\n").await;
            }
            _ => {
                let _ = write_str(class, "Usage: en 1|0\r\n").await;
            }
        },
        "stop" => {
            DEBUG_KEEP_ALIVE.store(false, Ordering::Relaxed);
            HostBridge::set_motors_enabled(false);
            HostBridge::try_push_event(ControlEvent::EmergencyStop);
            let _ = write_str(class, "EMERGENCY STOP\r\n").await;
        }
        "cal" => match parse_axis(parts.next()) {
            Some(ax) => {
                DEBUG_KEEP_ALIVE.store(true, Ordering::Relaxed);
                HostBridge::try_push_event(ControlEvent::StartCalibration(ax));
                let _ = write_str(class, "FOC calibration started (keep axis free!)\r\n").await;
            }
            None => {
                let _ = write_str(class, "Usage: cal s|t\r\n").await;
            }
        },
        "zero" => match parse_axis(parts.next()) {
            Some(ax) => {
                HostBridge::try_push_event(ControlEvent::SetCenter(ax));
                let _ = write_str(class, "Center zeroed\r\n").await;
            }
            None => {
                let _ = write_str(class, "Usage: zero s|t\r\n").await;
            }
        },
        "save" => {
            HostBridge::try_push_event(ControlEvent::RequestSaveFlash { seq: 0 });
            let _ = write_str(class, "Queued save to W25Q64 Flash (A/B slot)\r\n").await;
        }
        "wipe" => {
            let ok = StorageBridge::try_request_wipe(0);
            let _ = write_str(
                class,
                if ok {
                    "Queued W25Q64 Flash wipe\r\n"
                } else {
                    "Storage queue busy\r\n"
                },
            )
            .await;
        }
        "preset" => match parts.next() {
            Some("pistol") => {
                *steer_cfg = AxisConfig::default_steering();
                HostBridge::try_push_event(ControlEvent::SetConfig(*steer_cfg));
                let _ = write_str(class, "Applied RC Pistol 180 steering preset\r\n").await;
            }
            Some("sim") => {
                *steer_cfg = AxisConfig::sim_steering_540();
                HostBridge::try_push_event(ControlEvent::SetConfig(*steer_cfg));
                let _ = write_str(class, "Applied PC Sim 540 steering preset\r\n").await;
            }
            _ => {
                let _ = write_str(class, "Usage: preset pistol|sim\r\n").await;
            }
        },
        "range" | "spring" | "damp" | "vlim" => {
            let axis = parse_axis(parts.next());
            let val = parts.next().and_then(parse_f32_simple);
            match (axis, val) {
                (Some(ax), Some(v)) => {
                    let cfg = match ax {
                        AxisId::Steering => steer_cfg,
                        AxisId::Throttle => throttle_cfg,
                    };
                    match cmd {
                        "range" => {
                            let clamped = v.clamp(TUNING_RANGE_MIN_DEG, TUNING_RANGE_MAX_DEG);
                            cfg.haptic.endstop.max_deg = clamped;
                            if ax == AxisId::Steering {
                                cfg.haptic.endstop.min_deg = -clamped;
                            }
                        }
                        "spring" => {
                            let clamped = v.clamp(0.0, TUNING_SPRING_MAX);
                            cfg.haptic.spring.pos_k1 = clamped;
                            if ax == AxisId::Steering {
                                cfg.haptic.spring.neg_k1 = clamped;
                            }
                        }
                        "damp" => {
                            cfg.haptic.friction.viscous_damping = v.clamp(0.0, TUNING_DAMP_MAX);
                        }
                        "vlim" => {
                            let max_v = if ax == AxisId::Steering {
                                STEER_MAX_VOLT_LIMIT
                            } else {
                                THROTTLE_MAX_VOLT_LIMIT
                            };
                            cfg.haptic.voltage_limit_v = v.clamp(MIN_VOLT_LIMIT, max_v);
                        }
                        _ => {}
                    }
                    HostBridge::try_push_event(ControlEvent::SetConfig(*cfg));
                    let _ = write_str(class, "Updated axis parameter live\r\n").await;
                }
                _ => {
                    let _ = write_str(class, "Usage: <param> s|t <value>\r\n").await;
                }
            }
        }
        "pulse" => match parse_axis(parts.next()) {
            Some(ax) => {
                let mut ffb = FfbFrame::default();
                ffb.impulse[ax.index()] = ImpulseEffect {
                    force_mv: TEST_PULSE_MV,
                    decay_ms: TEST_PULSE_DECAY_MS,
                };
                HostBridge::try_push_event(ControlEvent::SetFfb(ffb));
                let _ = write_str(class, "Sent 1.5V test impulse\r\n").await;
            }
            None => {
                let _ = write_str(class, "Usage: pulse s|t\r\n").await;
            }
        },
        "reset_stats" => {
            LoopStats::reset_peaks();
            let _ = write_str(class, "RT stats cleared\r\n").await;
        }
        _ => {
            let _ = write_str(class, "Unknown command. Type 'help'.\r\n").await;
        }
    }
}

#[cfg(feature = "debug-usb")]
fn parse_axis(token: Option<&str>) -> Option<AxisId> {
    match token? {
        "s" | "steer" | "0" => Some(AxisId::Steering),
        "t" | "thr" | "throttle" | "1" => Some(AxisId::Throttle),
        _ => None,
    }
}

/// Минимальный no_std парсер положительных/отрицательных `f32` (например `1.45`, `90`).
#[cfg(feature = "debug-usb")]
fn parse_f32_simple(s: &str) -> Option<f32> {
    let bytes = s.as_bytes();
    if bytes.is_empty() {
        return None;
    }
    let (neg, start) = if bytes[0] == b'-' {
        (true, 1)
    } else {
        (false, 0)
    };
    let mut int_part: f32 = 0.0;
    let mut frac_part: f32 = 0.0;
    let mut frac_div: f32 = 1.0;
    let mut in_frac = false;
    let mut any_digit = false;

    for &b in &bytes[start..] {
        match b {
            b'0'..=b'9' => {
                any_digit = true;
                let d = (b - b'0') as f32;
                if in_frac {
                    frac_div *= 10.0;
                    frac_part += d / frac_div;
                } else {
                    int_part = int_part * 10.0 + d;
                }
            }
            b'.' if !in_frac => in_frac = true,
            _ => return None,
        }
    }
    if !any_digit {
        return None;
    }
    let v = int_part + frac_part;
    Some(if neg { -v } else { v })
}

#[cfg(feature = "debug-usb")]
async fn write_str(class: &mut CdcAcmClass<'static, StmUsbDriver>, s: &str) -> Result<(), ()> {
    for chunk in s.as_bytes().chunks(64) {
        class.write_packet(chunk).await.map_err(|_| ())?;
    }
    Ok(())
}
