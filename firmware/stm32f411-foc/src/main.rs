#![no_std]
#![no_main]

mod as5600;
mod axis;
mod board;
mod calib;
mod config;
mod debug;
mod link;
mod motor_driver;
mod mux;
mod storage;

use core::sync::atomic::{AtomicU32, Ordering};

use defmt::info;
use defmt_rtt as _;
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_futures::join::join;
use embassy_stm32::adc::Adc;
use embassy_stm32::gpio::{Input, Level, Output, OutputType, Pull, Speed};
use embassy_stm32::i2c::{Config as I2cConfig, I2c};
use embassy_stm32::interrupt::{self, InterruptExt, Priority};
use embassy_stm32::mode::Async;
use embassy_stm32::spi::{Config as SpiConfig, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::usart::{Config as UartConfig, Uart};
use embassy_stm32::{bind_interrupts, i2c, pac, peripherals, usart};
use embassy_time::{Duration, Instant, Ticker};
use haptic_math::ThermalModel;
use panic_probe as _;
use wheel_protocol::{AxisConfig, AxisId, StatusFlags, StmToHost, TelemetryFast};

#[cfg(feature = "debug-usb")]
use embassy_stm32::usb::{self, Config as UsbDriverConfig, Driver as UsbDriver};
#[cfg(feature = "debug-usb")]
use embassy_usb::class::cdc_acm::{CdcAcmClass, State as CdcState};
#[cfg(feature = "debug-usb")]
use embassy_usb::{Builder as UsbBuilder, Config as UsbDeviceConfig};
#[cfg(feature = "debug-usb")]
use static_cell::StaticCell;

use crate::as5600::As5600Async;
use crate::axis::HapticAxis;
use crate::board::{adc_to_vbus_volts, rcc_config};
use crate::config::comms::{
    HOST_UART_BAUD, I2C_AS5600_FREQ_HZ, SPI_FLASH_FREQ_HZ, UART_RX_RING_BYTES,
};
use crate::config::motors::{
    STEER_CALIB_ALIGN_VOLTS, STEER_POLE_PAIRS, THROTTLE_CALIB_ALIGN_VOLTS, THROTTLE_POLE_PAIRS,
};
use crate::config::mux::CHANNEL_LAYOUT;
use crate::config::power::{VBUS_EMA_ALPHA, VBUS_INITIAL_MV, VBUS_MAX_MV, VBUS_MIN_MV};
use crate::config::timing::{
    ADC_MUX_LOOP_HZ, FOC_BUDGET_US, FOC_DT_S, FOC_LOOP_HZ, HEARTBEAT_DIVIDER, PWM_FREQ_HZ,
    TELEMETRY_DIVIDER,
};
#[cfg(feature = "debug-usb")]
use crate::config::usb_debug::{
    USB_MANUFACTURER, USB_MAX_POWER_MA, USB_PID, USB_PRODUCT, USB_SERIAL, USB_VID,
};
use crate::debug::{publish_debug_snapshot, DebugSnapshot, LoopStats};
#[cfg(feature = "debug-usb")]
use crate::debug::{usb_console_task, usb_device_task};
use crate::link::{uart_rx_task, uart_tx_task, ControlEvent, HostBridge, UART_RX_DMA_BUF};
use crate::motor_driver::BldcDriver3Pwm;
use crate::mux::{AuxBridge, Cd74hc4067};
use crate::storage::{storage_task, PersistedRigState, StorageBridge, W25q64Storage};

#[cfg(feature = "debug-usb")]
bind_interrupts!(struct Irqs {
    I2C1_EV => i2c::EventInterruptHandler<peripherals::I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<peripherals::I2C1>;
    I2C2_EV => i2c::EventInterruptHandler<peripherals::I2C2>;
    I2C2_ER => i2c::ErrorInterruptHandler<peripherals::I2C2>;
    USART2 => usart::InterruptHandler<peripherals::USART2>;
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

#[cfg(not(feature = "debug-usb"))]
bind_interrupts!(struct Irqs {
    I2C1_EV => i2c::EventInterruptHandler<peripherals::I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<peripherals::I2C1>;
    I2C2_EV => i2c::EventInterruptHandler<peripherals::I2C2>;
    I2C2_ER => i2c::ErrorInterruptHandler<peripherals::I2C2>;
    USART2 => usart::InterruptHandler<peripherals::USART2>;
});

/// Высокоприоритетный исполнитель RT-контура FOC (NVIC Priority::P2 на свободном векторе TIM4).
static EXECUTOR_FOC: InterruptExecutor = InterruptExecutor::new();

#[pac::interrupt]
unsafe fn TIM4() {
    EXECUTOR_FOC.on_interrupt();
}

/// Lock-free отфильтрованное напряжение силовой шины (мВ).
static VBUS_MV: AtomicU32 = AtomicU32::new(VBUS_INITIAL_MV);

/// Статические буферы для USB-C отладочной консоли (только при фиче `debug-usb`).
#[cfg(feature = "debug-usb")]
struct UsbStaticBuffers {
    ep_out: [u8; 256],
    config_desc: [u8; 256],
    bos_desc: [u8; 256],
    control_buf: [u8; 64],
    cdc_state: CdcState<'static>,
}

#[cfg(feature = "debug-usb")]
static USB_BUFS: StaticCell<UsbStaticBuffers> = StaticCell::new();

/// Собранная система двух тактильных осей + датчиков для передачи в RT-задачу.
struct WheelRig {
    steering: HapticAxis<'static, peripherals::TIM1>,
    throttle: HapticAxis<'static, peripherals::TIM3>,
    enc_steering: As5600Async<I2c<'static, Async>>,
    enc_throttle: As5600Async<I2c<'static, Async>>,
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(rcc_config());
    info!("WheelDongle STM32F411 FOC (DMA + W25Q64 + CD74HC4067 + Debug) starting...");

    // 1. Приоритеты NVIC: DMA/I2C (P1) > RT FOC loop (P2) > сервисные UART/SPI/USB/ADC (Thread)
    configure_nvic_priorities();

    // 2. Светодиод статуса (nSP на платах Mini FOC MS8313 подтянут к HIGH аппаратно; управление через EN)
    let led = Output::new(p.PC13, Level::High, Speed::Low);

    // 3. Загрузка постоянной памяти из встроенной 8 МБ W25Q64 NOR Flash (SPI1 + DMA2)
    let mut spi_cfg = SpiConfig::default();
    spi_cfg.frequency = Hertz(SPI_FLASH_FREQ_HZ);
    let spi1 = Spi::new(
        p.SPI1, p.PA5, p.PA7, p.PA6, p.DMA2_CH3, p.DMA2_CH2, spi_cfg,
    );
    let flash_cs = Output::new(p.PA4, Level::High, Speed::VeryHigh);
    let mut flash = W25q64Storage::init(spi1, flash_cs).await;
    LoopStats::set_flash_present(flash.is_present());
    let saved_state = flash.load().await;
    spawner.must_spawn(storage_task(flash));

    // 4. Сборка драйверов MS8313 (25 кГц Center-Aligned SVPWM со сдвигом фаз 180°)
    let pwm_steer = SimplePwm::new(
        p.TIM1,
        Some(PwmPin::new_ch1(p.PA8, OutputType::PushPull)),
        Some(PwmPin::new_ch2(p.PA9, OutputType::PushPull)),
        Some(PwmPin::new_ch3(p.PA10, OutputType::PushPull)),
        None,
        Hertz(PWM_FREQ_HZ),
        CountingMode::CenterAlignedBothInterrupts,
    );
    let pwm_throttle = SimplePwm::new(
        p.TIM3,
        Some(PwmPin::new_ch1(p.PB4, OutputType::PushPull)),
        Some(PwmPin::new_ch2(p.PB5, OutputType::PushPull)),
        Some(PwmPin::new_ch3(p.PB0, OutputType::PushPull)),
        None,
        Hertz(PWM_FREQ_HZ),
        CountingMode::CenterAlignedBothInterrupts,
    );
    let arr_t3 = pac::TIM3.arr().read().arr();
    pac::TIM3.cnt().write(|w| w.set_cnt(arr_t3));

    let drv_steer = BldcDriver3Pwm::new(
        pwm_steer,
        Output::new(p.PB12, Level::Low, Speed::Low),
        Input::new(p.PB13, Pull::Up),
    );
    let drv_throttle = BldcDriver3Pwm::new(
        pwm_throttle,
        Output::new(p.PB1, Level::Low, Speed::Low),
        Input::new(p.PB14, Pull::Up),
    );

    // 5. Два независимых DMA I2C для AS5600 (0 конфликтов DMA1!)
    let mut i2c_cfg = I2cConfig::default();
    i2c_cfg.scl_pullup = false;
    i2c_cfg.sda_pullup = false;

    let enc_steering = As5600Async::new(I2c::new(
        p.I2C1,
        p.PB6,
        p.PB7,
        Irqs,
        p.DMA1_CH1,
        p.DMA1_CH0,
        Hertz(I2C_AS5600_FREQ_HZ),
        i2c_cfg,
    ));
    let enc_throttle = As5600Async::new(I2c::new(
        p.I2C2,
        p.PB10,
        p.PB9,
        Irqs,
        p.DMA1_CH7,
        p.DMA1_CH2,
        Hertz(I2C_AS5600_FREQ_HZ),
        i2c_cfg,
    ));

    // 6. Сборка конструктора осей (2805 140KV + 2204 260KV, 7 пар) с восстановлением из Flash
    let steer_cfg = saved_state
        .map(|s| s.steering_cfg)
        .unwrap_or_else(AxisConfig::default_steering);
    let throttle_cfg = saved_state
        .map(|s| s.throttle_cfg)
        .unwrap_or_else(AxisConfig::default_throttle);

    let mut steering = HapticAxis::new(
        drv_steer,
        steer_cfg,
        ThermalModel::gimbal_2805_140kv(),
        STEER_POLE_PAIRS,
        STEER_CALIB_ALIGN_VOLTS,
    );
    let mut throttle = HapticAxis::new(
        drv_throttle,
        throttle_cfg,
        ThermalModel::gimbal_2204_260kv(),
        THROTTLE_POLE_PAIRS,
        THROTTLE_CALIB_ALIGN_VOLTS,
    );
    if let Some(saved) = saved_state {
        steering.apply_persisted_calib(saved.steering_calib);
        throttle.apply_persisted_calib(saved.throttle_calib);
    }

    let rig = WheelRig {
        steering,
        throttle,
        enc_steering,
        enc_throttle,
    };

    // 7. Запуск жёстко детерминированного 2 кГц RT-цикла на прерывании TIM4
    let foc_spawner = EXECUTOR_FOC.start(interrupt::TIM4);
    foc_spawner.must_spawn(rt_foc_loop(rig));

    // 8. Кольцевой DMA UART2 (1 Мбит/с) к M5Dial / WeAct ESP32-S3-B
    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = HOST_UART_BAUD;
    let uart = Uart::new(
        p.USART2,
        p.PA3,
        p.PA2,
        Irqs,
        p.DMA1_CH6,
        p.DMA1_CH5,
        uart_cfg,
    )
    .expect("USART2 init failed");
    let (uart_tx, uart_rx) = uart.split();
    let ring_rx = uart_rx.into_ring_buffered(UART_RX_DMA_BUF.init([0u8; UART_RX_RING_BYTES]));
    spawner.must_spawn(uart_tx_task(uart_tx));
    spawner.must_spawn(uart_rx_task(ring_rx));

    // 9. Опциональная отладочная USB-C консоль (CDC-ACM на PA11/PA12, vbus_detection = false)
    #[cfg(feature = "debug-usb")]
    {
        let bufs = USB_BUFS.init(UsbStaticBuffers {
            ep_out: [0u8; 256],
            config_desc: [0u8; 256],
            bos_desc: [0u8; 256],
            control_buf: [0u8; 64],
            cdc_state: CdcState::new(),
        });
        let mut usb_drv_cfg = UsbDriverConfig::default();
        usb_drv_cfg.vbus_detection = false; // PA9 занят TIM1_CH2 на BlackPill!
        let driver = UsbDriver::new_fs(
            p.USB_OTG_FS,
            Irqs,
            p.PA12,
            p.PA11,
            &mut bufs.ep_out,
            usb_drv_cfg,
        );

        let mut dev_cfg = UsbDeviceConfig::new(USB_VID, USB_PID);
        dev_cfg.manufacturer = Some(USB_MANUFACTURER);
        dev_cfg.product = Some(USB_PRODUCT);
        dev_cfg.serial_number = Some(USB_SERIAL);
        dev_cfg.max_power = USB_MAX_POWER_MA;
        dev_cfg.max_packet_size_0 = 64;

        let mut builder = UsbBuilder::new(
            driver,
            dev_cfg,
            &mut bufs.config_desc,
            &mut bufs.bos_desc,
            &mut [],
            &mut bufs.control_buf,
        );
        let cdc = CdcAcmClass::new(&mut builder, &mut bufs.cdc_state, 64);
        let usb = builder.build();

        spawner.must_spawn(usb_device_task(usb));
        spawner.must_spawn(usb_console_task(cdc));
        info!("USB-C CDC Debug Console ready on PA11/PA12");
    }

    // 10. Фоновый мониторинг V_BUS (PA0), сканер 16-канального мультиплексора CD74HC4067 и heartbeat LED
    // CD74HC4067: S0=PA15, S1=PB3, S2=PB8, S3=PB15, SIG=PA1 (ADC1_IN1)
    let mux = Cd74hc4067::new(
        Output::new(p.PA15, Level::Low, Speed::Low),
        Output::new(p.PB3, Level::Low, Speed::Low),
        Output::new(p.PB8, Level::Low, Speed::Low),
        Output::new(p.PB15, Level::Low, Speed::Low),
        p.PA1,
        CHANNEL_LAYOUT,
    );
    spawner.must_spawn(adc_and_mux_task(Adc::new(p.ADC1), p.PA0, mux, led));
}

fn configure_nvic_priorities() {
    interrupt::I2C1_EV.set_priority(Priority::P1);
    interrupt::I2C1_ER.set_priority(Priority::P1);
    interrupt::I2C2_EV.set_priority(Priority::P1);
    interrupt::I2C2_ER.set_priority(Priority::P1);
    interrupt::DMA1_STREAM0.set_priority(Priority::P1);
    interrupt::DMA1_STREAM1.set_priority(Priority::P1);
    interrupt::DMA1_STREAM2.set_priority(Priority::P1);
    interrupt::DMA1_STREAM7.set_priority(Priority::P1);
    interrupt::TIM4.set_priority(Priority::P2);
}

/// Детерминированный 2 кГц цикл управления осями (с профилированием времени итерации).
#[embassy_executor::task]
async fn rt_foc_loop(mut rig: WheelRig) {
    let (mag_s, mag_t) = join(
        rig.enc_steering.read_magnet_status(),
        rig.enc_throttle.read_magnet_status(),
    )
    .await;
    if let Ok(m) = mag_s {
        info!(
            "AS5600 Steering magnet: detected={} weak={} strong={}",
            m.detected, m.too_weak, m.too_strong
        );
    }
    if let Ok(m) = mag_t {
        info!(
            "AS5600 Throttle magnet: detected={} weak={} strong={}",
            m.detected, m.too_weak, m.too_strong
        );
    }

    let _ = join(
        rig.enc_steering.arm_fast_angle_read(),
        rig.enc_throttle.arm_fast_angle_read(),
    )
    .await;

    let (r0_s, r0_t) = join(
        rig.enc_steering.read_raw_angle(),
        rig.enc_throttle.read_raw_angle(),
    )
    .await;
    if let Ok(raw) = r0_s {
        rig.steering.init_zero_from_raw(raw);
    }
    if let Ok(raw) = r0_t {
        rig.throttle.init_zero_from_raw(raw);
    }

    let mut ticker = Ticker::every(Duration::from_hz(FOC_LOOP_HZ as u64));
    let mut tick: u32 = 0;
    let mut telem_seq: u16 = 0;

    info!(
        "RT FOC loop started at {} Hz (cal steer={} thr={})",
        FOC_LOOP_HZ,
        rig.steering.is_calibrated(),
        rig.throttle.is_calibrated()
    );

    loop {
        ticker.next().await;
        let t_start = Instant::now();
        tick = tick.wrapping_add(1);

        // Шаг 1: применяем входящие события от хоста / отладочной консоли без блокировок
        while let Some(evt) = HostBridge::try_pop_event() {
            match evt {
                ControlEvent::SetConfig(cfg) => match cfg.axis {
                    AxisId::Steering => rig.steering.set_config(cfg),
                    AxisId::Throttle => rig.throttle.set_config(cfg),
                },
                ControlEvent::SetFfb(ffb) => {
                    rig.steering.apply_ffb(
                        ffb.steer_const_mv,
                        ffb.steer_gain_pct,
                        ffb.rumble[AxisId::Steering.index()],
                        ffb.impulse[AxisId::Steering.index()],
                    );
                    rig.throttle.apply_ffb(
                        ffb.throttle_const_mv,
                        100,
                        ffb.rumble[AxisId::Throttle.index()],
                        ffb.impulse[AxisId::Throttle.index()],
                    );
                }
                ControlEvent::SetCenter(AxisId::Steering) => rig.steering.set_current_as_center(),
                ControlEvent::SetCenter(AxisId::Throttle) => rig.throttle.set_current_as_center(),
                ControlEvent::StartCalibration(AxisId::Steering) => {
                    let st = rig.steering.start_calibration();
                    HostBridge::try_send(StmToHost::CalibStatus {
                        axis: AxisId::Steering,
                        state: st,
                    });
                }
                ControlEvent::StartCalibration(AxisId::Throttle) => {
                    let st = rig.throttle.start_calibration();
                    HostBridge::try_send(StmToHost::CalibStatus {
                        axis: AxisId::Throttle,
                        state: st,
                    });
                }
                ControlEvent::RequestSaveFlash { seq } => {
                    let mut snap = PersistedRigState::default_new();
                    snap.steering_calib = rig.steering.export_persisted_calib();
                    snap.throttle_calib = rig.throttle.export_persisted_calib();
                    snap.steering_cfg = rig.steering.config();
                    snap.throttle_cfg = rig.throttle.config();
                    if !StorageBridge::try_request_save(seq, snap) && seq != 0 {
                        HostBridge::try_send(StmToHost::Ack {
                            seq,
                            ok: false,
                            code: 2,
                        });
                    }
                }
                ControlEvent::EmergencyStop => {
                    rig.steering.emergency_stop();
                    rig.throttle.emergency_stop();
                }
            }
        }

        // Шаг 2: Watchdog связи с хостом
        let host_alive = HostBridge::is_host_alive();
        if !host_alive {
            rig.steering.clear_ffb();
            rig.throttle.clear_ffb();
        }

        // Шаг 3: Параллельное DMA-чтение обоих энкодеров AS5600 (~75 мкс на оба!)
        let (raw_s, raw_t) = join(
            rig.enc_steering.read_raw_angle(),
            rig.enc_throttle.read_raw_angle(),
        )
        .await;
        if raw_s.is_err() || raw_t.is_err() {
            LoopStats::inc_i2c_error();
        }

        // Шаг 4: Проверка напряжения шины и разрешение приводов
        let v_bus_mv = VBUS_MV.load(Ordering::Relaxed);
        let v_bus_v = (v_bus_mv as f32) * 0.001;
        let vbus_ok = (VBUS_MIN_MV..=VBUS_MAX_MV).contains(&v_bus_mv);
        let drive_req = HostBridge::motors_enabled()
            || rig.steering.is_calibrating()
            || rig.throttle.is_calibrating();
        let allow_drive = drive_req && vbus_ok;

        // Шаг 5: Обновление обеих тактильных осей (гаптика + SVPWM + калибровка)
        let rep_s = rig
            .steering
            .step(raw_s.map_err(|_| ()), allow_drive, v_bus_v, FOC_DT_S);
        let rep_t = rig
            .throttle
            .step(raw_t.map_err(|_| ()), allow_drive, v_bus_v, FOC_DT_S);

        if let Some(st) = rep_s.calib_event {
            HostBridge::try_send(StmToHost::CalibStatus {
                axis: AxisId::Steering,
                state: st,
            });
        }
        if let Some(st) = rep_t.calib_event {
            HostBridge::try_send(StmToHost::CalibStatus {
                axis: AxisId::Throttle,
                state: st,
            });
        }

        // Шаг 6: Отправка быстрой телеметрии на хост (250 Гц) и публикация debug-снимка
        if tick % TELEMETRY_DIVIDER == 0 {
            telem_seq = telem_seq.wrapping_add(1);

            let mut status = StatusFlags::default();
            status.set(
                StatusFlags::MOTORS_ENABLED,
                allow_drive && !rep_s.driver_fault && !rep_t.driver_fault,
            );
            status.set(StatusFlags::STEER_CALIBRATED, rep_s.calibrated);
            status.set(StatusFlags::THROTTLE_CALIBRATED, rep_t.calibrated);
            status.set(StatusFlags::STEER_DRIVER_FAULT, rep_s.driver_fault);
            status.set(StatusFlags::THROTTLE_DRIVER_FAULT, rep_t.driver_fault);
            status.set(
                StatusFlags::ENCODER_ERROR,
                rep_s.encoder_error || rep_t.encoder_error,
            );
            status.set(
                StatusFlags::THERMAL_DERATING,
                rep_s.thermal_derating || rep_t.thermal_derating,
            );
            status.set(StatusFlags::WATCHDOG_TRIPPED, !host_alive);
            status.set(StatusFlags::VBUS_UNDERVOLTAGE, v_bus_mv < VBUS_MIN_MV);
            status.set(StatusFlags::VBUS_OVERVOLTAGE, v_bus_mv > VBUS_MAX_MV);

            HostBridge::try_send(StmToHost::Telemetry(TelemetryFast {
                seq: telem_seq,
                steer_norm: rep_s.norm_i16,
                throttle_norm: rep_t.norm_i16,
                steer_deg_x10: rep_s.angle_deg_x10,
                throttle_deg_x10: rep_t.angle_deg_x10,
                buttons_mask: AuxBridge::buttons_mask(),
                aux: AuxBridge::aux_channels(),
                v_bus_mv: v_bus_mv as u16,
                thermal_pct: [rep_s.thermal_pct, rep_t.thermal_pct],
                status,
            }));

            publish_debug_snapshot(DebugSnapshot {
                steer_raw: rep_s.raw_angle,
                throttle_raw: rep_t.raw_angle,
                steer_deg_x10: rep_s.angle_deg_x10,
                throttle_deg_x10: rep_t.angle_deg_x10,
                steer_uq_mv: rep_s.u_q_mv,
                throttle_uq_mv: rep_t.u_q_mv,
                v_bus_mv: v_bus_mv as u16,
                thermal_pct: [rep_s.thermal_pct, rep_t.thermal_pct],
                status,
            });
        }

        // Замер фактической длительности RT-итерации в микросекундах
        LoopStats::record_tick(t_start.elapsed().as_micros() as u32, FOC_BUDGET_US);
    }
}

/// Фоновый мониторинг V_BUS (PA0), сканер 16-канального мультиплексора CD74HC4067 (PA1)
/// и индикация heartbeat на PC13 (thread-mode, 0 мкс влияния на RT-контур FOC).
#[embassy_executor::task]
async fn adc_and_mux_task(
    mut adc: Adc<'static, peripherals::ADC1>,
    mut vbus_pin: peripherals::PA0,
    mut mux: Cd74hc4067<'static>,
    mut led: Output<'static>,
) {
    let mut ticker = Ticker::every(Duration::from_hz(ADC_MUX_LOOP_HZ as u64));
    let mut filtered_v: f32 = (VBUS_INITIAL_MV as f32) * 0.001;
    let mut ticks: u32 = 0;

    loop {
        ticker.next().await;
        ticks = ticks.wrapping_add(1);

        // Двойное чтение V_BUS после сканирования мультиплексора исключает взаимное влияние каналов АЦП
        let _ = adc.blocking_read(&mut vbus_pin);
        let raw = adc.blocking_read(&mut vbus_pin);
        let sample = adc_to_vbus_volts(raw);
        filtered_v += VBUS_EMA_ALPHA * (sample - filtered_v);
        VBUS_MV.store((filtered_v * 1000.0) as u32, Ordering::Relaxed);

        // Опрос активных каналов CD74HC4067 (2-pos, 3-pos тумблеры, потенциометры)
        mux.scan_once(&mut adc).await;

        if ticks % HEARTBEAT_DIVIDER == 0 {
            led.toggle();
        }
    }
}
