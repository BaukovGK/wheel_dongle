#![no_std]
#![no_main]

mod battery;
mod ble_hid;
#[cfg(feature = "board-m5dial")]
mod buzzer;
mod config;
#[cfg(feature = "board-m5dial")]
mod display;
mod esp_now_link;
mod input;
mod stm_link;
#[cfg(feature = "board-m5dial")]
mod touch;
mod usb_hid;

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker};
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{Input, InputConfig, Pull};
#[cfg(feature = "board-m5dial")]
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
#[cfg(feature = "board-m5dial")]
use esp_hal::spi::master::{Config as SpiConfig, Spi};
#[cfg(feature = "board-m5dial")]
use esp_hal::spi::Mode as SpiMode;
use esp_hal::time::Rate;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::uart::{Config as UartConfig, Uart};
use log::{info, warn};
use wheel_host_core::{
    DemoAxisGenerator, DialDashMode, DialUi, UiAction, WheelHidReport,
};
use wheel_protocol::BatteryPack;

use crate::battery::{battery_monitor_task, BatteryBridge};
use crate::ble_hid::BleHidBridge;
#[cfg(feature = "board-m5dial")]
use crate::buzzer::{buzzer_task, BeepKind, BuzzerBridge};
use crate::config::comms::{I2C_PORT_A_KHZ, STM_RX_TIMEOUT_MS, STM_UART_BAUD};
#[cfg(feature = "board-m5dial")]
use crate::config::comms::{I2C_INTERNAL_KHZ, SPI_DISPLAY_MHZ};
#[cfg(feature = "board-m5dial")]
use crate::config::ui::DISPLAY_REFRESH_DIV;
use crate::config::ui::{LOG_STATUS_DIV, MAIN_LOOP_HZ};
#[cfg(feature = "board-m5dial")]
use crate::display::{render_ui, Gc9a01Display};
use crate::esp_now_link::{esp_now_task, RadioBridge};
#[cfg(feature = "board-m5dial")]
use crate::input::m5dial_input_task;
#[cfg(feature = "board-weact-s3b")]
use crate::input::weact_input_task;
use crate::input::{InputBridge, InputEvent};
use crate::stm_link::{keepalive_task, stm_rx_task, stm_tx_task, StmLink};
#[cfg(feature = "board-m5dial")]
use crate::touch::ft3267_touch_task;
use crate::usb_hid::{init_usb_hid, usb_device_task, usb_hid_tx_task, UsbHidBridge};

#[cfg(all(feature = "board-m5dial", feature = "board-weact-s3b"))]
compile_error!("Выберите одну плату: `board-m5dial` или `board-weact-s3b`.");

#[cfg(not(any(feature = "board-m5dial", feature = "board-weact-s3b")))]
compile_error!("Укажите плату: `board-m5dial` или `board-weact-s3b`.");

/// Дескриптор приложения формата ESP-IDF (`esp_app_desc_t`, 256 байт в `.rodata_desc`),
/// обязательный для загрузчика 2-го уровня ESP-IDF и утилиты `espflash v4+`.
#[repr(C)]
pub struct EspAppDesc {
    magic_word: u32,
    secure_version: u32,
    reserv1: [u32; 2],
    version: [u8; 32],
    project_name: [u8; 32],
    time: [u8; 16],
    date: [u8; 16],
    idf_ver: [u8; 32],
    app_elf_sha256: [u8; 32],
    min_efuse_blk_rev_full: u16,
    max_efuse_blk_rev_full: u16,
    mmu_page_size: u8,
    reserv3: [u8; 3],
    reserv2: [u32; 18],
}

const _: () = assert!(core::mem::size_of::<EspAppDesc>() == 256);

const fn pad_str<const N: usize>(s: &str) -> [u8; N] {
    let bytes = s.as_bytes();
    let mut out = [0u8; N];
    let mut i = 0;
    while i < bytes.len() && i + 1 < N {
        out[i] = bytes[i];
        i += 1;
    }
    out
}

#[used]
#[no_mangle]
#[link_section = ".rodata_desc"]
pub static esp_app_desc: EspAppDesc = EspAppDesc {
    magic_word: 0xABCD_5432,
    secure_version: 0,
    reserv1: [0; 2],
    version: pad_str(env!("CARGO_PKG_VERSION")),
    project_name: pad_str(env!("CARGO_PKG_NAME")),
    time: pad_str("00:00:00"),
    date: pad_str("2026-12-02"),
    idf_ver: pad_str("esp-hal-1.0-rc0"),
    app_elf_sha256: [0; 32],
    min_efuse_blk_rev_full: 0,
    max_efuse_blk_rev_full: u16::MAX,
    mmu_page_size: 0,
    reserv3: [0; 3],
    reserv2: [0; 18],
};

#[esp_hal_embassy::main]
async fn main(spawner: Spawner) {
    esp_println::logger::init_logger_from_env();
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));

    // 0. Выделение кучи для BLE-стека `esp-wifi` (только при включённой фиче `ble-hid`)
    #[cfg(feature = "ble-hid")]
    esp_alloc::heap_allocator!(size: crate::config::ble_hid::BLE_HEAP_BYTES);

    // 1. M5Dial Power Hold (GPIO 46 = HIGH обязателен при работе от аккумулятора) + баззер (GPIO 3)
    #[cfg(feature = "board-m5dial")]
    let _power_hold = Output::new(p.GPIO46, Level::High, OutputConfig::default());

    let timg0 = TimerGroup::new(p.TIMG0);
    esp_hal_embassy::init(timg0.timer0);

    #[cfg(feature = "board-m5dial")]
    {
        spawner.must_spawn(buzzer_task(Output::new(
            p.GPIO3,
            Level::Low,
            OutputConfig::default(),
        )));
        BuzzerBridge::play(BeepKind::Confirm);
    }

    #[cfg(feature = "board-m5dial")]
    info!("WheelDongle Host starting on M5Dial (ESP32-S3)");
    #[cfg(feature = "board-weact-s3b")]
    info!("WheelDongle Host starting on WeAct ESP32-S3-B");

    // 2. Нативный USB-C OTG HID-джойстик (GPIO 20 = DP, GPIO 19 = DM, 18-байтовый репорт 250 Гц)
    let (usb_dev, hid_writer) = init_usb_hid(p.USB0, p.GPIO20, p.GPIO19);
    spawner.must_spawn(usb_device_task(usb_dev));
    spawner.must_spawn(usb_hid_tx_task(hid_writer));

    // 2б. Беспроводной Bluetooth LE HID-джойстик (BLE HOGP, опциональная фича `ble-hid`)
    #[cfg(feature = "ble-hid")]
    {
        static ESP_WIFI_CTRL: static_cell::StaticCell<esp_wifi::EspWifiController<'static>> =
            static_cell::StaticCell::new();
        let timg1 = TimerGroup::new(p.TIMG1);
        let rng = esp_hal::rng::Rng::new(p.RNG);
        let wifi_init = ESP_WIFI_CTRL.init(
            esp_wifi::init(timg1.timer0, rng).expect("esp-wifi BLE controller init failed"),
        );
        spawner.must_spawn(crate::ble_hid::ble_hid_task(wifi_init, p.BT, rng));
    }

    // 3. Мониторинг АКБ через INA219 на I2C0 Port A (GPIO 13 = SDA, GPIO 15 = SCL)
    let pack = if cfg!(feature = "battery-1s") {
        BatteryPack::LiIon1S
    } else {
        BatteryPack::LiIon2S
    };
    let i2c0 = I2c::new(
        p.I2C0,
        I2cConfig::default().with_frequency(Rate::from_khz(I2C_PORT_A_KHZ)),
    )
    .expect("I2C0 init failed")
    .with_sda(p.GPIO13)
    .with_scl(p.GPIO15);
    spawner.must_spawn(battery_monitor_task(i2c0, pack));

    // 4. Ввод пользователя: кольцо энкодера + кнопка экрана + тачскрин FT3267 (или BOOT на WeAct)
    #[cfg(feature = "board-m5dial")]
    {
        let pull_up = InputConfig::default().with_pull(Pull::Up);
        spawner.must_spawn(m5dial_input_task(
            Input::new(p.GPIO40, pull_up),
            Input::new(p.GPIO41, pull_up),
            Input::new(p.GPIO42, pull_up),
        ));

        // Внутренняя шина I2C1 для ёмкостного тачскрина FT3267 (GPIO 11 SDA / GPIO 12 SCL, INT=GPIO 14)
        let i2c1_internal = I2c::new(
            p.I2C1,
            I2cConfig::default().with_frequency(Rate::from_khz(I2C_INTERNAL_KHZ)),
        )
        .expect("I2C1 internal touch init failed")
        .with_sda(p.GPIO11)
        .with_scl(p.GPIO12);
        spawner.must_spawn(ft3267_touch_task(
            i2c1_internal,
            Input::new(p.GPIO14, pull_up),
        ));
    }
    #[cfg(feature = "board-weact-s3b")]
    {
        let pull_up = InputConfig::default().with_pull(Pull::Up);
        spawner.must_spawn(weact_input_task(Input::new(p.GPIO0, pull_up)));
    }

    // 5. Круглый дисплей GC9A01 240x240 на SPI2 (только M5Dial)
    #[cfg(feature = "board-m5dial")]
    let mut display = {
        let spi2 = Spi::new(
            p.SPI2,
            SpiConfig::default()
                .with_frequency(Rate::from_mhz(SPI_DISPLAY_MHZ))
                .with_mode(SpiMode::_0),
        )
        .expect("SPI2 init failed")
        .with_sck(p.GPIO6)
        .with_mosi(p.GPIO5);
        let mut d = Gc9a01Display::new(
            spi2,
            Output::new(p.GPIO7, Level::High, OutputConfig::default()),
            Output::new(p.GPIO4, Level::Low, OutputConfig::default()),
            Output::new(p.GPIO8, Level::High, OutputConfig::default()),
            Output::new(p.GPIO9, Level::Low, OutputConfig::default()),
        );
        d.init().await;
        d
    };

    // 6. Конструктор UI и профилей + связь по UART1 с `stm32f411-foc` (Port B: GPIO 1/2)
    let mut ui = DialUi::new();
    #[cfg(feature = "board-m5dial")]
    render_ui(&mut display, &ui);
    let initial = *ui.profiles.active();

    let uart = Uart::new(p.UART1, UartConfig::default().with_baudrate(STM_UART_BAUD))
        .expect("UART1 init failed")
        .with_rx(p.GPIO1)
        .with_tx(p.GPIO2)
        .into_async();
    let (uart_rx, uart_tx) = uart.split();

    spawner.must_spawn(stm_rx_task(uart_rx));
    spawner.must_spawn(stm_tx_task(uart_tx));
    spawner.must_spawn(keepalive_task(initial.steering, initial.throttle));
    spawner.must_spawn(esp_now_task());

    // 7. Главный цикл интеграции: Input -> UI -> STM32 / USB-C HID / GC9A01
    let mut ticker = Ticker::every(Duration::from_hz(MAIN_LOOP_HZ));
    let mut demo = DemoAxisGenerator::new();
    let mut cmd_seq: u16 = 10;
    let mut last_stm_rx = Instant::MIN;
    #[cfg(feature = "board-m5dial")]
    let mut ui_dirty = true;
    let mut tick: u32 = 0;

    loop {
        ticker.next().await;
        tick = tick.wrapping_add(1);

        // Шаг А: обработка вращения кольца, нажатий кнопки и жестов тачскрина FT3267
        while let Some(ev) = InputBridge::try_pop() {
            #[cfg(feature = "board-m5dial")]
            let prev_screen = ui.screen;
            #[cfg(feature = "board-m5dial")]
            let prev_aux = ui.dial_aux_value;

            let action = match ev {
                InputEvent::EncoderTurn(d) => ui.on_encoder_turn(d),
                InputEvent::ButtonClick => ui.on_button_click(),
                InputEvent::ButtonLongPress => ui.on_button_long_press(),
                InputEvent::ButtonBootloaderHold => Some(UiAction::RebootToUsbBootloader),
                InputEvent::ButtonDoubleClick => ui.on_button_double_click(),
                InputEvent::Touch(g) => ui.on_touch(g),
            };

            #[cfg(feature = "board-m5dial")]
            {
                let stepped = !matches!(ev, InputEvent::EncoderTurn(_))
                    || action.is_some()
                    || ui.screen != prev_screen
                    || ui.dial_aux_value != prev_aux;
                if stepped {
                    BuzzerBridge::play(BeepKind::Tick);
                    ui_dirty = true;
                }
            }
            if let Some(act) = action {
                cmd_seq = cmd_seq.wrapping_add(1);
                execute_ui_action(act, cmd_seq);
            }
        }

        // Шаг Б: обновление телеметрии батареи INA219 и статуса BLE
        if let Some(bat) = BatteryBridge::try_take() {
            ui.on_battery(bat);
            if bat.sensor_ok {
                BleHidBridge::publish_battery(bat.soc_pct);
            }
            #[cfg(feature = "board-m5dial")]
            {
                ui_dirty = true;
            }
        }
        let ble_state = BleHidBridge::state();
        if ble_state != ui.ble_state {
            ui.on_ble_state(ble_state);
            #[cfg(feature = "board-m5dial")]
            {
                ui_dirty = true;
            }
        }

        // Шаг В: свежие оси от STM32 (или тестовый генератор `demo-sim`) -> USB-C HID / BLE HID / ESP-NOW
        let telem = if let Some(t) = StmLink::try_take_telemetry() {
            last_stm_rx = Instant::now();
            ui.on_telemetry(t);
            Some(t)
        } else if cfg!(feature = "demo-sim") {
            let t = demo.next_sample();
            ui.on_telemetry(t);
            Some(t)
        } else {
            if Instant::now().saturating_duration_since(last_stm_rx)
                > Duration::from_millis(STM_RX_TIMEOUT_MS)
            {
                ui.on_stm_timeout();
            }
            None
        };

        if let Some(t) = telem {
            if ui.mode.uses_usb() || ui.mode.uses_ble() {
                let mut report = WheelHidReport::from_telemetry(&t, 0);
                // В режиме `DialDashMode::AuxDialChannel` крутилка M5Dial управляет осью `Dial`
                if ui.dial_mode == DialDashMode::AuxDialChannel {
                    report.aux_dial = ui.dial_aux_value;
                }
                if ui.mode.uses_usb() {
                    UsbHidBridge::publish(report);
                }
                if ui.mode.uses_ble() {
                    BleHidBridge::publish_report(report);
                }
            }
            if ui.mode.uses_esp_now() {
                RadioBridge::publish_control(&t, t.seq, ui.profiles.active_idx as u8);
            }
        }

        // Шаг Г: перерисовка круглого экрана M5Dial (по событию или по делителю)
        #[cfg(feature = "board-m5dial")]
        if ui_dirty || tick % DISPLAY_REFRESH_DIV == 0 {
            render_ui(&mut display, &ui);
            ui_dirty = false;
        }

        // Логирование статуса (удобно для WeAct ESP32-S3-B без экрана)
        if tick % LOG_STATUS_DIV == 0 {
            if ui.stm_connected {
                info!(
                    "mode={}({}) prof='{}' steer={} thr={} bat={}mV({}%)",
                    ui.mode.short_label(),
                    ui.ble_state.short_label(),
                    ui.profiles.active().name,
                    ui.latest_telem.steer_norm,
                    ui.latest_telem.throttle_norm,
                    ui.battery.voltage_mv,
                    ui.battery.soc_pct
                );
            } else {
                warn!(
                    "Waiting for STM32F411 on UART1 (GPIO1/GPIO2)... mode={} ble={}",
                    ui.mode.short_label(),
                    ui.ble_state.short_label()
                );
            }
        }
    }
}

fn execute_ui_action(action: UiAction, seq: u16) {
    match action {
        UiAction::ApplyProfile { steering, throttle } => {
            StmLink::send_axis_config(steering);
            StmLink::send_axis_config(throttle);
            #[cfg(feature = "board-m5dial")]
            BuzzerBridge::play(BeepKind::Confirm);
        }
        UiAction::ApplyAxisConfig(cfg) => StmLink::send_axis_config(cfg),
        UiAction::SetCenter(axis) => {
            StmLink::set_center(seq, axis);
            #[cfg(feature = "board-m5dial")]
            BuzzerBridge::play(BeepKind::Confirm);
        }
        UiAction::StartFocCalibration(axis) => {
            StmLink::start_calibration(seq, axis);
            #[cfg(feature = "board-m5dial")]
            BuzzerBridge::play(BeepKind::Confirm);
        }
        UiAction::SaveCalibrationToFlash => {
            StmLink::save_to_flash(seq);
            #[cfg(feature = "board-m5dial")]
            BuzzerBridge::play(BeepKind::Confirm);
        }
        UiAction::SetMotorsEnabled(en) => StmLink::enable_motors(seq, en),
        UiAction::ToggleOutputMode(mode) => {
            info!("Switched output mode to {:?}", mode);
            BleHidBridge::set_enabled(mode.uses_ble());
            #[cfg(feature = "board-m5dial")]
            BuzzerBridge::play(BeepKind::Confirm);
        }
        UiAction::BleClearBonds => {
            info!("Clearing BLE HID bonding info...");
            BleHidBridge::clear_bonds();
            #[cfg(feature = "board-m5dial")]
            BuzzerBridge::play(BeepKind::Confirm);
        }
        UiAction::RebootToUsbBootloader => {
            warn!("Entering ESP32-S3 ROM USB Download Bootloader...");
            StmLink::emergency_stop(seq);
            reboot_to_usb_download_mode();
        }
        UiAction::EmergencyStop => {
            warn!("E-STOP triggered by double-click!");
            StmLink::emergency_stop(seq);
            #[cfg(feature = "board-m5dial")]
            BuzzerBridge::play(BeepKind::Alert);
        }
    }
}

/// Программный перезапуск ESP32-S3 в встроенный ROM USB Download Bootloader:
/// возвращает внутренний USB PHY с `USB0 (OTG)` обратно на `USB_SERIAL_JTAG` (`COM9`),
/// выставляет `FORCE_DOWNLOAD_BOOT` и перезагружает МК.
fn reboot_to_usb_download_mode() -> ! {
    const RTC_CNTL_OPTION1_REG: *mut u32 = 0x6000_812C as *mut u32;
    // Возвращаем внутренний USB PHY с контроллера OTG обратно на USB-Serial-JTAG (`VID_303A&PID_1001`),
    // чтобы `espflash` шил плату через быстрый RAM-stub на штатном порту `COM9`.
    esp_hal::peripherals::USB_WRAP::regs()
        .otg_conf()
        .modify(|_, w| w.usb_pad_enable().clear_bit());
    esp_hal::peripherals::USB_DEVICE::regs()
        .conf0()
        .modify(|_, w| {
            w.phy_sel()
                .clear_bit()
                .exchg_pins_override()
                .clear_bit()
                .usb_pad_enable()
                .set_bit()
                .dp_pullup()
                .set_bit()
        });
    unsafe {
        let cur = core::ptr::read_volatile(RTC_CNTL_OPTION1_REG);
        core::ptr::write_volatile(RTC_CNTL_OPTION1_REG, cur | 0x01);
    }
    esp_hal::system::software_reset();
}
