//! Модуль беспроводного Bluetooth LE джойстика (BLE HID over GATT Profile — HOGP).
//!
//! Активируется Cargo-фичей `ble-hid` и использует стек `esp-wifi (ble)` + `trouble-host`
//! с поддержкой шифрования/сопряжения (SMP Security / Just Works Bonding).
//!
//! Экспортируемые GATT-сервисы:
//! - **GAP (`0x1800`)**: имя `WheelDongle BLE`, Appearance = `Gamepad (0x03C4)`
//! - **Device Information (`0x180A`)**: `Manufacturer Name (0x2A29)`, `PnP ID (0x2A50)`
//! - **Battery Service (`0x180F`)**: `Battery Level (0x2A19)` (реальный заряд АКБ с `INA219`)
//! - **HID Service (`0x1812`)**:
//!   - `HID Information (0x2A4A)` = HID v1.11, Normally Connectable
//!   - `Report Map (0x2A4B)` = `WHEEL_BLE_HID_REPORT_DESCRIPTOR` (16 кнопок + 8 осей, 18 байт)
//!   - `HID Control Point (0x2A4C)`
//!   - `Protocol Mode (0x2A4E)` = Report Protocol (`0x01`)
//!   - `Input Report (0x2A4D)` (Read + Notify) + `Report Reference (0x2908) = [0x01, 0x01]`
//!
//! При сборке без фичи `ble-hid` предоставляет нулевую заглушку `BleHidBridge`,
//! чтобы остальной код прошивки не зависел от наличия радиостека.

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use wheel_host_core::{BleLinkState, WheelHidReport};

#[cfg(feature = "ble-hid")]
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
#[cfg(feature = "ble-hid")]
use embassy_sync::signal::Signal;

const STATE_DISABLED: u8 = 0;
const STATE_ADVERTISING: u8 = 1;
const STATE_CONNECTED: u8 = 2;

static BLE_STATE: AtomicU8 = AtomicU8::new(STATE_DISABLED);
static BLE_ENABLED: AtomicBool = AtomicBool::new(false);
static BLE_CLEAR_BONDS_REQ: AtomicBool = AtomicBool::new(false);

#[cfg(feature = "ble-hid")]
static BLE_CONTROL_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
#[cfg(feature = "ble-hid")]
static BLE_REPORT_SIGNAL: Signal<CriticalSectionRawMutex, WheelHidReport> = Signal::new();
#[cfg(feature = "ble-hid")]
static BLE_BATTERY_PCT: AtomicU8 = AtomicU8::new(100);

/// Потокобезопасный фасад управления BLE HID-джойстиком (единый API с и без фичи `ble-hid`).
pub struct BleHidBridge;

impl BleHidBridge {
    /// Включает или выключает режим BLE HID (когда пользователь выбирает `OutputMode::BleHid`).
    #[inline]
    pub fn set_enabled(enabled: bool) {
        let prev = BLE_ENABLED.swap(enabled, Ordering::Relaxed);
        if prev != enabled {
            #[cfg(feature = "ble-hid")]
            BLE_CONTROL_SIGNAL.signal(());
            #[cfg(not(feature = "ble-hid"))]
            if enabled {
                log::warn!("BLE HID mode selected, but firmware was built without `--features ble-hid`");
            }
        }
    }

    /// Публикует свежий 18-байтовый HID-отчёт для отправки по BLE GATT Notify.
    #[inline]
    pub fn publish_report(report: WheelHidReport) {
        #[cfg(feature = "ble-hid")]
        BLE_REPORT_SIGNAL.signal(report);
        #[cfg(not(feature = "ble-hid"))]
        let _ = report;
    }

    /// Обновляет процент заряда АКБ (`0..=100`) для BLE Battery Service (`0x180F`).
    #[inline]
    pub fn publish_battery(soc_pct: u8) {
        #[cfg(feature = "ble-hid")]
        BLE_BATTERY_PCT.store(soc_pct.min(100), Ordering::Relaxed);
        #[cfg(not(feature = "ble-hid"))]
        let _ = soc_pct;
    }

    /// Запрашивает сброс всех сопряжений (Bonding) и перезапуск рекламы для нового хоста.
    #[inline]
    pub fn clear_bonds() {
        BLE_CLEAR_BONDS_REQ.store(true, Ordering::Relaxed);
        #[cfg(feature = "ble-hid")]
        BLE_CONTROL_SIGNAL.signal(());
    }

    /// Возвращает текущее состояние BLE-канала для отображения на экране M5Dial.
    #[inline]
    pub fn state() -> BleLinkState {
        match BLE_STATE.load(Ordering::Relaxed) {
            STATE_ADVERTISING => BleLinkState::Advertising,
            STATE_CONNECTED => BleLinkState::Connected,
            _ => BleLinkState::Disabled,
        }
    }
}

#[cfg(feature = "ble-hid")]
mod active {
    use core::sync::atomic::Ordering;

    use bt_hci::controller::ExternalController;
    use embassy_futures::join::join;
    use embassy_futures::select::{select, Either};
    use embassy_sync::blocking_mutex::raw::NoopRawMutex;
    use embassy_time::{Duration, Ticker};
    use esp_hal::peripherals::BT;
    use esp_hal::rng::Rng;
    use esp_wifi::ble::controller::BleConnector;
    use esp_wifi::EspWifiController;
    use log::{debug, info, warn};
    use rand_core::{CryptoRng, RngCore};
    use static_cell::StaticCell;
    use trouble_host::prelude::*;
    use wheel_host_core::{
        ble_pnp_id, WHEEL_BLE_HID_REPORT_DESCRIPTOR, WHEEL_BLE_HID_REPORT_ID, WHEEL_HID_REPORT_LEN,
    };

    use super::{
        BLE_BATTERY_PCT, BLE_CLEAR_BONDS_REQ, BLE_CONTROL_SIGNAL, BLE_ENABLED, BLE_REPORT_SIGNAL,
        BLE_STATE, STATE_ADVERTISING, STATE_CONNECTED, STATE_DISABLED,
    };
    use crate::config::ble_hid::{
        BLE_ADV_INTERVAL_MS, BLE_CONN_MAX_US, BLE_CONN_MIN_US, BLE_DEVICE_NAME, BLE_HID_VERSION,
        BLE_NOTIFY_HZ, BLE_STATIC_ADDR,
    };
    use crate::config::usb_hid::{USB_MANUFACTURER, USB_PID, USB_VID};

    const CONNECTIONS_MAX: usize = 1;
    const L2CAP_CHANNELS_MAX: usize = 3; // ATT + SMP + L2CAP Signaling
    const MAX_ATTRIBUTES: usize = 32;
    const MAX_CCCD_ENTRIES: usize = 4;
    const HCI_SLOTS: usize = 20;

    // Стандартные 16-битные Bluetooth SIG UUID (little-endian)
    const UUID_DEVICE_INFO_SERVICE: [u8; 2] = 0x180Au16.to_le_bytes();
    const UUID_BATTERY_SERVICE: [u8; 2] = 0x180Fu16.to_le_bytes();
    const UUID_HID_SERVICE: [u8; 2] = 0x1812u16.to_le_bytes();

    const UUID_BATTERY_LEVEL: [u8; 2] = 0x2A19u16.to_le_bytes();
    const UUID_MANUFACTURER_NAME: [u8; 2] = 0x2A29u16.to_le_bytes();
    const UUID_PNP_ID: [u8; 2] = 0x2A50u16.to_le_bytes();

    const UUID_HID_INFO: [u8; 2] = 0x2A4Au16.to_le_bytes();
    const UUID_REPORT_MAP: [u8; 2] = 0x2A4Bu16.to_le_bytes();
    const UUID_HID_CONTROL_POINT: [u8; 2] = 0x2A4Cu16.to_le_bytes();
    const UUID_HID_REPORT: [u8; 2] = 0x2A4Du16.to_le_bytes();
    const UUID_PROTOCOL_MODE: [u8; 2] = 0x2A4Eu16.to_le_bytes();
    const UUID_REPORT_REFERENCE: [u8; 2] = 0x2908u16.to_le_bytes();

    // HID Information: bcdHID = 0x0111 (1.11), bCountryCode = 0x00, Flags = 0x02 (NormallyConnectable)
    static HID_INFO_VALUE: [u8; 4] = [0x11, 0x01, 0x00, 0x02];
    // Report Reference: [Report ID = 1, Report Type = 1 (Input)]
    static REPORT_REF_INPUT: [u8; 2] = [WHEEL_BLE_HID_REPORT_ID, 0x01];
    static PNP_ID_VALUE: [u8; 7] = ble_pnp_id(USB_VID, USB_PID, BLE_HID_VERSION);
    static MANUFACTURER_VALUE: &str = USB_MANUFACTURER;
    static REPORT_MAP_VALUE: &[u8] = WHEEL_BLE_HID_REPORT_DESCRIPTOR;

    // Appearance Gamepad (0x03C4) по стандарту Bluetooth SIG Assigned Numbers
    static APPEARANCE_GAMEPAD: BluetoothUuid16 = BluetoothUuid16::new(0x03C4);

    static BLE_RESOURCES: StaticCell<
        HostResources<DefaultPacketPool, CONNECTIONS_MAX, L2CAP_CHANNELS_MAX>,
    > = StaticCell::new();

    /// Адаптер аппаратного ГСЧ `esp_hal::rng::Rng` под `rand_core 0.6` (`CryptoRng`) для SMP Security.
    struct EspCryptoRng(Rng);

    impl RngCore for EspCryptoRng {
        fn next_u32(&mut self) -> u32 {
            self.0.random()
        }

        fn next_u64(&mut self) -> u64 {
            let lo = self.0.random() as u64;
            let hi = self.0.random() as u64;
            (hi << 32) | lo
        }

        fn fill_bytes(&mut self, dest: &mut [u8]) {
            self.0.read(dest);
        }

        fn try_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), rand_core::Error> {
            self.0.read(dest);
            Ok(())
        }
    }

    impl CryptoRng for EspCryptoRng {}

    /// Фоновая задача BLE HID over GATT (HOGP) на ESP32-S3.
    #[embassy_executor::task]
    pub async fn ble_hid_task(
        wifi_init: &'static EspWifiController<'static>,
        bt: BT<'static>,
        rng: Rng,
    ) {
        let connector = BleConnector::new(wifi_init, bt);
        let controller: ExternalController<_, HCI_SLOTS> = ExternalController::new(connector);

        let resources = BLE_RESOURCES.init(HostResources::new());
        let mut crypto_rng = EspCryptoRng(rng);
        let address = Address::random(BLE_STATIC_ADDR);

        let stack = trouble_host::new(controller, resources)
            .set_random_address(address)
            .set_random_generator_seed(&mut crypto_rng);
        let Host {
            mut peripheral,
            mut runner,
            ..
        } = stack.build();

        // Буферы изменяемых GATT-характеристик (хранятся на стеке задачи, заимствуются AttributeTable)
        let mut battery_store = [100u8; 1];
        let mut protocol_mode_store = [0x01u8; 1]; // 1 = Report Protocol
        let mut control_point_store = [0x00u8; 1];
        let mut input_report_store = [0u8; WHEEL_HID_REPORT_LEN];

        let mut table: AttributeTable<'_, NoopRawMutex, MAX_ATTRIBUTES> = AttributeTable::new();
        GapConfig::Peripheral(PeripheralConfig {
            name: BLE_DEVICE_NAME,
            appearance: &APPEARANCE_GAMEPAD,
        })
        .build(&mut table)
        .expect("BLE GAP table build failed");

        // 1. Device Information Service (0x180A) — Manufacturer + PnP ID
        {
            let mut dis = table.add_service(Service::new(UUID_DEVICE_INFO_SERVICE));
            dis.add_characteristic_ro(UUID_MANUFACTURER_NAME, &MANUFACTURER_VALUE);
            dis.add_characteristic_ro(UUID_PNP_ID, &PNP_ID_VALUE);
            dis.build();
        }

        // 2. Battery Service (0x180F) — уровень заряда АКБ с INA219
        let battery_char: Characteristic<u8> = {
            let mut bas = table.add_service(Service::new(UUID_BATTERY_SERVICE));
            let c = bas
                .add_characteristic(
                    UUID_BATTERY_LEVEL,
                    &[CharacteristicProp::Read, CharacteristicProp::Notify],
                    100u8,
                    &mut battery_store,
                )
                .build();
            bas.build();
            c
        };

        // 3. HID Service (0x1812) — полный профиль HOGP
        let input_report_char: Characteristic<[u8; WHEEL_HID_REPORT_LEN]> = {
            let mut hid = table.add_service(Service::new(UUID_HID_SERVICE));
            hid.add_characteristic_ro(UUID_HID_INFO, &HID_INFO_VALUE);
            hid.add_characteristic_ro(UUID_REPORT_MAP, &REPORT_MAP_VALUE);
            hid.add_characteristic(
                UUID_HID_CONTROL_POINT,
                &[CharacteristicProp::WriteWithoutResponse],
                0u8,
                &mut control_point_store,
            );
            hid.add_characteristic(
                UUID_PROTOCOL_MODE,
                &[
                    CharacteristicProp::Read,
                    CharacteristicProp::WriteWithoutResponse,
                ],
                0x01u8,
                &mut protocol_mode_store,
            );
            let mut report_builder = hid.add_characteristic(
                UUID_HID_REPORT,
                &[CharacteristicProp::Read, CharacteristicProp::Notify],
                [0u8; WHEEL_HID_REPORT_LEN],
                &mut input_report_store,
            );
            report_builder.add_descriptor_ro::<[u8; 2], _>(UUID_REPORT_REFERENCE, &REPORT_REF_INPUT);
            let report_char = report_builder.build();
            hid.build();
            report_char
        };

        let server: AttributeServer<'_, NoopRawMutex, DefaultPacketPool, MAX_ATTRIBUTES, MAX_CCCD_ENTRIES, CONNECTIONS_MAX> =
            AttributeServer::new(table);

        // Кодируем Advertising Data (<= 31 байт): Flags + UUIDs (HID+BAS) + Appearance (Gamepad) + Name
        let mut adv_buf = [0u8; 31];
        let mut scan_buf = [0u8; 31];
        let service_uuids_bytes: [u8; 4] = [
            UUID_HID_SERVICE[0],
            UUID_HID_SERVICE[1],
            UUID_BATTERY_SERVICE[0],
            UUID_BATTERY_SERVICE[1],
        ];
        let appearance_bytes = 0x03C4u16.to_le_bytes(); // Gamepad
        let adv_len = AdStructure::encode_slice(
            &[
                AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
                // Complete List of 16-bit Service Class UUIDs (AD type 0x03)
                AdStructure::Unknown {
                    ty: 0x03,
                    data: &service_uuids_bytes,
                },
                // Appearance (AD type 0x19) = Gamepad (0x03C4)
                AdStructure::Unknown {
                    ty: 0x19,
                    data: &appearance_bytes,
                },
                AdStructure::CompleteLocalName(BLE_DEVICE_NAME.as_bytes()),
            ],
            &mut adv_buf,
        )
        .expect("BLE adv_data exceeds 31 bytes");
        let scan_len = AdStructure::encode_slice(
            &[AdStructure::CompleteLocalName(BLE_DEVICE_NAME.as_bytes())],
            &mut scan_buf,
        )
        .unwrap_or(0);

        info!(
            "BLE HID HOGP stack ready (addr={}, name='{}', adv={}B)",
            address, BLE_DEVICE_NAME, adv_len
        );

        let ble_runner = async {
            loop {
                if let Err(e) = runner.run().await {
                    warn!("BLE runner error: {:?}", e);
                }
            }
        };

        let gatt_loop = async {
            loop {
                // Очистка сопряжений по запросу из меню M5Dial (`BLE CLEAR BOND`)
                if BLE_CLEAR_BONDS_REQ.swap(false, Ordering::Relaxed) {
                    let bonds = stack.get_bond_information();
                    let count = bonds.len();
                    for b in bonds {
                        let _ = stack.remove_bond_information(b.identity);
                    }
                    info!("BLE bonds cleared ({} removed)", count);
                }

                // Если режим BLE не выбран — радио молчит и не рекламируется
                if !BLE_ENABLED.load(Ordering::Relaxed) {
                    BLE_STATE.store(STATE_DISABLED, Ordering::Relaxed);
                    BLE_CONTROL_SIGNAL.wait().await;
                    continue;
                }

                BLE_STATE.store(STATE_ADVERTISING, Ordering::Relaxed);
                info!("BLE HID advertising as '{}'...", BLE_DEVICE_NAME);

                let adv_params = AdvertisementParameters {
                    interval_min: Duration::from_millis(BLE_ADV_INTERVAL_MS),
                    interval_max: Duration::from_millis(BLE_ADV_INTERVAL_MS),
                    ..Default::default()
                };

                let adv_result = peripheral
                    .advertise(
                        &adv_params,
                        Advertisement::ConnectableScannableUndirected {
                            adv_data: &adv_buf[..adv_len],
                            scan_data: &scan_buf[..scan_len],
                        },
                    )
                    .await;

                let advertiser = match adv_result {
                    Ok(a) => a,
                    Err(e) => {
                        warn!("BLE advertise start error: {:?}", e);
                        embassy_time::Timer::after_millis(500).await;
                        continue;
                    }
                };

                // Ждём подключения хоста ИЛИ отмены (переключение режима / очистка бондов)
                let conn = match select(advertiser.accept(), wait_ble_interrupt()).await {
                    Either::First(Ok(c)) => c,
                    Either::First(Err(e)) => {
                        warn!("BLE accept error: {:?}", e);
                        continue;
                    }
                    Either::Second(()) => {
                        info!("BLE advertising stopped by mode/bond change");
                        continue;
                    }
                };

                // Запрашиваем низколатентный интервал опроса (7.5–15 мс) для плавного джойстика
                let low_lat = ConnectParams {
                    min_connection_interval: Duration::from_micros(BLE_CONN_MIN_US),
                    max_connection_interval: Duration::from_micros(BLE_CONN_MAX_US),
                    max_latency: 0,
                    event_length: Duration::from_millis(0),
                    supervision_timeout: Duration::from_secs(4),
                };
                if let Err(e) = conn.update_connection_params(&stack, &low_lat).await {
                    debug!("BLE conn param update skipped: {:?}", e);
                }

                let gatt_conn = match conn.with_attribute_server(&server) {
                    Ok(gc) => gc,
                    Err(e) => {
                        warn!("BLE GATT attach error: {:?}", e);
                        continue;
                    }
                };

                BLE_STATE.store(STATE_CONNECTED, Ordering::Relaxed);
                info!("BLE HID client connected!");

                // 1. Обработка GATT-запросов, CCCD-подписок и SMP-сопряжения (Bonding)
                let gatt_events = async {
                    loop {
                        match gatt_conn.next().await {
                            GattConnectionEvent::Disconnected { reason } => {
                                info!("BLE HID disconnected: {:?}", reason);
                                break;
                            }
                            GattConnectionEvent::Bonded { bond_info } => {
                                info!("BLE HID bonded with {:?}", bond_info.identity);
                            }
                            GattConnectionEvent::ConnectionParamsUpdated {
                                conn_interval, ..
                            } => {
                                info!("BLE conn interval updated: {:?}", conn_interval);
                            }
                            GattConnectionEvent::Gatt { event } => match event.accept() {
                                Ok(reply) => reply.send().await,
                                Err(e) => warn!("BLE GATT reply error: {:?}", e),
                            },
                            _ => {}
                        }
                    }
                };

                // 2. Поток отправки 18-байтовых HID-отчётов и уровня заряда АКБ
                let notify_loop = async {
                    let mut ticker = Ticker::every(Duration::from_hz(BLE_NOTIFY_HZ));
                    let mut last_report: Option<[u8; WHEEL_HID_REPORT_LEN]> = None;
                    let mut last_bat: u8 = 255;

                    loop {
                        ticker.next().await;

                        if !BLE_ENABLED.load(Ordering::Relaxed)
                            || BLE_CLEAR_BONDS_REQ.load(Ordering::Relaxed)
                        {
                            gatt_conn.raw().disconnect();
                            break;
                        }

                        if let Some(report) = BLE_REPORT_SIGNAL.try_take() {
                            let bytes = report.to_bytes();
                            if last_report.as_ref() != Some(&bytes) {
                                last_report = Some(bytes);
                                if let Err(e) = input_report_char.notify(&gatt_conn, &bytes).await {
                                    debug!("BLE HID notify skipped: {:?}", e);
                                }
                            }
                        }

                        let soc = BLE_BATTERY_PCT.load(Ordering::Relaxed);
                        if soc != last_bat {
                            last_bat = soc;
                            let _ = battery_char.notify(&gatt_conn, &soc).await;
                        }
                    }
                };

                let _ = select(gatt_events, notify_loop).await;
                BLE_STATE.store(STATE_DISABLED, Ordering::Relaxed);
            }
        };

        let _ = join(ble_runner, gatt_loop).await;
    }

    async fn wait_ble_interrupt() {
        loop {
            BLE_CONTROL_SIGNAL.wait().await;
            if !BLE_ENABLED.load(Ordering::Relaxed)
                || BLE_CLEAR_BONDS_REQ.load(Ordering::Relaxed)
            {
                break;
            }
        }
    }
}

#[cfg(feature = "ble-hid")]
pub use active::ble_hid_task;
