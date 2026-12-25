# WheelDongle

Аппаратура управления колёсным транспортом на базе **M5Dial (ESP32-S3)** и **STM32F411CEU6 (WeAct BlackPill)** с двумя замкнутыми тактильными контурами BLDC FOC (**Mini FOC MS8313** + **AS5600**: руль **2805 140KV** и курок **2204 260KV**), 16-канальным мультиплексором тумблеров **CD74HC4067**, энергонезависимой памятью **W25Q64 (8 МБ)**, мониторингом АКБ **INA219**, нативными режимами **USB-C HID** и **Bluetooth LE HID (HOGP)** джойстика, а также модульным радиоканалом **ESP-NOW**.

- Архитектурная спецификация, распиновка, модель гаптики и UI: [`docs/architecture.md`](docs/architecture.md)
- Практическая схема соединений, питания, тумблеров и защит: [`docs/wiring.md`](docs/wiring.md)

## Структура репозитория

```text
WheelDongle/
├── Cargo.toml                  # Корневой workspace (библиотеки no_std + 25 unit-тестов на ПК)
├── crates/
│   ├── protocol/               # Общий no_std протокол UART (COBS + postcard + CRC-16/CCITT + aux + АКБ)
│   ├── haptic-math/            # no_std математика FOC (SVPWM, fast_sin_cos LUT), HapticEngine, тепловая модель
│   └── host-core/              # no_std логика хоста (18-Б USB/BLE HID, 4 пресета, DialUi 6 экранов + жесты, ESP-NOW)
├── firmware/
│   ├── stm32f411-foc/          # RT-прошивка STM32F411 (Embassy 2 кГц, TIM1/TIM3, I2C1/I2C2 DMA, W25Q64, USB CDC)
│   └── m5dial-host/            # Прошивка хоста ESP32-S3 (esp-hal, USB-C HID, BLE HOGP, GC9A01, FT3267, баззер, INA219)
└── docs/
    ├── architecture.md         # Полная архитектурная спецификация, распиновка, UI и статус этапов
    ├── wiring.md               # Схема распайки питания, моторов, CD74HC4067 и датчиков АКБ (INA219 / INA226)
    └── printable_schematics.html # Комплект векторных монтажных схем формата A4 (3 листа) для печати
```

## Быстрый старт (тесты и проверка качества на ПК)

Библиотеки `wheel-protocol`, `haptic-math` и `wheel-host-core` собираются и тестируются на обычном `stable` Rust без кросс-компиляторов (25 unit-тестов):

```powershell
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
```

## Подготовка тулчейнов и сборка прошивок МК

### 1. STM32F411CEU6 (`firmware/stm32f411-foc`)

```powershell
rustup target add thumbv7em-none-eabihf
cargo install probe-rs-tools --locked
```

Сборка и прошивка через ST-Link (поддерживаются платы WeAct BlackPill с кварцем 25 МГц и 8 МГц, встроенная 8 МБ W25Q64 Flash на `SPI1` и отладочная USB-C консоль на `PA11`/`PA12`):

```powershell
cd firmware/stm32f411-foc
# WeAct 25 МГц + USB-C консоль отладки (по умолчанию):
cargo build --release
# WeAct 8 МГц + USB-C консоль отладки:
cargo build --release --no-default-features --features hse-8mhz,debug-usb
# Автономный стенд (моторы включаются сразу без ESP32):
cargo build --release --features standalone-bench
# Минимальная продакшн-сборка без USB-C консоли:
cargo build --release --no-default-features --features hse-25mhz
```

При подключении USB-C кабеля к BlackPill (с фичей `debug-usb`) открывается виртуальный COM-порт (`STM32F411 FOC Debug Console`) с командами: `help`, `status` (углы, `u_q`, $V_{\text{bus}}$, нагрев, `last_us`/`max_us`/`overruns`), `aux` (сырые 12-бит АЦП и 16 каналов `CD74HC4067`), `stream on|off` (10 Гц Teleplot), `en 1|0`, `stop`, `cal s|t`, `zero s|t`, `save`, `wipe`, `preset pistol|sim`, `range/spring/damp/vlim`, `pulse s|t`, `reset_stats`.

### 2. M5Dial / WeAct ESP32-S3-B (`firmware/m5dial-host`)

```powershell
cargo install espup espflash --locked
espup install
```

После установки `espup` соберите и прошейте нужную плату с тулчейном `+esp`:

```powershell
cd firmware/m5dial-host
# M5Dial + 2S АКБ (по умолчанию, USB-C HID без радиостека):
cargo +esp build --release
# M5Dial + 2S АКБ + Bluetooth LE джойстик (BLE HOGP + Battery Service + Bonding):
cargo +esp build --release --features ble-hid
# M5Dial в автономном демо-режиме (проверка USB-C/BLE HID, экрана GC9A01 и тача без STM32):
cargo +esp build --release --features ble-hid,demo-sim
# Макетка WeAct ESP32-S3-B + 2S АКБ + Bluetooth LE джойстик (+ демо-режим без STM32):
cargo +esp build --release --no-default-features --features board-weact-s3b,battery-2s,ble-hid,demo-sim
# Прошивка по USB-C (автосброс через watchdog после записи):
espflash flash --after watchdog-reset target/xtensa-esp32s3-none-elf/release/m5dial-host
```

#### Управление на M5Dial и Bluetooth LE джойстик
- **Кольцо энкодера (адаптивный шаг)**: при изменении числовых значений (триммер угла `DIAL: STEER TRIM`, виртуальная ось `DIAL: AUX CH`, редактирование параметров `LiveTuning`) — максимальная точность **1 тик**; при навигации по спискам меню, пресетам и страницам — **4 тика на пункт** против случайных перескоков.
- **Кнопка под экраном**: короткий клик — меню / выбор / снятие `E-Stop`; удержание ≥ 700 мс — переключение режима `USB → BLE → RC → HYB` (на дашборде) или возврат на дашборд; **двойной клик** — мгновенный `E-Stop` моторов с любого экрана.
- **Ёмкостный тачскрин `FT3267`**: **свайп слева-направо — универсальный выход «Назад»** во всех режимах, свайп справа-налево листает экраны по кругу, свайп вверх открывает меню, свайп вниз переключает `USB/BLE/RC/HYB` или возвращает на дашборд, тап по верхней/нижней дуге дашборда сразу открывает тюнинг руля `2805` / курка `2204`.
- **Подключение по Bluetooth LE (`--features ble-hid`)**: переключите режим на **`BLE`** (свайп вниз или долгое нажатие на дашборде). На экране появится **`[BLE ADV]`** — найдите устройство **`WheelDongle BLE`** в настройках Bluetooth на Windows / Android / iOS / Linux и выполните сопряжение. После подключения статус сменится на **`[BLE OK]`** (18-байтовый джойстик + реальный заряд АКБ в системе). Для перепривязки к другому ПК/телефону выберите `MAIN MENU → CALIB & FLASH → BLE CLEAR BOND`.
- **Прошивка без разборки корпуса**: удерживайте переднюю кнопку под экраном **4 секунды** (или выберите `MAIN MENU → CALIB & FLASH → USB BOOTLOADER`) — ESP32-S3 программно перейдёт в режим прошивки по USB-C без нажатия скрытой кнопки `G0`.
