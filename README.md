# WheelDongle

Аппаратура управления колёсным транспортом и FFB-контроллер на базе **`M5Dial (ESP32-S3)`** с двумя замкнутыми тактильными контурами BLDC FOC:
- **Руль:** гимбальный мотор **`2805 140KV`** (`12N14P`, $R \approx 10\text{–}12\,\Omega$)
- **Курок газа/тормоза:** гимбальный мотор **`2204 260KV`** (`12N14P`, $R \approx 6\text{–}8\,\Omega$)

Поддерживаются нативные режимы **USB-C HID (250 Гц)**, **Bluetooth LE HID (HOGP + Battery Service + Bonding)** и двусторонний радиоканал **ESP-NOW (100 Гц + обратная FFB-телеметрия)**.

### Аппаратные ревизии проекта

- **Rev 2.0 (основной утверждённый комплект сборки):**
  - Центральный хост **`M5Dial (ESP32-S3)`** + **2× модульных FOC-узла `ESP32-S3 SuperMini`** (по одному у каждого мотора в цепочке UART Master-Relay);
  - Драйверы **`2× SuperMini DRV8316CT`** (3PWM, 3 А пост. / 8 А пик, встроенный делитель `VCC x0.1`);
  - 21-битные магнитные SPI AMR-энкодеры **`2× LIZAO MT6835`** (до 16 МГц, аппаратный `CRC-8`);
  - 16-канальный мультиплексор **`CD74HC4067`** под 4 вида тумблеров (2-поз и 3-поз, фиксируемые и нефиксируемые);
  - Автономное питание **`2× 26650 Li-Ion (2S)`** + плата защиты **`2S BMS 20A` с балансиром** (`R005 + 101` / `430`) + USB-C зарядка **`LX-USC-V2 (IP2326)`** + 16-битный мониторинг **`INA226`** (`R010/R020`, `VBUS↔IN+`) + раздельные силовые шины **`2× MT3608` (12 В)** с TVS **`SMBJ15CA`** и защитой логики **`PTC 1A` → `WeAct TPS5450 (5 В)` + `WeAct DCM1 (3.3 В)`**.
- **Rev 1.0 (поддерживаемый базовый стенд — прошивка `firmware/stm32f411-foc` готова):**
  - `M5Dial` + один `STM32F411CEU6 WeAct BlackPill` (встроенная `W25Q64` 8 МБ) + `2× Mini FOC MS8313` + `2× AS5600` (I2C DMA) + `INA219`.

### Документация и схемы

- Архитектурная спецификация, топология Rev 2.0 / Rev 1.0, модель гаптики и UI: [`docs/architecture.md`](docs/architecture.md)
- Детализированное руководство по распайке, защите питания, тумблерам и полный BOM: [`docs/wiring.md`](docs/wiring.md)
- **Многостраничный альбом детализированных схем подключения для печати (6 листов A4):** [`docs/printable_schematics.html`](docs/printable_schematics.html)
- **Каталог габаритов и посадочных размеров всех компонентов (1:1 мм):** [`docs/dimensions.md`](docs/dimensions.md)
- **3D-компоновка корпуса Colt 2011 Rev 2.6 (двухопорная скоба газа/тормоза `±15 мм` с регулировкой `13.5..19.5 мм`, 8-угольные адаптеры энкодеров, валы `Ø6×2 мм`, модульные кассеты FOC):** [`docs/enclosure_colt2011.md`](docs/enclosure_colt2011.md)
- **Интерактивный офлайн 3D-просмотрщик корпуса Colt 2011 и оборудования (WebGL):** [`docs/equipment_3d_viewer.html`](docs/equipment_3d_viewer.html)
- **3D CAD-библиотека (OpenSCAD `.scad`, бинарные `.stl` и цветные `.obj/.mtl`):** [`cad/`](cad/)

## Структура репозитория

```text
WheelDongle/
├── Cargo.toml                        # Корневой workspace (библиотеки no_std + 25 unit-тестов на ПК)
├── crates/
│   ├── protocol/                     # Общий no_std протокол UART (COBS + postcard + CRC-16/CCITT + aux + АКБ)
│   ├── haptic-math/                  # no_std математика FOC (SVPWM, fast_sin_cos LUT), HapticEngine, тепловая модель
│   └── host-core/                    # no_std логика хоста (18-Б USB/BLE HID, 4 пресета, DialUi 6 экранов + жесты, ESP-NOW)
├── firmware/
│   ├── m5dial-host/                  # Прошивка хоста ESP32-S3 (esp-hal, USB-C HID, BLE HOGP, GC9A01, FT3267, баззер, АКБ)
│   └── stm32f411-foc/                # RT-прошивка стенда Rev 1.0 на STM32F411 (Embassy 2 кГц, TIM1/TIM3, AS5600, W25Q64)
├── cad/
│   ├── openscad/                     # Параметрические модели оборудования и полная сборка корпуса Colt 2011 (.scad)
│   ├── stl/                          # 35 деталей + сборки корпуса Colt 2011 и подузлов крепления (.stl, 1:1 мм)
│   └── obj/                          # Многоцветные 3D-модели, подузлы и сборки с палитрой материалов (.obj + materials.mtl)
├── tools/
│   └── cad-gen/                      # Генератор твердотельных 3D-сеток, автотест 3D-коллизий/зазоров и офлайн WebGL-вьюера
└── docs/
    ├── architecture.md               # Архитектурная спецификация Rev 2.0 / Rev 1.0, раскладка частот и статус этапов
    ├── wiring.md                     # Руководство по распайке питания 2×26650/BMS/INA226/MT3608, узлов S3 и полный BOM
    ├── dimensions.md                 # Справочник проверенных габаритов и посадочных мест всех 35 узлов и печатных деталей
    ├── enclosure_colt2011.md         # Компоновка корпуса Rev 2.6, двухопорная скоба газа/тормоза, 8-угольники и кассеты FOC
    ├── equipment_3d_viewer.html      # Автономный интерактивный 3D-просмотрщик корпуса и подузлов крепления (WebGL)
    └── printable_schematics.html     # Альбом векторных монтажных схем формата A4 (6 листов) для печати
```

## Быстрый старт (тесты и проверка качества на ПК)

Библиотеки `wheel-protocol`, `haptic-math` и `wheel-host-core` собираются и тестируются на обычном `stable` Rust без кросс-компиляторов (25 unit-тестов):

```powershell
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
```

## Подготовка тулчейнов и сборка прошивок МК

### 1. Хост `M5Dial` / `ESP32-S3` (`firmware/m5dial-host`)

```powershell
cargo install espup espflash --locked
espup install
```

Сборка и прошивка с тулчейном `+esp`:

```powershell
cd firmware/m5dial-host
# M5Dial + 2S АКБ (по умолчанию, USB-C HID без радиостека):
cargo +esp build --release
# M5Dial + 2S АКБ + Bluetooth LE джойстик (BLE HOGP + Battery Service + Bonding):
cargo +esp build --release --features ble-hid
# M5Dial в автономном демо-режиме (проверка USB-C/BLE HID, экрана GC9A01 и тача без моторного узла):
cargo +esp build --release --features ble-hid,demo-sim
# Безэкранная плата ESP32-S3 (WeAct S3-B / SuperMini) + 2S АКБ + BLE HID:
cargo +esp build --release --no-default-features --features board-weact-s3b,battery-2s,ble-hid,demo-sim
# Прошивка по USB-C (автосброс через watchdog после записи):
espflash flash --after watchdog-reset target/xtensa-esp32s3-none-elf/release/m5dial-host
```

#### Управление на M5Dial и Bluetooth LE джойстик
- **Кольцо энкодера (адаптивный шаг)**: при изменении числовых значений (`DIAL: STEER TRIM`, `DIAL: AUX CH`, редактирование в `LiveTuning`) — точность **1 тик**; при навигации по спискам меню, пресетам и страницам — **4 тика на пункт**.
- **Кнопка под экраном**: короткий клик — меню / выбор / снятие `E-Stop`; удержание ≥ 700 мс — переключение режима `USB → BLE → RC → HYB` (на дашборде) или возврат на дашборд; **двойной клик** — мгновенный `E-Stop` моторов с любого экрана.
- **Ёмкостный тачскрин `FT3267`**: **свайп слева-направо — универсальный выход «Назад»**, свайп справа-налево листает экраны по кругу, свайп вверх открывает меню, свайп вниз переключает режим вывода или возвращает на дашборд, тап по верхней/нижней дуге дашборда открывает тюнинг руля `2805` / курка `2204`.
- **Подключение по Bluetooth LE (`--features ble-hid`)**: переключите режим на **`BLE`** → на экране появится **`[BLE ADV]`** → выполните сопряжение с **`WheelDongle BLE`**. Для сброса привязки выберите `MAIN MENU → CALIB & FLASH → BLE CLEAR BOND`.
- **Прошивка без разборки корпуса**: удерживайте кнопку под экраном **4 секунды** (или выберите `MAIN MENU → CALIB & FLASH → USB BOOTLOADER`).

### 2. Базовый FOC-стенд Rev 1.0 на `STM32F411CEU6` (`firmware/stm32f411-foc`)

```powershell
rustup target add thumbv7em-none-eabihf
cargo install probe-rs-tools --locked

cd firmware/stm32f411-foc
# WeAct BlackPill 25 МГц + USB-C консоль отладки (по умолчанию):
cargo build --release
# WeAct BlackPill 8 МГц + USB-C консоль отладки:
cargo build --release --no-default-features --features hse-8mhz,debug-usb
# Автономный стенд (моторы включаются сразу без M5Dial):
cargo build --release --features standalone-bench
```

При подключении USB-C к BlackPill (с фичей `debug-usb`) открывается виртуальный COM-порт (`STM32F411 FOC Debug Console`) с командами: `help`, `status`, `aux`, `stream on|off`, `en 1|0`, `stop`, `cal s|t`, `zero s|t`, `save`, `wipe`, `preset pistol|sim`, `range/spring/damp/vlim`, `pulse s|t`, `reset_stats`.
