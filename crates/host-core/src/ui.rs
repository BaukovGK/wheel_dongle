use wheel_protocol::{AxisConfig, AxisId, BatteryTelemetry, StatusFlags, TelemetryFast};

use crate::profiles::{ProfileBank, TuningParam};
use crate::radio::{BleLinkState, OutputMode};

/// Режим работы кольца энкодера M5Dial на главном экране (`Dashboard`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DialDashMode {
    /// Вращение кольца на дашборде быстро меняет угол упоров руля (±5°).
    QuickRangeTrim,
    /// Вращение кольца на дашборде работает как доп. канал-крутилка (`aux_dial`, -32767..+32767)
    /// для USB HID / ESP-NOW (например, триммер, круиз-контроль или управление камерой/лебёдкой).
    AuxDialChannel,
}

impl DialDashMode {
    pub const fn label(self) -> &'static str {
        match self {
            Self::QuickRangeTrim => "DIAL: STEER TRIM",
            Self::AuxDialChannel => "DIAL: AUX CH",
        }
    }

    pub const fn toggle(self) -> Self {
        match self {
            Self::QuickRangeTrim => Self::AuxDialChannel,
            Self::AuxDialChannel => Self::QuickRangeTrim,
        }
    }
}

/// Пункты главного кругового меню M5Dial (выбираются вращением кольца + клик).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MainMenuItem {
    Profiles,
    TuneSteering,
    TuneThrottle,
    AuxPower,
    Calibration,
    ToggleDialMode,
    BackToDash,
}

impl MainMenuItem {
    pub const ALL: [Self; 7] = [
        Self::Profiles,
        Self::TuneSteering,
        Self::TuneThrottle,
        Self::AuxPower,
        Self::Calibration,
        Self::ToggleDialMode,
        Self::BackToDash,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Profiles => "PROFILES",
            Self::TuneSteering => "TUNE STEER 2805",
            Self::TuneThrottle => "TUNE THROT 2204",
            Self::AuxPower => "AUX & POWER",
            Self::Calibration => "CALIB & FLASH",
            Self::ToggleDialMode => "DIAL MODE",
            Self::BackToDash => "BACK TO DASH",
        }
    }
}

/// Действия на экране калибровки и сервисных операций.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibMenuItem {
    CalibSteering,
    CalibThrottle,
    ZeroSteering,
    ZeroThrottle,
    SaveToFlash,
    ToggleMotors,
    BleClearBonds,
    RebootBootloader,
    Back,
}

impl CalibMenuItem {
    pub const ALL: [Self; 9] = [
        Self::CalibSteering,
        Self::CalibThrottle,
        Self::ZeroSteering,
        Self::ZeroThrottle,
        Self::SaveToFlash,
        Self::ToggleMotors,
        Self::BleClearBonds,
        Self::RebootBootloader,
        Self::Back,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            Self::CalibSteering => "CAL STEER 2805",
            Self::CalibThrottle => "CAL THROT 2204",
            Self::ZeroSteering => "ZERO STEER",
            Self::ZeroThrottle => "ZERO THROTTLE",
            Self::SaveToFlash => "SAVE W25Q64",
            Self::ToggleMotors => "MOTORS ON/OFF",
            Self::BleClearBonds => "BLE CLEAR BOND",
            Self::RebootBootloader => "USB BOOTLOADER",
            Self::Back => "BACK",
        }
    }
}

/// Экраны круглого интерфейса M5Dial (240×240), полностью управляемые крутилкой и одной кнопкой.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    /// Главный экран: дуги руля/курка, профиль, АКБ INA219, нагрев, SW1..SW4.
    Dashboard,
    /// Круговое главное меню (выбор раздела вращением кольца + клик).
    MainMenu { idx: usize },
    /// Быстрый выбор пресета (вращение сразу применяет профиль на STM32).
    Profiles,
    /// Двухуровневый live-тюнинг (`editing = false` — выбор параметра, `editing = true` — изменение).
    /// Значение `param_idx == TuningParam::ALL.len()` соответствует пункту `BACK`.
    LiveTuning {
        axis: AxisId,
        param_idx: usize,
        editing: bool,
    },
    /// Монитор 3-позиционных тумблеров CD74HC4067 и питания (INA219 + V_BUS).
    AuxPower { page: u8 },
    /// Мастер калибровки FOC, обнуления центра и сохранения в W25Q64 Flash.
    Calibration { item_idx: usize },
}

/// Жесты ёмкостного тачскрина FT3267 (240×240).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TouchGesture {
    Tap { x: u16, y: u16 },
    SwipeLeft,
    SwipeRight,
    SwipeUp,
    SwipeDown,
}

/// Чистый `no_std` распознаватель жестов тачскрина (тап + 4 направления свайпа).
#[derive(Debug, Clone, Copy, Default)]
pub struct GestureRecognizer {
    active: bool,
    start_x: u16,
    start_y: u16,
    last_x: u16,
    last_y: u16,
}

impl GestureRecognizer {
    /// Минимальное смещение в пикселях для уверенного свайпа.
    pub const SWIPE_THRESHOLD_PX: i32 = 36;
    /// Максимальный дрейф пальца для распознавания короткого тапа.
    pub const TAP_MAX_DRIFT_PX: i32 = 24;

    pub const fn new() -> Self {
        Self {
            active: false,
            start_x: 0,
            start_y: 0,
            last_x: 0,
            last_y: 0,
        }
    }

    /// Подаёт очередной сэмпл с FT3267 (`Some((x, y))` при касании, `None` при отпускании).
    /// При отпускании пальца возвращает распознанный жест.
    pub fn update(&mut self, touch: Option<(u16, u16)>) -> Option<TouchGesture> {
        match touch {
            Some((x, y)) => {
                if !self.active {
                    self.active = true;
                    self.start_x = x;
                    self.start_y = y;
                }
                self.last_x = x;
                self.last_y = y;
                None
            }
            None => {
                if !self.active {
                    return None;
                }
                self.active = false;
                let dx = self.last_x as i32 - self.start_x as i32;
                let dy = self.last_y as i32 - self.start_y as i32;
                let adx = dx.abs();
                let ady = dy.abs();

                if adx >= Self::SWIPE_THRESHOLD_PX || ady >= Self::SWIPE_THRESHOLD_PX {
                    if adx >= ady {
                        Some(if dx > 0 {
                            TouchGesture::SwipeRight
                        } else {
                            TouchGesture::SwipeLeft
                        })
                    } else {
                        Some(if dy > 0 {
                            TouchGesture::SwipeDown
                        } else {
                            TouchGesture::SwipeUp
                        })
                    }
                } else if adx <= Self::TAP_MAX_DRIFT_PX && ady <= Self::TAP_MAX_DRIFT_PX {
                    Some(TouchGesture::Tap {
                        x: self.start_x,
                        y: self.start_y,
                    })
                } else {
                    None
                }
            }
        }
    }
}

/// Действия, которые UI просит выполнить у подсистем (STM32 / USB / Радио).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum UiAction {
    ApplyProfile {
        steering: AxisConfig,
        throttle: AxisConfig,
    },
    ApplyAxisConfig(AxisConfig),
    SetCenter(AxisId),
    StartFocCalibration(AxisId),
    SaveCalibrationToFlash,
    SetMotorsEnabled(bool),
    ToggleOutputMode(OutputMode),
    BleClearBonds,
    RebootToUsbBootloader,
    EmergencyStop,
}

/// Аппаратно-независимый контроллер UI M5Dial (полностью управляется энкодером и кнопкой).
pub struct DialUi {
    pub screen: Screen,
    pub mode: OutputMode,
    pub ble_state: BleLinkState,
    pub dial_mode: DialDashMode,
    /// Текущее значение виртуального канала-крутилки M5Dial (-32767..+32767) в режиме `AuxDialChannel`.
    pub dial_aux_value: i16,
    pub profiles: ProfileBank,
    pub latest_telem: TelemetryFast,
    pub battery: BatteryTelemetry,
    pub stm_connected: bool,
    pub estop_active: bool,
    /// Накопитель тиков кольца для дискретной навигации по пунктам меню (`MENU_TICKS_PER_STEP = 4`).
    menu_tick_accum: i32,
}

impl DialUi {
    /// Количество физических тиков энкодера для перехода на 1 пункт в меню/списках.
    pub const MENU_TICKS_PER_STEP: i32 = 4;

    pub fn new() -> Self {
        Self {
            screen: Screen::Dashboard,
            mode: OutputMode::UsbHid,
            ble_state: BleLinkState::Disabled,
            dial_mode: DialDashMode::QuickRangeTrim,
            dial_aux_value: 0,
            profiles: ProfileBank::new(),
            latest_telem: TelemetryFast::default(),
            battery: BatteryTelemetry::default(),
            stm_connected: false,
            estop_active: false,
            menu_tick_accum: 0,
        }
    }

    #[inline]
    fn consume_menu_steps(&mut self, delta_ticks: i32) -> i32 {
        if (self.menu_tick_accum > 0 && delta_ticks < 0)
            || (self.menu_tick_accum < 0 && delta_ticks > 0)
        {
            self.menu_tick_accum = 0;
        }
        self.menu_tick_accum += delta_ticks;
        let steps = self.menu_tick_accum / Self::MENU_TICKS_PER_STEP;
        self.menu_tick_accum %= Self::MENU_TICKS_PER_STEP;
        steps
    }

    pub fn on_telemetry(&mut self, t: TelemetryFast) {
        self.latest_telem = t;
        self.stm_connected = true;
    }

    pub fn on_stm_timeout(&mut self) {
        self.stm_connected = false;
    }

    pub fn on_battery(&mut self, b: BatteryTelemetry) {
        self.battery = b;
    }

    pub fn on_ble_state(&mut self, state: BleLinkState) {
        self.ble_state = state;
    }

    /// Вращение кольца энкодера M5Dial (`delta_detents` = ±1..):
    /// - выбор числовых значений (`Dashboard` и `LiveTuning { editing: true }`) — чувствительность **1 тик**;
    /// - навигация по меню, пресетам и страницам — шаг **4 тика** (`MENU_TICKS_PER_STEP`).
    pub fn on_encoder_turn(&mut self, delta_detents: i32) -> Option<UiAction> {
        if delta_detents == 0 {
            return None;
        }
        match self.screen {
            Screen::Dashboard => {
                self.menu_tick_accum = 0;
                match self.dial_mode {
                    DialDashMode::QuickRangeTrim => {
                        let cfg = self.profiles.adjust_param(
                            AxisId::Steering,
                            TuningParam::RangeDeg,
                            delta_detents,
                        );
                        Some(UiAction::ApplyAxisConfig(cfg))
                    }
                    DialDashMode::AuxDialChannel => {
                        // 64 щелчка на оборот -> 1024 на щелчок (полный диапазон -32767..+32767 за 1 оборот кольца)
                        let next = (self.dial_aux_value as i32 + delta_detents * 1024)
                            .clamp(-32767, 32767) as i16;
                        self.dial_aux_value = next;
                        None
                    }
                }
            }
            Screen::MainMenu { idx } => {
                let steps = self.consume_menu_steps(delta_detents);
                if steps != 0 {
                    let len = MainMenuItem::ALL.len() as i32;
                    let next = (idx as i32 + steps).rem_euclid(len) as usize;
                    self.screen = Screen::MainMenu { idx: next };
                }
                None
            }
            Screen::Profiles => {
                let steps = self.consume_menu_steps(delta_detents);
                if steps != 0 {
                    let p = self.profiles.step_profile(steps);
                    Some(UiAction::ApplyProfile {
                        steering: p.steering,
                        throttle: p.throttle,
                    })
                } else {
                    None
                }
            }
            Screen::LiveTuning {
                axis,
                param_idx,
                editing,
            } => {
                if editing {
                    self.menu_tick_accum = 0;
                    let param = TuningParam::ALL[param_idx % TuningParam::ALL.len()];
                    let cfg = self.profiles.adjust_param(axis, param, delta_detents);
                    Some(UiAction::ApplyAxisConfig(cfg))
                } else {
                    let steps = self.consume_menu_steps(delta_detents);
                    if steps != 0 {
                        // Последний пункт (TuningParam::ALL.len()) — это BACK
                        let total = (TuningParam::ALL.len() + 1) as i32;
                        let next = (param_idx as i32 + steps).rem_euclid(total) as usize;
                        self.screen = Screen::LiveTuning {
                            axis,
                            param_idx: next,
                            editing: false,
                        };
                    }
                    None
                }
            }
            Screen::AuxPower { page } => {
                let steps = self.consume_menu_steps(delta_detents);
                if steps != 0 {
                    let next = ((page as i32 + steps).rem_euclid(2)) as u8;
                    self.screen = Screen::AuxPower { page: next };
                }
                None
            }
            Screen::Calibration { item_idx } => {
                let steps = self.consume_menu_steps(delta_detents);
                if steps != 0 {
                    let len = CalibMenuItem::ALL.len() as i32;
                    let next = (item_idx as i32 + steps).rem_euclid(len) as usize;
                    self.screen = Screen::Calibration { item_idx: next };
                }
                None
            }
        }
    }

    /// Короткое нажатие кнопки под экраном (`GPIO 42` на M5Dial / `GPIO 0` на WeAct S3-B).
    pub fn on_button_click(&mut self) -> Option<UiAction> {
        self.menu_tick_accum = 0;
        if self.estop_active {
            self.estop_active = false;
            return Some(UiAction::SetMotorsEnabled(true));
        }

        match self.screen {
            Screen::Dashboard => {
                self.screen = Screen::MainMenu { idx: 0 };
                None
            }
            Screen::MainMenu { idx } => {
                match MainMenuItem::ALL[idx % MainMenuItem::ALL.len()] {
                    MainMenuItem::Profiles => self.screen = Screen::Profiles,
                    MainMenuItem::TuneSteering => {
                        self.screen = Screen::LiveTuning {
                            axis: AxisId::Steering,
                            param_idx: 0,
                            editing: false,
                        };
                    }
                    MainMenuItem::TuneThrottle => {
                        self.screen = Screen::LiveTuning {
                            axis: AxisId::Throttle,
                            param_idx: 0,
                            editing: false,
                        };
                    }
                    MainMenuItem::AuxPower => self.screen = Screen::AuxPower { page: 0 },
                    MainMenuItem::Calibration => self.screen = Screen::Calibration { item_idx: 0 },
                    MainMenuItem::ToggleDialMode => {
                        self.dial_mode = self.dial_mode.toggle();
                    }
                    MainMenuItem::BackToDash => self.screen = Screen::Dashboard,
                }
                None
            }
            Screen::Profiles => {
                self.screen = Screen::MainMenu { idx: 0 };
                None
            }
            Screen::LiveTuning {
                axis,
                param_idx,
                editing,
            } => {
                if param_idx >= TuningParam::ALL.len() {
                    let menu_idx = if axis == AxisId::Steering { 1 } else { 2 };
                    self.screen = Screen::MainMenu { idx: menu_idx };
                } else {
                    self.screen = Screen::LiveTuning {
                        axis,
                        param_idx,
                        editing: !editing,
                    };
                }
                None
            }
            Screen::AuxPower { .. } => {
                self.screen = Screen::MainMenu { idx: 3 };
                None
            }
            Screen::Calibration { item_idx } => {
                match CalibMenuItem::ALL[item_idx % CalibMenuItem::ALL.len()] {
                    CalibMenuItem::CalibSteering => {
                        Some(UiAction::StartFocCalibration(AxisId::Steering))
                    }
                    CalibMenuItem::CalibThrottle => {
                        Some(UiAction::StartFocCalibration(AxisId::Throttle))
                    }
                    CalibMenuItem::ZeroSteering => Some(UiAction::SetCenter(AxisId::Steering)),
                    CalibMenuItem::ZeroThrottle => Some(UiAction::SetCenter(AxisId::Throttle)),
                    CalibMenuItem::SaveToFlash => Some(UiAction::SaveCalibrationToFlash),
                    CalibMenuItem::ToggleMotors => {
                        let currently_on = self
                            .latest_telem
                            .status
                            .contains(StatusFlags::MOTORS_ENABLED);
                        Some(UiAction::SetMotorsEnabled(!currently_on))
                    }
                    CalibMenuItem::BleClearBonds => Some(UiAction::BleClearBonds),
                    CalibMenuItem::RebootBootloader => Some(UiAction::RebootToUsbBootloader),
                    CalibMenuItem::Back => {
                        self.screen = Screen::MainMenu { idx: 4 };
                        None
                    }
                }
            }
        }
    }

    /// Длинное нажатие кнопки (>700 мс):
    /// - на `Dashboard`: переключение режима вывода `USB` → `RC` → `HYB`;
    /// - на любом другом экране: мгновенный возврат на `Dashboard`.
    pub fn on_button_long_press(&mut self) -> Option<UiAction> {
        self.menu_tick_accum = 0;
        if self.screen == Screen::Dashboard {
            self.mode = self.mode.next();
            Some(UiAction::ToggleOutputMode(self.mode))
        } else {
            self.screen = Screen::Dashboard;
            None
        }
    }

    /// Двойной клик с любого экрана: мгновенный Emergency Stop моторов и возврат на дашборд.
    pub fn on_button_double_click(&mut self) -> Option<UiAction> {
        self.menu_tick_accum = 0;
        self.estop_active = true;
        self.screen = Screen::Dashboard;
        Some(UiAction::EmergencyStop)
    }

    /// Универсальный переход «Назад» по иерархии экранов (по свайпу слева-направо).
    pub fn navigate_back(&mut self) {
        match self.screen {
            Screen::Dashboard => {}
            Screen::MainMenu { .. } => {
                self.screen = Screen::Dashboard;
            }
            Screen::Profiles => {
                self.screen = Screen::MainMenu { idx: 0 };
            }
            Screen::LiveTuning {
                axis,
                param_idx,
                editing: true,
            } => {
                self.screen = Screen::LiveTuning {
                    axis,
                    param_idx,
                    editing: false,
                };
            }
            Screen::LiveTuning {
                axis,
                editing: false,
                ..
            } => {
                let menu_idx = if axis == AxisId::Steering { 1 } else { 2 };
                self.screen = Screen::MainMenu { idx: menu_idx };
            }
            Screen::AuxPower { .. } => {
                self.screen = Screen::MainMenu { idx: 3 };
            }
            Screen::Calibration { .. } => {
                self.screen = Screen::MainMenu { idx: 4 };
            }
        }
    }

    /// Обработка жестов тачскрина FT3267 (смахивания влево/вправо/вверх/вниз и тап по зонам).
    pub fn on_touch(&mut self, gesture: TouchGesture) -> Option<UiAction> {
        self.menu_tick_accum = 0;
        match gesture {
            TouchGesture::SwipeLeft => {
                self.cycle_screen(1);
                None
            }
            TouchGesture::SwipeRight => {
                // Жест слева-направо работает как универсальный выход «Назад» во всех режимах
                self.navigate_back();
                None
            }
            TouchGesture::SwipeUp => {
                match self.screen {
                    Screen::Dashboard => self.screen = Screen::MainMenu { idx: 0 },
                    Screen::MainMenu { .. } => self.screen = Screen::Dashboard,
                    Screen::LiveTuning {
                        axis,
                        param_idx,
                        editing: true,
                    } => {
                        self.screen = Screen::LiveTuning {
                            axis,
                            param_idx,
                            editing: false,
                        };
                    }
                    _ => self.screen = Screen::MainMenu { idx: 0 },
                }
                None
            }
            TouchGesture::SwipeDown => {
                if self.screen == Screen::Dashboard {
                    self.mode = self.mode.next();
                    Some(UiAction::ToggleOutputMode(self.mode))
                } else {
                    self.screen = Screen::Dashboard;
                    None
                }
            }
            TouchGesture::Tap { y, .. } => {
                if self.estop_active {
                    self.estop_active = false;
                    return Some(UiAction::SetMotorsEnabled(true));
                }
                match self.screen {
                    Screen::Dashboard => {
                        if y < 75 {
                            self.screen = Screen::LiveTuning {
                                axis: AxisId::Steering,
                                param_idx: 0,
                                editing: false,
                            };
                        } else if y > 165 {
                            self.screen = Screen::LiveTuning {
                                axis: AxisId::Throttle,
                                param_idx: 0,
                                editing: false,
                            };
                        } else {
                            self.screen = Screen::MainMenu { idx: 0 };
                        }
                        None
                    }
                    Screen::LiveTuning {
                        axis,
                        param_idx,
                        editing,
                    } if y < 85 => {
                        // Тап по верхнему заголовку быстро переключает ось STEER 2805 <-> THROT 2204
                        let other = match axis {
                            AxisId::Steering => AxisId::Throttle,
                            AxisId::Throttle => AxisId::Steering,
                        };
                        self.screen = Screen::LiveTuning {
                            axis: other,
                            param_idx: param_idx.min(TuningParam::ALL.len() - 1),
                            editing,
                        };
                        None
                    }
                    _ => self.on_button_click(),
                }
            }
        }
    }

    fn cycle_screen(&mut self, dir: i32) {
        let cur: i32 = match self.screen {
            Screen::Dashboard => 0,
            Screen::Profiles => 1,
            Screen::LiveTuning {
                axis: AxisId::Steering,
                ..
            } => 2,
            Screen::LiveTuning {
                axis: AxisId::Throttle,
                ..
            } => 3,
            Screen::AuxPower { .. } => 4,
            Screen::Calibration { .. } => 5,
            Screen::MainMenu { .. } => 0,
        };
        let next = (cur + dir).rem_euclid(6);
        self.screen = match next {
            0 => Screen::Dashboard,
            1 => Screen::Profiles,
            2 => Screen::LiveTuning {
                axis: AxisId::Steering,
                param_idx: 0,
                editing: false,
            },
            3 => Screen::LiveTuning {
                axis: AxisId::Throttle,
                param_idx: 0,
                editing: false,
            },
            4 => Screen::AuxPower { page: 0 },
            _ => Screen::Calibration { item_idx: 0 },
        };
    }

    pub fn has_fault(&self) -> bool {
        self.estop_active
            || self.latest_telem.status.has_critical_fault()
            || self
                .latest_telem
                .status
                .contains(StatusFlags::THERMAL_DERATING)
    }
}

impl Default for DialUi {
    fn default() -> Self {
        Self::new()
    }
}
