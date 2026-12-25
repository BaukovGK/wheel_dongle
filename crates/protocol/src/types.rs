use serde::{Deserialize, Serialize};

use crate::config::{
    BATTERY_CELL_CRITICAL_MV, BATTERY_CELL_EMPTY_MV, BATTERY_CELL_FULL_MV,
    BATTERY_CELL_LOW_WARN_MV,
};

/// Идентификатор тактильной оси аппаратуры.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum AxisId {
    Steering = 0,
    Throttle = 1,
}

impl AxisId {
    #[inline]
    pub const fn index(self) -> usize {
        self as usize
    }
}

/// Настройки виртуальных упоров (границ хода оси).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EndStopConfig {
    /// Минимальный угол оси относительно центра (градусы, <= 0).
    pub min_deg: f32,
    /// Максимальный угол оси относительно центра (градусы, >= 0).
    pub max_deg: f32,
    /// Жёсткость виртуальной стены (В/рад).
    pub wall_stiffness: f32,
    /// Демпфирование входа в стену (В·с/рад) для подавления отскока.
    pub wall_damping: f32,
}

/// Настройки возвратной пружины (поддерживает асимметрию для курка газ/тормоз).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SpringConfig {
    /// Линейная жёсткость в положительной зоне (В/рад).
    pub pos_k1: f32,
    /// Прогрессивная (квадратичная) жёсткость в положительной зоне (В/рад²).
    pub pos_k2: f32,
    /// Линейная жёсткость в отрицательной зоне (В/рад).
    pub neg_k1: f32,
    /// Прогрессивная жёсткость в отрицательной зоне (В/рад²).
    pub neg_k2: f32,
    /// Гаптическая мёртвая зона вокруг центра (градусы).
    pub deadzone_deg: f32,
}

/// Настройки демпфирования и сухого трения (ощущение «веса» механизма).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FrictionConfig {
    /// Вязкое демпфирование b (В·с/рад).
    pub viscous_damping: f32,
    /// Сухое кулоновское трение (В).
    pub coulomb_friction: f32,
    /// Порог сглаживания tanh около нуля (рад/с), исключающий дребезг в покое.
    pub smooth_vel_rad_s: f32,
}

/// Настройки периодических детентов (щелчков) и локального барьера (кикдаун / нулевая метка).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DetentConfig {
    /// Включить периодические щелчки.
    pub detents_enabled: bool,
    /// Шаг периодических щелчков (градусы, > 0).
    pub step_deg: f32,
    /// Амплитуда периодических щелчков (В).
    pub amplitude_v: f32,
    /// Включить локальный барьер (например, кикдаун на 85% газа или щелчок нейтрали).
    pub notch_enabled: bool,
    /// Положение локального барьера (градусы).
    pub notch_deg: f32,
    /// Ширина локального барьера (градусы, > 0).
    pub notch_width_deg: f32,
    /// Амплитуда барьера (В; >0 — ступенька сопротивления, <0 — лунка фиксации).
    pub notch_amplitude_v: f32,
}

/// Настройки преобразования угла в нормализованный выходной сигнал [-1.0, +1.0].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MappingConfig {
    /// Выходная мёртвая зона (доля от полного хода, 0.0..0.25).
    pub output_deadzone: f32,
    /// Кубическая экспонента (-0.9..+0.9; >0 — мягче у центра, <0 — острее у центра).
    pub expo: f32,
    /// Ограничитель расхода / Dual-Rate (0.1..1.0).
    pub dual_rate: f32,
    /// Инверсия выходного направления.
    pub invert: bool,
}

/// Полный набор физических параметров гаптики для одной оси.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HapticProfile {
    pub endstop: EndStopConfig,
    pub spring: SpringConfig,
    pub friction: FrictionConfig,
    pub detent: DetentConfig,
    /// Максимально допустимое квадратурное напряжение u_q (В) для защиты мотора и MS8313.
    pub voltage_limit_v: f32,
}

/// Полная конфигурация оси (гаптика + выходная кривая).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AxisConfig {
    pub axis: AxisId,
    pub haptic: HapticProfile,
    pub mapping: MappingConfig,
}

/// Читаемый fluent-билдер для сборки профиля оси как конструктора.
///
/// Пример:
/// ```ignore
/// let steering = AxisConfig::builder(AxisId::Steering)
///     .range_symmetric_deg(90.0)
///     .endstop(18.0, 0.45)
///     .spring_symmetric(1.4, 0.35, 1.0)
///     .friction(0.06, 0.12)
///     .voltage_limit(6.0)
///     .expo(0.25)
///     .build();
/// ```
#[derive(Debug, Clone, Copy)]
pub struct AxisConfigBuilder {
    cfg: AxisConfig,
}

impl AxisConfigBuilder {
    pub const fn new(axis: AxisId) -> Self {
        Self {
            cfg: AxisConfig {
                axis,
                haptic: HapticProfile {
                    endstop: EndStopConfig {
                        min_deg: -90.0,
                        max_deg: 90.0,
                        wall_stiffness: 18.0,
                        wall_damping: 0.45,
                    },
                    spring: SpringConfig {
                        pos_k1: 1.0,
                        pos_k2: 0.0,
                        neg_k1: 1.0,
                        neg_k2: 0.0,
                        deadzone_deg: 1.0,
                    },
                    friction: FrictionConfig {
                        viscous_damping: 0.05,
                        coulomb_friction: 0.10,
                        smooth_vel_rad_s: 0.4,
                    },
                    detent: DetentConfig {
                        detents_enabled: false,
                        step_deg: 15.0,
                        amplitude_v: 0.0,
                        notch_enabled: false,
                        notch_deg: 0.0,
                        notch_width_deg: 4.0,
                        notch_amplitude_v: 0.0,
                    },
                    voltage_limit_v: 4.0,
                },
                mapping: MappingConfig {
                    output_deadzone: 0.015,
                    expo: 0.0,
                    dual_rate: 1.0,
                    invert: false,
                },
            },
        }
    }

    pub const fn range_symmetric_deg(mut self, half_deg: f32) -> Self {
        self.cfg.haptic.endstop.min_deg = -half_deg;
        self.cfg.haptic.endstop.max_deg = half_deg;
        self
    }

    pub const fn range_deg(mut self, min_deg: f32, max_deg: f32) -> Self {
        self.cfg.haptic.endstop.min_deg = min_deg;
        self.cfg.haptic.endstop.max_deg = max_deg;
        self
    }

    pub const fn endstop(mut self, wall_stiffness: f32, wall_damping: f32) -> Self {
        self.cfg.haptic.endstop.wall_stiffness = wall_stiffness;
        self.cfg.haptic.endstop.wall_damping = wall_damping;
        self
    }

    pub const fn spring_symmetric(mut self, k1: f32, k2: f32, deadzone_deg: f32) -> Self {
        self.cfg.haptic.spring = SpringConfig {
            pos_k1: k1,
            pos_k2: k2,
            neg_k1: k1,
            neg_k2: k2,
            deadzone_deg,
        };
        self
    }

    pub const fn spring_asymmetric(
        mut self,
        pos_k1: f32,
        pos_k2: f32,
        neg_k1: f32,
        neg_k2: f32,
        deadzone_deg: f32,
    ) -> Self {
        self.cfg.haptic.spring = SpringConfig {
            pos_k1,
            pos_k2,
            neg_k1,
            neg_k2,
            deadzone_deg,
        };
        self
    }

    pub const fn friction(mut self, viscous_damping: f32, coulomb_friction: f32) -> Self {
        self.cfg.haptic.friction.viscous_damping = viscous_damping;
        self.cfg.haptic.friction.coulomb_friction = coulomb_friction;
        self
    }

    pub const fn smooth_friction_vel(mut self, smooth_vel_rad_s: f32) -> Self {
        self.cfg.haptic.friction.smooth_vel_rad_s = smooth_vel_rad_s;
        self
    }

    pub const fn detents(mut self, step_deg: f32, amplitude_v: f32) -> Self {
        self.cfg.haptic.detent.detents_enabled = true;
        self.cfg.haptic.detent.step_deg = step_deg;
        self.cfg.haptic.detent.amplitude_v = amplitude_v;
        self
    }

    pub const fn kickdown_notch(mut self, notch_deg: f32, width_deg: f32, amplitude_v: f32) -> Self {
        self.cfg.haptic.detent.notch_enabled = true;
        self.cfg.haptic.detent.notch_deg = notch_deg;
        self.cfg.haptic.detent.notch_width_deg = width_deg;
        self.cfg.haptic.detent.notch_amplitude_v = amplitude_v;
        self
    }

    pub const fn voltage_limit(mut self, volts: f32) -> Self {
        self.cfg.haptic.voltage_limit_v = volts;
        self
    }

    pub const fn output_deadzone(mut self, dz: f32) -> Self {
        self.cfg.mapping.output_deadzone = dz;
        self
    }

    pub const fn expo(mut self, expo: f32) -> Self {
        self.cfg.mapping.expo = expo;
        self
    }

    pub const fn dual_rate(mut self, rate: f32) -> Self {
        self.cfg.mapping.dual_rate = rate;
        self
    }

    pub const fn invert(mut self, invert: bool) -> Self {
        self.cfg.mapping.invert = invert;
        self
    }

    pub const fn build(self) -> AxisConfig {
        self.cfg
    }
}

impl AxisConfig {
    /// Открывает fluent-билдер для создания профиля оси.
    pub const fn builder(axis: AxisId) -> AxisConfigBuilder {
        AxisConfigBuilder::new(axis)
    }

    /// Базовый пресет рулевого колеса (2805 140KV, пистолетный RC-пульт, ±90°).
    pub const fn default_steering() -> Self {
        Self::builder(AxisId::Steering)
            .range_symmetric_deg(90.0)
            .endstop(18.0, 0.45)
            .spring_symmetric(1.4, 0.35, 1.0)
            .friction(0.06, 0.12)
            .smooth_friction_vel(0.4)
            .voltage_limit(6.0)
            .output_deadzone(0.015)
            .expo(0.25)
            .build()
    }

    /// Пресет руля для автосимуляторов на ПК (2805 140KV, ±270°, мягкий центр).
    pub const fn sim_steering_540() -> Self {
        Self::builder(AxisId::Steering)
            .range_symmetric_deg(270.0)
            .endstop(20.0, 0.55)
            .spring_symmetric(0.45, 0.08, 0.5)
            .friction(0.10, 0.18)
            .smooth_friction_vel(0.3)
            .voltage_limit(6.0)
            .output_deadzone(0.005)
            .expo(0.0)
            .build()
    }

    /// Базовый пресет курка газа/тормоза (2204 260KV): мягкий газ (+45°), тугой тормоз (-22°),
    /// ступенька кикдауна на 38°.
    pub const fn default_throttle() -> Self {
        Self::builder(AxisId::Throttle)
            .range_deg(-22.0, 45.0)
            .endstop(22.0, 0.50)
            .spring_asymmetric(1.8, 0.4, 3.4, 2.2, 1.5)
            .friction(0.04, 0.08)
            .smooth_friction_vel(0.5)
            .kickdown_notch(38.0, 3.5, 0.55)
            .voltage_limit(3.8)
            .output_deadzone(0.02)
            .expo(0.15)
            .build()
    }
}

/// Периодический виброэффект (пробуксовка, ABS, гравий).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RumbleEffect {
    /// Частота в десятых долях Гц (например, 250 = 25.0 Гц). 0 — выключено.
    pub freq_hz_x10: u16,
    /// Амплитуда в мВ (эквивалент u_q).
    pub amplitude_mv: u16,
    /// Длительность (мс). 0xFFFF — непрерывный до обновления кадра.
    pub duration_ms: u16,
}

/// Одиночный затухающий ударный импульс (наезд на кочку / столкновение).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ImpulseEffect {
    /// Начальная амплитуда со знаком (мВ). 0 — нет импульса.
    pub force_mv: i16,
    /// Постоянная затухания (мс).
    pub decay_ms: u16,
}

/// Кадр динамической обратной связи (50–100 Гц, одновременно служит keepalive).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct FfbFrame {
    pub seq: u16,
    /// Постоянное внешнее усилие на руле (мВ u_q).
    pub steer_const_mv: i16,
    /// Постоянное внешнее усилие на курке (мВ u_q).
    pub throttle_const_mv: i16,
    /// Динамическое масштабирование жёсткости руля от скорости (100 = 1.0x, 0..250).
    pub steer_gain_pct: u8,
    /// Виброэффекты для [Steering, Throttle].
    pub rumble: [RumbleEffect; 2],
    /// Ударные импульсы для [Steering, Throttle].
    pub impulse: [ImpulseEffect; 2],
}

impl Default for FfbFrame {
    fn default() -> Self {
        Self {
            seq: 0,
            steer_const_mv: 0,
            throttle_const_mv: 0,
            steer_gain_pct: 100,
            rumble: [RumbleEffect::default(); 2],
            impulse: [ImpulseEffect::default(); 2],
        }
    }
}

/// Команды управления STM32 от M5Dial.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SystemCommand {
    EnableMotors(bool),
    StartFocCalibration(AxisId),
    SetMechanicalCenter(AxisId),
    SaveCalibrationToFlash,
    EmergencyStop,
    Ping(u32),
}

/// Пакеты, отправляемые от M5Dial (ESP32-S3) к STM32F411.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum HostToStm {
    Ffb(FfbFrame),
    SetAxisConfig(AxisConfig),
    Command { seq: u16, cmd: SystemCommand },
}

/// Битовые флаги состояния STM32F411.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct StatusFlags(pub u16);

impl StatusFlags {
    pub const MOTORS_ENABLED: u16 = 1 << 0;
    pub const STEER_CALIBRATED: u16 = 1 << 1;
    pub const THROTTLE_CALIBRATED: u16 = 1 << 2;
    pub const STEER_DRIVER_FAULT: u16 = 1 << 3;
    pub const THROTTLE_DRIVER_FAULT: u16 = 1 << 4;
    pub const THERMAL_DERATING: u16 = 1 << 5;
    pub const WATCHDOG_TRIPPED: u16 = 1 << 6;
    pub const VBUS_UNDERVOLTAGE: u16 = 1 << 7;
    pub const VBUS_OVERVOLTAGE: u16 = 1 << 8;
    pub const ENCODER_ERROR: u16 = 1 << 9;

    #[inline]
    pub const fn contains(self, flag: u16) -> bool {
        (self.0 & flag) != 0
    }

    #[inline]
    pub fn set(&mut self, flag: u16, on: bool) {
        if on {
            self.0 |= flag;
        } else {
            self.0 &= !flag;
        }
    }

    #[inline]
    pub const fn has_critical_fault(self) -> bool {
        (self.0
            & (Self::STEER_DRIVER_FAULT
                | Self::THROTTLE_DRIVER_FAULT
                | Self::VBUS_OVERVOLTAGE
                | Self::ENCODER_ERROR))
            != 0
    }
}

/// Конфигурация батарейной сборки для расчёта уровня заряда (%).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum BatteryPack {
    LiIon1S = 1,
    LiIon2S = 2,
    LiIon3S = 3,
}

impl BatteryPack {
    #[inline]
    pub const fn cells(self) -> u16 {
        self as u16
    }

    /// Оценивает процент заряда (0..=100%) по напряжению батареи `vbat_mv` с учётом
    /// нелинейной кривой разряда Li-Ion (3.0 В = 0%, 3.65 В = 40%, 3.85 В = 70%, 4.18 В = 100%).
    pub const fn estimate_soc_pct(self, vbat_mv: u16) -> u8 {
        let cell_mv = vbat_mv / self.cells();
        if cell_mv <= BATTERY_CELL_EMPTY_MV {
            return 0;
        }
        if cell_mv >= BATTERY_CELL_FULL_MV {
            return 100;
        }
        // Кусочно-линейная аппроксимация типовой кривой разряда Li-Ion 18650 под умеренной нагрузкой
        if cell_mv < 3500 {
            // 3.00..3.50 В -> 0..15%
            (((cell_mv - BATTERY_CELL_EMPTY_MV) as u32 * 15) / 500) as u8
        } else if cell_mv < 3700 {
            // 3.50..3.70 В -> 15..45%
            (15 + ((cell_mv - 3500) as u32 * 30) / 200) as u8
        } else if cell_mv < 3950 {
            // 3.70..3.95 В -> 45..80%
            (45 + ((cell_mv - 3700) as u32 * 35) / 250) as u8
        } else {
            // 3.95..4.18 В -> 80..100%
            (80 + ((cell_mv - 3950) as u32 * 20) / (BATTERY_CELL_FULL_MV - 3950) as u32) as u8
        }
    }

    /// Порог предупреждения о низком заряде (3.35 В на банку).
    #[inline]
    pub const fn low_warn_mv(self) -> u16 {
        BATTERY_CELL_LOW_WARN_MV * self.cells()
    }

    /// Критический порог разряда (3.10 В на банку).
    #[inline]
    pub const fn critical_mv(self) -> u16 {
        BATTERY_CELL_CRITICAL_MV * self.cells()
    }
}

/// Телеметрия аккумулятора от датчика INA219 (на входе до Boost/Buck).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct BatteryTelemetry {
    /// Напряжение батареи (мВ).
    pub voltage_mv: u16,
    /// Ток разряда (мА, >0 — потребление, <0 — заряд).
    pub current_ma: i16,
    /// Потребляемая мощность (мВт).
    pub power_mw: u16,
    /// Оценка остатка заряда (0..100%).
    pub soc_pct: u8,
    /// Флаг обнаружения датчика INA219 на шине I2C.
    pub sensor_ok: bool,
}

/// Быстрая телеметрия от STM32F411 к M5Dial (250–500 Гц).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct TelemetryFast {
    pub seq: u16,
    /// Нормализованный руль (-32767..+32767).
    pub steer_norm: i16,
    /// Нормализованный газ/тормоз (-32767..+32767).
    pub throttle_norm: i16,
    /// Механический угол руля (десятые доли градуса).
    pub steer_deg_x10: i16,
    /// Механический угол курка (десятые доли градуса).
    pub throttle_deg_x10: i16,
    /// Битовая маска до 16 дискретных кнопок / 2-позиционных тумблеров (включая CD74HC4067).
    pub buttons_mask: u16,
    /// 8 дополнительных каналов от CD74HC4067 (3-позиционные тумблеры: -32767/0/+32767,
    /// 2-позиционные: ±32767, или аналоговые крутилки/триммеры).
    pub aux: [i16; 8],
    /// Напряжение силовой шины моторов V_BUS после повышающего DC-DC (мВ).
    pub v_bus_mv: u16,
    /// Расчётная тепловая нагрузка [Steering, Throttle] (0..100%).
    pub thermal_pct: [u8; 2],
    /// Флаги состояния и аварий.
    pub status: StatusFlags,
}

/// Статус процедуры калибровки FOC.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum CalibState {
    Idle,
    Aligning,
    Sweeping,
    Done {
        pole_pairs: u8,
        zero_elec_rad: f32,
        sensor_dir: i8,
    },
    Failed(u8),
}

/// Пакеты, отправляемые от STM32F411 к M5Dial (ESP32-S3).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum StmToHost {
    Telemetry(TelemetryFast),
    CalibStatus { axis: AxisId, state: CalibState },
    Ack { seq: u16, ok: bool, code: u8 },
    Pong(u32),
}

/// Управляющий пакет ESP-NOW от аппаратуры к колёсному транспорту (Этап 5).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RadioControlPacket {
    pub seq: u16,
    pub steer: i16,
    pub throttle: i16,
    pub aux: [i16; 4],
    pub buttons: u16,
    pub profile_id: u8,
}

/// Обратный пакет телеметрии ESP-NOW от транспорта к аппаратуре для генерации FFB.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RadioTelemetryPacket {
    pub seq: u16,
    /// Скорость машины (см/с).
    pub speed_cm_s: i16,
    /// Напряжение батареи машины (мВ).
    pub vehicle_vbat_mv: u16,
    /// Ток привода машины (мА).
    pub motor_current_ma: i16,
    /// Процент пробуксовки ведущих колёс (0..100).
    pub wheel_slip_pct: u8,
    /// Нагрузка на рулевой сервопривод / рейку (-1000..+1000).
    pub steering_load: i16,
    /// Ударный импульс по IMU машины (мГ).
    pub impact_mg: u16,
}
