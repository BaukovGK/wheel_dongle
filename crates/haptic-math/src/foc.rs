use core::f32::consts::TAU;

use crate::trig::fast_sin_cos;

const SQRT3_OVER_2: f32 = 0.866_025_4;
/// Минимальное допустимое напряжение шины, ниже которого ШИМ переводится в нейтраль.
pub const MIN_SAFE_VBUS_V: f32 = 5.0;

/// Скважности трёх фаз (0.0..=1.0) для 3-PWM драйвера MS8313.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PhaseDuty {
    pub a: f32,
    pub b: f32,
    pub c: f32,
}

impl PhaseDuty {
    pub const NEUTRAL: Self = Self {
        a: 0.5,
        b: 0.5,
        c: 0.5,
    };

    /// Преобразование скважностей в значения регистров CCR1/CCR2/CCR3 таймера STM32.
    #[inline]
    pub fn to_ccr(self, max_duty: u16) -> (u16, u16, u16) {
        let scale = max_duty as f32;
        (
            (self.a.clamp(0.0, 1.0) * scale) as u16,
            (self.b.clamp(0.0, 1.0) * scale) as u16,
            (self.c.clamp(0.0, 1.0) * scale) as u16,
        )
    }
}

/// Калибровочные параметры FOC одного мотора (хранятся во Flash STM32).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FocCalibration {
    pub pole_pairs: u8,
    pub zero_elec_rad: f32,
    /// Направление энкодера относительно электрического угла: +1 или -1.
    pub sensor_dir: i8,
}

impl Default for FocCalibration {
    fn default() -> Self {
        Self {
            pole_pairs: 7,
            zero_elec_rad: 0.0,
            sensor_dir: 1,
        }
    }
}

/// Нормализует угол в диапазон [0, 2π).
#[inline]
pub fn wrap_angle_tau(angle: f32) -> f32 {
    let mut a = angle % TAU;
    if a < 0.0 {
        a += TAU;
    }
    a
}

/// Вычисляет электрический угол ротора в [0, 2π) по механическому углу датчика.
#[inline]
pub fn electrical_angle(mech_rad: f32, calib: &FocCalibration) -> f32 {
    let dir = if calib.sensor_dir < 0 { -1.0 } else { 1.0 };
    wrap_angle_tau(dir * (calib.pole_pairs as f32) * mech_rad - calib.zero_elec_rad)
}

/// Рассчитывает скважности SVPWM (min-max zero-sequence injection) по (u_d, u_q)
/// и текущему напряжению силовой шины `v_bus` (в вольтах).
///
/// Использование SVPWM даёт +15.5% доступного фазного напряжения по сравнению с SPWM,
/// а нормировка по `v_bus` стабилизирует усилие гаптики при разряде аккумулятора.
pub fn svpwm_voltage_mode(u_d: f32, u_q: f32, elec_angle_rad: f32, v_bus: f32) -> PhaseDuty {
    if v_bus < MIN_SAFE_VBUS_V {
        return PhaseDuty::NEUTRAL;
    }

    let (s, c) = fast_sin_cos(elec_angle_rad);

    // Обратное преобразование Парка (dq -> αβ)
    let u_alpha = u_d * c - u_q * s;
    let u_beta = u_d * s + u_q * c;

    // Обратное преобразование Кларка (αβ -> abc)
    let u_a = u_alpha;
    let u_b = -0.5 * u_alpha + SQRT3_OVER_2 * u_beta;
    let u_c = -0.5 * u_alpha - SQRT3_OVER_2 * u_beta;

    // Инъекция нулевой последовательности (Space Vector Modulation)
    let u_max = u_a.max(u_b).max(u_c);
    let u_min = u_a.min(u_b).min(u_c);
    let u_offset = -0.5 * (u_max + u_min);

    let inv_vbus = 1.0 / v_bus;
    PhaseDuty {
        a: (0.5 + (u_a + u_offset) * inv_vbus).clamp(0.0, 1.0),
        b: (0.5 + (u_b + u_offset) * inv_vbus).clamp(0.0, 1.0),
        c: (0.5 + (u_c + u_offset) * inv_vbus).clamp(0.0, 1.0),
    }
}
