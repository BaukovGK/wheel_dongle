use core::f32::consts::{PI, TAU};
use libm::expf;
use wheel_protocol::{AxisConfig, ImpulseEffect, RumbleEffect};

use crate::thermal::ThermalModel;
use crate::trig::{fast_sin_cos, fast_tanh};

const DEG_TO_RAD: f32 = PI / 180.0;

/// Активное состояние внешних эффектов FFB на одной оси (от ESP-NOW телеметрии или ПК).
#[derive(Debug, Clone, Copy)]
pub struct ActiveFfb {
    /// Постоянное внешнее усилие (В).
    pub const_force_v: f32,
    /// Масштаб жёсткости пружины (1.0 = номинал, зависит от скорости машины).
    pub spring_gain_scale: f32,
    rumble_freq_hz: f32,
    rumble_amp_v: f32,
    rumble_phase_rad: f32,
    rumble_remaining_s: f32,
    rumble_continuous: bool,
    impulse_force_v: f32,
    impulse_tau_s: f32,
}

impl ActiveFfb {
    pub const fn new() -> Self {
        Self {
            const_force_v: 0.0,
            spring_gain_scale: 1.0,
            rumble_freq_hz: 0.0,
            rumble_amp_v: 0.0,
            rumble_phase_rad: 0.0,
            rumble_remaining_s: 0.0,
            rumble_continuous: false,
            impulse_force_v: 0.0,
            impulse_tau_s: 0.05,
        }
    }

    /// Применяет параметры из пришедшего FFB-кадра.
    pub fn apply_effects(
        &mut self,
        const_mv: i16,
        spring_gain_pct: u8,
        rumble: RumbleEffect,
        impulse: ImpulseEffect,
    ) {
        self.const_force_v = (const_mv as f32) * 0.001;
        self.spring_gain_scale = (spring_gain_pct as f32 * 0.01).clamp(0.0, 2.5);

        if rumble.freq_hz_x10 > 0 && rumble.amplitude_mv > 0 {
            self.rumble_freq_hz = (rumble.freq_hz_x10 as f32) * 0.1;
            self.rumble_amp_v = (rumble.amplitude_mv as f32) * 0.001;
            self.rumble_continuous = rumble.duration_ms == u16::MAX;
            self.rumble_remaining_s = (rumble.duration_ms as f32) * 0.001;
        } else {
            self.rumble_amp_v = 0.0;
            self.rumble_remaining_s = 0.0;
            self.rumble_continuous = false;
        }

        if impulse.force_mv != 0 && impulse.decay_ms > 0 {
            self.impulse_force_v += (impulse.force_mv as f32) * 0.001;
            self.impulse_tau_s = ((impulse.decay_ms as f32) * 0.001).max(0.005);
        }
    }

    /// Сбрасывает внешние эффекты (вызывается при срабатывании Watchdog связи).
    pub fn clear(&mut self) {
        self.const_force_v = 0.0;
        self.spring_gain_scale = 1.0;
        self.rumble_amp_v = 0.0;
        self.rumble_remaining_s = 0.0;
        self.rumble_continuous = false;
        self.impulse_force_v = 0.0;
    }

    /// Шаг генерации внешнего FFB-усилия (В).
    pub fn step(&mut self, dt_s: f32) -> f32 {
        let mut u = self.const_force_v;

        // Вибрация (пробуксовка / ABS / неровности)
        if self.rumble_amp_v > 0.0 && (self.rumble_continuous || self.rumble_remaining_s > 0.0) {
            self.rumble_phase_rad = (self.rumble_phase_rad + TAU * self.rumble_freq_hz * dt_s) % TAU;
            let (s, _) = fast_sin_cos(self.rumble_phase_rad);
            u += self.rumble_amp_v * s;
            if !self.rumble_continuous {
                self.rumble_remaining_s = (self.rumble_remaining_s - dt_s).max(0.0);
                if self.rumble_remaining_s == 0.0 {
                    self.rumble_amp_v = 0.0;
                }
            }
        }

        // Затухающий ударный импульс
        if self.impulse_force_v.abs() > 1e-3 {
            u += self.impulse_force_v;
            self.impulse_force_v *= expf(-dt_s / self.impulse_tau_s);
        } else {
            self.impulse_force_v = 0.0;
        }

        u
    }
}

impl Default for ActiveFfb {
    fn default() -> Self {
        Self::new()
    }
}

/// Результат одного шага расчёта гаптического движка оси.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HapticOutput {
    /// Итоговое квадратурное напряжение u_q (В) после лимитера и тепловой защиты.
    pub u_q_volts: f32,
    /// Запрошенное напряжение до ограничения (для диагностики).
    pub u_q_unclamped_volts: f32,
    /// Нормализованное значение логической оси (-1.0..+1.0).
    pub norm_axis: f32,
    /// Нормализованное значение для протокола и USB HID (-32767..+32767).
    pub norm_i16: i16,
    /// Расчётная тепловая нагрузка (0..100%).
    pub thermal_pct: u8,
    /// Активен ли тепловой лимитер.
    pub thermal_derating: bool,
}

/// Многослойный физический движок гаптики для одной оси (руля или курка).
#[derive(Debug, Clone, Copy)]
pub struct HapticEngine {
    pub config: AxisConfig,
    pub ffb: ActiveFfb,
    pub thermal: ThermalModel,
}

impl HapticEngine {
    pub const fn new(config: AxisConfig) -> Self {
        Self {
            config,
            ffb: ActiveFfb::new(),
            thermal: ThermalModel::default_gimbal(),
        }
    }

    pub const fn new_with_thermal(config: AxisConfig, thermal: ThermalModel) -> Self {
        Self {
            config,
            ffb: ActiveFfb::new(),
            thermal,
        }
    }

    /// Выполняет один шаг симуляции гаптики и выходного маппинга оси.
    pub fn update(&mut self, theta_rad: f32, omega_rad_s: f32, dt_s: f32) -> HapticOutput {
        let hp = &self.config.haptic;

        // 1. Возвратная пружина (с мёртвой зоной и асимметрией для газа/тормоза)
        let dz_rad = hp.spring.deadzone_deg.max(0.0) * DEG_TO_RAD;
        let u_spring = if theta_rad > dz_rad {
            let e = theta_rad - dz_rad;
            -(hp.spring.pos_k1 * e + hp.spring.pos_k2 * e * e) * self.ffb.spring_gain_scale
        } else if theta_rad < -dz_rad {
            let e = (-theta_rad) - dz_rad;
            (hp.spring.neg_k1 * e + hp.spring.neg_k2 * e * e) * self.ffb.spring_gain_scale
        } else {
            0.0
        };

        // 2. Виртуальные упоры (жёсткая стена + одностороннее демпфирование входа)
        let min_rad = hp.endstop.min_deg * DEG_TO_RAD;
        let max_rad = hp.endstop.max_deg * DEG_TO_RAD;
        let u_endstop = if theta_rad > max_rad {
            let pen = theta_rad - max_rad;
            let inward_vel = omega_rad_s.max(0.0);
            -(hp.endstop.wall_stiffness * pen + hp.endstop.wall_damping * inward_vel)
        } else if theta_rad < min_rad {
            let pen = min_rad - theta_rad;
            let inward_vel = (-omega_rad_s).max(0.0);
            hp.endstop.wall_stiffness * pen + hp.endstop.wall_damping * inward_vel
        } else {
            0.0
        };

        // 3. Вязкое демпфирование и сглаженное сухое трение
        let u_damper = -hp.friction.viscous_damping * omega_rad_s;
        let smooth_v = hp.friction.smooth_vel_rad_s.max(0.05);
        let u_friction = -hp.friction.coulomb_friction * fast_tanh(omega_rad_s / smooth_v);

        // 4. Периодические детенты и локальный барьер (кикдаун / нейтральный щелчок)
        let mut u_detent = 0.0;
        if hp.detent.detents_enabled && hp.detent.step_deg > 0.5 && hp.detent.amplitude_v != 0.0 {
            let step_rad = hp.detent.step_deg * DEG_TO_RAD;
            let (s, _) = fast_sin_cos(TAU * theta_rad / step_rad);
            u_detent -= hp.detent.amplitude_v * s;
        }
        if hp.detent.notch_enabled && hp.detent.notch_width_deg > 0.2 && hp.detent.notch_amplitude_v != 0.0 {
            // Производная гауссианы: формирует ощутимый «порог/щелчок» при проходе через notch_deg.
            let notch_rad = hp.detent.notch_deg * DEG_TO_RAD;
            let sigma = (hp.detent.notch_width_deg * DEG_TO_RAD).max(0.005);
            let x = (theta_rad - notch_rad) / sigma;
            // Нормировка (sqrt(e) ≈ 1.6487213), чтобы пик барьера точно равнялся notch_amplitude_v.
            let bell_deriv = 1.648_721_3 * x * expf(-0.5 * x * x);
            u_detent += hp.detent.notch_amplitude_v * bell_deriv;
        }

        // 5. Динамический внешний FFB
        let u_ffb = self.ffb.step(dt_s);

        // 6. Суперпозиция + ограничение по напряжению и тепловой защите
        let u_raw = u_spring + u_endstop + u_damper + u_friction + u_detent + u_ffb;
        let effective_limit = (hp.voltage_limit_v.max(0.0)) * self.thermal.derating_scale();
        let u_clamped = u_raw.clamp(-effective_limit, effective_limit);

        self.thermal.update(u_clamped, dt_s);

        let norm_axis = map_axis_output(theta_rad, &self.config);
        let norm_i16 = (norm_axis * 32767.0).clamp(-32767.0, 32767.0) as i16;

        HapticOutput {
            u_q_volts: u_clamped,
            u_q_unclamped_volts: u_raw,
            norm_axis,
            norm_i16,
            thermal_pct: self.thermal.load_pct(),
            thermal_derating: self.thermal.is_derating(),
        }
    }
}

/// Отображает механический угол оси в нормализованный сигнал [-1.0, +1.0]
/// с учётом асимметричных границ [min_deg, max_deg], мёртвой зоны, экспоненты, Dual-Rate и инверсии.
pub fn map_axis_output(theta_rad: f32, config: &AxisConfig) -> f32 {
    let min_rad = config.haptic.endstop.min_deg * DEG_TO_RAD;
    let max_rad = config.haptic.endstop.max_deg * DEG_TO_RAD;

    let raw_norm = if theta_rad >= 0.0 {
        if max_rad > 1e-4 {
            (theta_rad / max_rad).clamp(0.0, 1.0)
        } else {
            0.0
        }
    } else if min_rad < -1e-4 {
        -(theta_rad / min_rad).clamp(0.0, 1.0)
    } else {
        0.0
    };

    let dz = config.mapping.output_deadzone.clamp(0.0, 0.4);
    let abs_v = raw_norm.abs();
    let dz_applied = if abs_v <= dz {
        0.0
    } else {
        let scaled = (abs_v - dz) / (1.0 - dz);
        if raw_norm < 0.0 { -scaled } else { scaled }
    };

    // Кубическая экспонента: y = (1 - expo) * x + expo * x³
    let expo = config.mapping.expo.clamp(-0.95, 0.95);
    let curved = (1.0 - expo) * dz_applied + expo * dz_applied * dz_applied * dz_applied;

    let rate = config.mapping.dual_rate.clamp(0.05, 1.0);
    let mut out = (curved * rate).clamp(-1.0, 1.0);
    if config.mapping.invert {
        out = -out;
    }
    out
}
