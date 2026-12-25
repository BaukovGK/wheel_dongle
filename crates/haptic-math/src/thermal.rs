/// Программная тепловая модель обмоток BLDC / драйвера MS8313 при удержании момента (stall).
///
/// Интегрирует величину, пропорциональную рассеиваемой мощности (u_q²), и плавно ограничивает
/// доступный момент при приближении к тепловому порогу, предотвращая перегрев.
#[derive(Debug, Clone, Copy)]
pub struct ThermalModel {
    /// Оценочный перегрев над температурой среды (условные °C).
    temp_rise_c: f32,
    /// Порог начала плавного снижения момента (°C перегрева).
    warn_rise_c: f32,
    /// Максимальный расчётный перегрев (°C), при котором момент снижается до `min_scale`.
    max_rise_c: f32,
    /// Коэффициент нагрева (°C / (В²·с)).
    heat_coeff: f32,
    /// Коэффициент охлаждения (1/с = 1 / τ_cool).
    cool_coeff: f32,
    /// Минимальная доля сохраняемого момента при максимальном нагреве.
    min_scale: f32,
}

impl ThermalModel {
    /// Настройки тепловой модели для гимбального мотора 2805 140KV (R ≈ 10..12 Ом, руль).
    pub const fn gimbal_2805_140kv() -> Self {
        Self {
            temp_rise_c: 0.0,
            warn_rise_c: 35.0,
            max_rise_c: 55.0,
            heat_coeff: 0.09,
            cool_coeff: 0.032,
            min_scale: 0.50,
        }
    }

    /// Настройки тепловой модели для гимбального мотора 2204 260KV (R ≈ 5.6..8 Ом, курок).
    /// Меньшая масса и более низкое фазное сопротивление -> быстрее нагревается в упоре.
    pub const fn gimbal_2204_260kv() -> Self {
        Self {
            temp_rise_c: 0.0,
            warn_rise_c: 30.0,
            max_rise_c: 50.0,
            heat_coeff: 0.20,
            cool_coeff: 0.035,
            min_scale: 0.40,
        }
    }

    /// Консервативные настройки по умолчанию для гимбальных моторов.
    pub const fn default_gimbal() -> Self {
        Self::gimbal_2805_140kv()
    }

    pub const fn with_params(
        warn_rise_c: f32,
        max_rise_c: f32,
        heat_coeff: f32,
        cool_coeff: f32,
        min_scale: f32,
    ) -> Self {
        Self {
            temp_rise_c: 0.0,
            warn_rise_c,
            max_rise_c,
            heat_coeff,
            cool_coeff,
            min_scale,
        }
    }

    pub fn update(&mut self, applied_uq_v: f32, dt_s: f32) {
        if dt_s <= 0.0 {
            return;
        }
        let heat = self.heat_coeff * applied_uq_v * applied_uq_v;
        let cool = self.cool_coeff * self.temp_rise_c;
        self.temp_rise_c = (self.temp_rise_c + (heat - cool) * dt_s).max(0.0);
    }

    /// Возвращает коэффициент ограничения момента в диапазоне [min_scale, 1.0].
    #[inline]
    pub fn derating_scale(&self) -> f32 {
        if self.temp_rise_c <= self.warn_rise_c {
            return 1.0;
        }
        if self.temp_rise_c >= self.max_rise_c {
            return self.min_scale;
        }
        let t = (self.temp_rise_c - self.warn_rise_c) / (self.max_rise_c - self.warn_rise_c);
        1.0 - t * (1.0 - self.min_scale)
    }

    /// Процент тепловой нагрузки (0..=100%) для отображения на экране M5Dial.
    #[inline]
    pub fn load_pct(&self) -> u8 {
        let ratio = (self.temp_rise_c / self.max_rise_c).clamp(0.0, 1.0);
        (ratio * 100.0) as u8
    }

    #[inline]
    pub fn is_derating(&self) -> bool {
        self.temp_rise_c > self.warn_rise_c
    }

    #[inline]
    pub fn temp_rise_c(&self) -> f32 {
        self.temp_rise_c
    }
}

impl Default for ThermalModel {
    fn default() -> Self {
        Self::default_gimbal()
    }
}
