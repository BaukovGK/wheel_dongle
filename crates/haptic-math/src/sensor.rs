use core::f32::consts::{PI, TAU};

/// Разрешение энкодера AS5600 (12 бит = 4096 отсчётов на оборот).
pub const AS5600_COUNTS_PER_REV: i32 = 4096;
const HALF_REV: i32 = AS5600_COUNTS_PER_REV / 2;
const COUNTS_TO_RAD: f32 = TAU / (AS5600_COUNTS_PER_REV as f32);

/// Многооборотный трекер угла для абсолютного 12-битного энкодера AS5600.
#[derive(Debug, Clone, Copy)]
pub struct AngleUnwrapper {
    initialized: bool,
    last_raw: u16,
    full_turns: i32,
    center_offset_rad: f32,
    last_mech_rad: f32,
}

impl AngleUnwrapper {
    pub const fn new() -> Self {
        Self {
            initialized: false,
            last_raw: 0,
            full_turns: 0,
            center_offset_rad: 0.0,
            last_mech_rad: 0.0,
        }
    }

    /// Обновляет трекер новым сырым 12-битным отсчётом (0..4095) и возвращает
    /// непрерывный механический угол относительно центра (в радианах).
    pub fn update(&mut self, raw_12bit: u16) -> f32 {
        let raw = raw_12bit & 0x0FFF;
        if !self.initialized {
            self.last_raw = raw;
            self.initialized = true;
        } else {
            let delta = (raw as i32) - (self.last_raw as i32);
            if delta > HALF_REV {
                self.full_turns -= 1;
            } else if delta < -HALF_REV {
                self.full_turns += 1;
            }
            self.last_raw = raw;
        }

        let abs_counts = (self.full_turns * AS5600_COUNTS_PER_REV) + (raw as i32);
        let raw_mech_rad = (abs_counts as f32) * COUNTS_TO_RAD;
        self.last_mech_rad = raw_mech_rad - self.center_offset_rad;
        self.last_mech_rad
    }

    /// Фиксирует текущее положение датчика как механический ноль (центр оси).
    pub fn set_current_as_center(&mut self) {
        let abs_counts = (self.full_turns * AS5600_COUNTS_PER_REV) + (self.last_raw as i32);
        self.center_offset_rad = (abs_counts as f32) * COUNTS_TO_RAD;
        self.last_mech_rad = 0.0;
    }

    /// Устанавливает сохранённое смещение механического центра (в радианах).
    pub fn set_center_offset_rad(&mut self, offset_rad: f32) {
        self.center_offset_rad = offset_rad;
    }

    #[inline]
    pub fn center_offset_rad(&self) -> f32 {
        self.center_offset_rad
    }

    /// Абсолютный угол датчика без вычета механического центра (для вычисления электрического угла FOC).
    #[inline]
    pub fn raw_mech_rad(&self) -> f32 {
        let abs_counts = (self.full_turns * AS5600_COUNTS_PER_REV) + (self.last_raw as i32);
        (abs_counts as f32) * COUNTS_TO_RAD
    }

    #[inline]
    pub fn angle_rad(&self) -> f32 {
        self.last_mech_rad
    }

    #[inline]
    pub fn angle_deg(&self) -> f32 {
        self.last_mech_rad * (180.0 / PI)
    }
}

impl Default for AngleUnwrapper {
    fn default() -> Self {
        Self::new()
    }
}

/// Экспоненциальный ФНЧ оценки угловой скорости для подавления шума квантования AS5600.
#[derive(Debug, Clone, Copy)]
pub struct VelocityEstimator {
    initialized: bool,
    last_angle_rad: f32,
    vel_rad_s: f32,
    cutoff_hz: f32,
}

impl VelocityEstimator {
    /// `cutoff_hz` рекомендуется в диапазоне 40..80 Гц для AS5600 на частоте цикла 2..4 кГц.
    pub const fn new(cutoff_hz: f32) -> Self {
        Self {
            initialized: false,
            last_angle_rad: 0.0,
            vel_rad_s: 0.0,
            cutoff_hz,
        }
    }

    pub fn update(&mut self, angle_rad: f32, dt_s: f32) -> f32 {
        if !self.initialized || dt_s <= 0.0 {
            self.last_angle_rad = angle_rad;
            self.initialized = true;
            return self.vel_rad_s;
        }

        let raw_vel = (angle_rad - self.last_angle_rad) / dt_s;
        self.last_angle_rad = angle_rad;

        // α = dt / (RC + dt), где RC = 1 / (2π f_c)
        let rc = 1.0 / (TAU * self.cutoff_hz);
        let alpha = (dt_s / (rc + dt_s)).clamp(0.0, 1.0);
        self.vel_rad_s += alpha * (raw_vel - self.vel_rad_s);
        self.vel_rad_s
    }

    pub fn reset(&mut self) {
        self.initialized = false;
        self.vel_rad_s = 0.0;
    }

    #[inline]
    pub fn velocity(&self) -> f32 {
        self.vel_rad_s
    }
}
