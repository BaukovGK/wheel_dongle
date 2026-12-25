use core::f32::consts::{FRAC_PI_2, PI, TAU};

const LUT_BITS: usize = 8;
const LUT_SIZE: usize = 1 << LUT_BITS; // 256
const LUT_MASK: usize = LUT_SIZE - 1;
const QUARTER_OFFSET: usize = LUT_SIZE / 4; // 64 (cos(x) = sin(x + π/2))
const RAD_TO_INDEX: f32 = (LUT_SIZE as f32) / TAU;

/// Вычисление sin(x) на этапе компиляции (полином 11-й степени на [-π/2, π/2], точность < 1e-7).
const fn const_sin_quarter(x: f32) -> f32 {
    let x2 = x * x;
    let x3 = x2 * x;
    let x5 = x3 * x2;
    let x7 = x5 * x2;
    let x9 = x7 * x2;
    let x11 = x9 * x2;
    x - x3 / 6.0 + x5 / 120.0 - x7 / 5040.0 + x9 / 362_880.0 - x11 / 39_916_800.0
}

const fn const_sin(angle: f32) -> f32 {
    if angle <= FRAC_PI_2 {
        const_sin_quarter(angle)
    } else if angle <= PI {
        const_sin_quarter(PI - angle)
    } else if angle <= 3.0 * FRAC_PI_2 {
        -const_sin_quarter(angle - PI)
    } else {
        -const_sin_quarter(TAU - angle)
    }
}

const fn build_sin_lut() -> [f32; LUT_SIZE + 1] {
    let mut table = [0.0f32; LUT_SIZE + 1];
    let mut i = 0;
    while i < LUT_SIZE {
        let angle = (i as f32) * (TAU / (LUT_SIZE as f32));
        table[i] = const_sin(angle);
        i += 1;
    }
    table[LUT_SIZE] = 0.0;
    table
}

/// 257-элементная таблица синуса (1028 байт во Flash STM32F411).
static SIN_LUT: [f32; LUT_SIZE + 1] = build_sin_lut();

/// Быстрое детерминированное вычисление `(sin(angle), cos(angle))` для горячего цикла FOC.
///
/// Погрешность линейной интерполяции ≤ 7.5e-5 (лучше 13 бит, с запасом для 12-битного AS5600),
/// время выполнения на Cortex-M4F ~12 тактов (~125 нс на 96 МГц) без вызовов `libm`.
#[inline]
pub fn fast_sin_cos(angle_rad: f32) -> (f32, f32) {
    let scaled = angle_rad * RAD_TO_INDEX;
    // floorf без libm: приводим к целому индексу со знаком
    let floor_i = if scaled >= 0.0 {
        scaled as i32
    } else {
        let t = scaled as i32;
        if (t as f32) > scaled { t - 1 } else { t }
    };
    let frac = scaled - (floor_i as f32);

    let idx_s = (floor_i as usize) & LUT_MASK;
    let idx_c = (idx_s + QUARTER_OFFSET) & LUT_MASK;

    let s0 = SIN_LUT[idx_s];
    let s1 = SIN_LUT[idx_s + 1];
    let c0 = SIN_LUT[idx_c];
    let c1 = SIN_LUT[idx_c + 1];

    (s0 + frac * (s1 - s0), c0 + frac * (c1 - c0))
}

/// Быстрая гладкая аппроксимация Паде [5/4] для `tanh(x)` (~18 тактов на FPU Cortex-M4F).
///
/// Используется для сглаживания сухого кулоновского трения около нулевой скорости:
/// строго нечётная, монотонная, точный наклон 1.0 в нуле, погрешность < 0.003 на всей оси.
#[inline]
pub fn fast_tanh(x: f32) -> f32 {
    if x >= 4.5 {
        return 1.0;
    }
    if x <= -4.5 {
        return -1.0;
    }
    let x2 = x * x;
    let num = x * (945.0 + x2 * (105.0 + x2));
    let den = 945.0 + x2 * (420.0 + 15.0 * x2);
    (num / den).clamp(-1.0, 1.0)
}
