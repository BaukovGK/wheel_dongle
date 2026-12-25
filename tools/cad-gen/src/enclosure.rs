//! Полная 3D-компоновка WheelDongle Rev 2.5 + детализированные узлы крепления энкодеров и FOC-электроники:
//! 1. Крепление энкодеров `LIZAO MT6835` к обоим гимбалам (`2805 140KV` и `2204 260KV`):
//!    - **8-угольная переходная площадка** (`29_oct_encoder_mount_2805` и `31_oct_encoder_mount_2204`):
//!      4 винта по осям `0°/90°/180°/270°` входят напрямую с потаем в статор гимбала (`Ø16/19 мм` М2.5 у `2805`,
//!      `Ø12/16 мм` М2 у `2204`), а другие 4 вершины восьмиугольника (`45°/135°/225°/315°`) несут **выносные стойки**
//!      на точном квадрате `17.50 × 17.50 мм` (`BCD = 24.75 мм`) под немагнитные винты М2 платы `MT6835`.
//!    - **Печатный полый вал с гнездом под диаметральный магнит `Ø6.0 × 2.0 мм`** (`30_printed_magnet_shaft_2805`
//!      и `32_printed_magnet_shaft_2204`): прикручивается `4× М2` к внешнему ротору гимбала вместе с колесом/курком,
//!      проходит сквозь полый вал статора (`Ø5.20 мм` в `Ø5.40 мм` у `2805`; `Ø3.20 мм` с каналом армирования `Ø1.6 мм`
//!      в `Ø3.40 мм` у `2204`) и удерживает магнит `6×2 мм` строго на рабочем зазоре **`1.00 мм`** перед чипом `MT6835`!
//! 2. **Модульные двухъярусные кассеты крепления `DRV8316CT + ESP32-S3 SuperMini`** (`33_modular_foc_node_mount`, 2 шт.):
//!    - нижний вентилируемый ярус со стойками `22.00 × 22.00 мм` (`4× М2`) под драйвер `SuperMini DRV8316CT` и открытым
//!      доступом к винтовым клеммникам питания и фаз мотора;
//!    - продуваемый воздушный туннель `5.9 мм` над радиатором чипа `DRV8316`;
//!    - верхние безвинтовые салазки с направляющими пазами `1.8 мм` под текстолит `1.6 мм` и задней защёлкой для
//!      `ESP32-S3 SuperMini`, окном под штекер `USB-C` и вырезом под керамическую антенну;
//!    - крепёжные лапки `2× М3` для быстрой установки/снятия готового спаянного FOC-модуля в корпус!

use std::f32::consts::{PI, TAU};
use std::path::Path;

use crate::{
    build_bearing_608zz, build_bms_2s_blue, build_cd74hc4067, build_cell_26650, build_drv8316ct,
    build_esp32_s3_supermini, build_ina226, build_lx_usc_v2, build_m5dial, build_motor_2204,
    build_motor_2805, build_mt3608, build_protection_passives, build_rocker_kcd1,
    build_toggle_mts102, build_weact_dcm1, build_weact_tps5450, write_stored_png, Hole2D, Mat,
    Mesh, PartSpec,
};

pub mod params {
    /// Классический угол наклона рукоятки Colt 1911 / 2011 (18°).
    pub const GRIP_TILT_DEG: f32 = 18.0;
    pub const GRIP_BASE_X: f32 = -20.5;
    pub const GRIP_Z_MIN: f32 = 34.0;
    pub const GRIP_Z_MAX: f32 = 132.0;

    /// Подлинное сечение рукоятки Double-Stack Colt 2011 (внутри — банка #1 26650).
    pub const GRIP_CHORD_X: f32 = 50.0;
    pub const GRIP_WIDTH_Y: f32 = 33.0;
    pub const GRIP_WALL_T: f32 = 2.6;
    pub const WALL_T: f32 = 2.8;

    /// Ось гимбала курка 2204 260KV и геометрия спуска Colt 2011 (Trigger Reach = 73.2 мм, ход ±15.0 мм).
    pub const TRIG_PIVOT_X: f32 = 61.5;
    pub const TRIG_PIVOT_Z: f32 = 149.5;
    pub const TRIG_FINGER_Z: f32 = 118.0;
    pub const TRIG_RADIUS_MM: f32 = TRIG_PIVOT_Z - TRIG_FINGER_Z; // 31.5 мм -> ±15.0 мм при ±28.44°
    pub const TRIG_MAX_TRAVEL_MM: f32 = 15.0;
    /// Диапазон продольной регулировки скобы тормоза (винт М2.5 в пазу 6.0 мм -> проём пальца 13.5..19.5 мм).
    pub const TRIG_BOW_ADJ_MIN_MM: f32 = -2.5;
    pub const TRIG_BOW_ADJ_MAX_MM: f32 = 3.5;
    /// Угол срабатывания внутренних механических упоров-ограничителей хода с демпферами (±30.0° = ±15.8 мм).
    pub const TRIG_HARD_STOP_DEG: f32 = 30.0;

    /// Вынесенная ВПЕРЁД и СНАРУЖИ ось рулевого гимбала 2805 140KV + компактное колесо Ø56.0 мм.
    pub const STEER_AXIS_X: f32 = 52.0;
    pub const STEER_AXIS_Z: f32 = 150.5;
    pub const STEER_WHEEL_OD: f32 = 56.0;

    /// Параметры крепления энкодеров MT6835 и магнитов 6×2 мм.
    pub const MT6835_HOLE_PITCH: f32 = 17.50; // квадрат 17.50 × 17.50 мм (BCD = 24.75 мм на углах 45°)
    pub const MAGNET_6X2_D: f32 = 6.00;
    pub const MAGNET_6X2_H: f32 = 2.00;
    pub const ENCODER_AIR_GAP: f32 = 1.00;

    /// Горизонтальный M5Dial строго НА ПЕРЕСЕЧЕНИИ С ОСЬЮ РУКОЯТКИ (`grip_center_x(188.2) = +29.60 мм`).
    pub const M5DIAL_HORIZ_X: f32 = 29.6;
    pub const M5DIAL_HORIZ_Z: f32 = 166.2;

    /// Два постоянных верхних тумблера MTS-102/103 ПОЗАДИ M5Dial (`X = -18.0 мм, Y = ±13.5 мм`).
    pub const PERM_TOGGLE_X: f32 = -18.0;
    pub const PERM_TOGGLE_Y: f32 = 13.5;

    /// Габариты сглаженного монолитного верхнего ресивера.
    pub const UPPER_X0: f32 = -43.0;
    pub const UPPER_X1: f32 = 120.0;
    pub const UPPER_Z0: f32 = 132.0;
    pub const UPPER_Z1: f32 = 188.2;
    pub const UPPER_HALF_Y: f32 = 30.0;

    /// Габариты широкого скошенного нижнего основания (поперечная 26650 + сменная площадка джойстиков/тумблеров).
    pub const BASE_X0: f32 = -62.0;
    pub const BASE_X1: f32 = 80.0;
    pub const BASE_Z_REAR: f32 = 34.0;
    pub const BASE_Z_FRONT: f32 = 17.0;
    pub const BASE_SLOPE_START_X: f32 = 8.0;
    pub const BASE_HALF_Y_BOT: f32 = 41.0; // ширина основания 82.0 мм
    pub const BASE_SLOPE_DEG: f32 = 13.28;
}

use params::*;

#[inline]
pub fn grip_center_x(z: f32) -> f32 {
    GRIP_BASE_X + (z - GRIP_Z_MIN) * (GRIP_TILT_DEG * PI / 180.0).tan()
}

pub fn grip_x_bounds_at(z: f32) -> (f32, f32, f32) {
    let xc = grip_center_x(z);
    let half_c = GRIP_CHORD_X * 0.5;
    let half_w = GRIP_WIDTH_Y * 0.5;

    let beaver_ext = if z > 113.0 {
        ((z - 113.0) / 19.0).powi(2) * 14.5
    } else {
        0.0
    };
    let magwell_ext = if z < 46.0 {
        ((46.0 - z) / 12.0).powi(2) * 5.5
    } else {
        0.0
    };
    let undercut_in = if z > 101.0 {
        let u = ((z - 101.0) / 22.0).clamp(0.0, 1.0);
        (u * PI).sin() * 5.5 + u * 2.5
    } else {
        0.0
    };

    let x_back = xc - half_c - beaver_ext - magwell_ext;
    let x_front = xc + half_c + magwell_ext * 0.65 - undercut_in;
    let y_half = half_w + magwell_ext * 0.45;
    (x_back, x_front, y_half)
}

pub fn base_profile_at_x(x: f32) -> (f32, f32, f32) {
    let z_top = if x <= BASE_SLOPE_START_X {
        BASE_Z_REAR
    } else {
        let t = ((x - BASE_SLOPE_START_X) / (BASE_X1 - BASE_SLOPE_START_X)).clamp(0.0, 1.0);
        BASE_Z_REAR - t * (BASE_Z_REAR - BASE_Z_FRONT)
    };

    let front_taper = if x > 48.0 {
        ((x - 48.0) / (BASE_X1 - 48.0)).powi(2) * 9.5
    } else {
        0.0
    };
    let rear_taper = if x < -44.0 {
        ((-44.0 - x) / (-44.0 - BASE_X0)).powi(2) * 6.5
    } else {
        0.0
    };

    let y_bot = BASE_HALF_Y_BOT - front_taper - rear_taper;
    let side_bevel = 3.6 + 2.6 * ((z_top - BASE_Z_FRONT) / (BASE_Z_REAR - BASE_Z_FRONT));
    let y_top = (y_bot - side_bevel).max(18.0);
    (y_bot, y_top, z_top)
}

pub fn upper_profile_at_x(x: f32) -> (f32, f32, f32) {
    let rear_t = if x < -30.0 {
        ((-30.0 - x) / (-30.0 - UPPER_X0)).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let deck_slope = if x > 53.0 {
        ((x - 53.0) / (105.0 - 53.0)).clamp(0.0, 1.0) * 8.5
    } else {
        0.0
    };
    let nose_t = if x > 105.0 {
        ((x - 105.0) / (UPPER_X1 - 105.0)).clamp(0.0, 1.0)
    } else {
        0.0
    };

    let y_half = UPPER_HALF_Y - rear_t.powi(2) * 7.0 - nose_t.powi(2) * 8.5;
    let z_bot = UPPER_Z0 + rear_t.powi(2) * 7.0 + nose_t.powi(2) * 8.0;
    let z_top = UPPER_Z1 - rear_t.powi(2) * 8.0 - deck_slope - nose_t.powi(2) * 14.0;
    (y_half, z_bot, z_top)
}

pub struct PlacedItem {
    pub name: &'static str,
    pub check_collision: bool,
    pub mesh: Mesh,
}

/// Плата энкодера `LIZAO MT6835` (22.50 × 22.50 × 2.70 мм) БЕЗ плавающего магнита (магнит 6×2 мм сидит в печатном валу!).
pub fn build_mt6835_pcb_only() -> Mesh {
    let mut m = Mesh::new();
    let hp = MT6835_HOLE_PITCH * 0.5; // 8.75 мм -> шаг 17.50 × 17.50 мм
    let holes = [
        Hole2D { x: -hp, y: -hp, d: 2.2 },
        Hole2D { x: hp, y: -hp, d: 2.2 },
        Hole2D { x: -hp, y: hp, d: 2.2 },
        Hole2D { x: hp, y: hp, d: 2.2 },
    ];
    m.add_pcb_with_holes(22.50, 22.50, 0.0, 1.60, &holes, Mat::PcbDarkGreen);
    for h in &holes {
        m.add_tube(h.x, h.y, 1.60, 0.08, 3.6, 2.2, 18, Mat::Gold);
    }
    m.add_box_centered(0.0, 0.0, 1.60, 5.1, 4.4, 1.10, Mat::IcDark);
    for i in 0..7 {
        let py = -6.0 + (i as f32) * 2.0;
        m.add_box_centered(-9.6, py, 1.60, 2.4, 1.3, 0.08, Mat::Gold);
    }
    m
}

/// Универсальный генератор **8-угольной площадки крепления энкодера `MT6835` к статору гимбала**:
/// - 8 вершин восьмиугольника ориентированы по углам `0°, 45°, 90°, 135°, 180°, 225°, 270°, 315°`;
/// - на 4 вершинах (`0°, 90°, 180°, 270°`) выполнены отверстия с потаем под винты в статор гимбала (`stator_bcd_mid`);
/// - на других 4 вершинах (`45°, 135°, 225°, 315°`) выполнены **4 выносные стойки** высотой `standoff_h`
///   на точном квадрате `17.50 × 17.50 мм` (`R = 12.374 мм`) под плату `LIZAO MT6835`;
/// - в центре сквозное окно `bore_d`, в котором свободно вращается чашка печатного вала с магнитом `6×2 мм`.
fn build_octagonal_encoder_mount(
    apothem: f32,
    base_t: f32,
    bore_d: f32,
    stator_r: f32,
    stator_screw_d: f32,
    standoff_h: f32,
) -> Mesh {
    let mut m = Mesh::new();
    let r_in = bore_d * 0.5;
    let segs_per_edge = 8usize;
    let total_segs = 8 * segs_per_edge;

    let oct_point = |idx: usize, z: f32| -> [f32; 3] {
        let edge_idx = (idx / segs_per_edge) % 8;
        let sub = idx % segs_per_edge;
        let a = (idx as f32) * (TAU / total_segs as f32);
        let mid = (edge_idx as f32) * (PI * 0.25) + (PI / 8.0);
        // Для границы ребра sub == 0 используем точный угол вершины k*45° (-22.5° от середины грани)
        let da = if sub == 0 {
            -PI / 8.0
        } else {
            a - mid
        };
        let r_out = apothem / da.cos();
        [r_out * a.cos(), r_out * a.sin(), z]
    };

    for i in 0..total_segs {
        let a0 = (i as f32) * (TAU / total_segs as f32);
        let a1 = ((i + 1) as f32) * (TAU / total_segs as f32);
        let ib0 = [r_in * a0.cos(), r_in * a0.sin(), 0.0];
        let ib1 = [r_in * a1.cos(), r_in * a1.sin(), 0.0];
        let it0 = [r_in * a0.cos(), r_in * a0.sin(), base_t];
        let it1 = [r_in * a1.cos(), r_in * a1.sin(), base_t];

        let ob0 = oct_point(i, 0.0);
        let ob1 = oct_point(i + 1, 0.0);
        let ot0 = oct_point(i, base_t);
        let ot1 = oct_point(i + 1, base_t);

        // Внешняя грань 8-угольника, внутреннее окно вала, низ (к статору) и верх
        m.push_quad(ob0, ob1, ot1, ot0, Mat::OrangeM5);
        m.push_quad(ib1, ib0, it0, it1, Mat::IcDark);
        m.push_quad(ib0, ob0, ob1, ib1, Mat::IcDark);
        m.push_quad(ot0, it0, it1, ot1, Mat::IcDark);
    }

    // 4 крепёжных колодца с потаем под винты в статор гимбала (0°, 90°, 180°, 270°)
    for k in 0..4 {
        let ang = (k as f32) * (PI * 0.5);
        let sx = stator_r * ang.cos();
        let sy = stator_r * ang.sin();
        m.add_tube(
            sx,
            sy,
            base_t - 0.1,
            0.35,
            stator_screw_d + 2.6,
            stator_screw_d,
            24,
            Mat::MetalSilver,
        );
    }

    // 4 выносные угловые стойки (45°, 135°, 225°, 315°) на квадрате 17.50 × 17.50 мм под плату энкодера MT6835!
    let hp = MT6835_HOLE_PITCH * 0.5; // ±8.75 мм
    for &(ex, ey) in &[(-hp, -hp), (hp, -hp), (hp, hp), (-hp, hp)] {
        // Конусное усиление у основания стойки + цилиндрическая выносная стойка с отверстием Ø2.05 мм (М2 немагн.)
        m.add_tube(ex, ey, base_t, 1.2, 6.4, 2.05, 24, Mat::OrangeM5);
        m.add_tube(ex, ey, base_t + 1.2, standoff_h - 1.2, 5.2, 2.05, 24, Mat::OrangeM5);
    }

    m
}

/// Деталь 29: 8-угольная площадка крепления энкодера `MT6835` к рулевому гимбалу `2805 140KV`
/// (`4× М2.5` на `Ø16/19 мм` в статор + `4× М2` стойки с выносом `5.4 мм` на квадрате `17.50 × 17.50 мм`).
pub fn build_oct_encoder_mount_2805_local() -> Mesh {
    build_octagonal_encoder_mount(15.5, 2.80, 13.6, 8.75, 2.65, 5.40)
}

/// Деталь 31: 8-угольная площадка крепления энкодера `MT6835` к курковому гимбалу `2204 260KV`
/// (`4× М2` на `Ø12/16 мм` в статор + `4× М2` стойки с выносом `4.6 мм` на квадрате `17.50 × 17.50 мм`).
pub fn build_oct_encoder_mount_2204_local() -> Mesh {
    build_octagonal_encoder_mount(14.8, 2.60, 12.6, 7.00, 2.20, 4.60)
}

/// Деталь 30: Печатный полый вал для гимбала `2805` с запрессованным диаметральным магнитом `Ø6.0 × 2.0 мм`!
/// - `z = -2.20..0.0`: передний фланец `Ø21.0 мм` (`4× М2` на `Ø16.0 мм` — крепится к ротору `2805` вместе с колесом);
/// - `z = 0.0..17.15`: вал `Ø5.20 мм` сквозь полый статор `2805` (`Ø5.40 мм`) с осевым каналом `Ø2.0 мм`;
/// - `z = 17.15..20.35`: чашка `Ø9.0 мм` с гнездом `Ø6.15 × 2.00 мм` и установленным магнитом **`Ø6.0 × 2.0 мм`**.
pub fn build_printed_magnet_shaft_2805_local() -> Mesh {
    let mut m = Mesh::new();
    // Передний фланец крепления к ротору 2805 (4× М2 на BCD Ø16.0 мм)
    m.add_tube(0.0, 0.0, -2.20, 2.20, 21.0, 2.0, 40, Mat::OrangeM5);
    for k in 0..4 {
        let ang = (k as f32) * (PI * 0.5) + PI * 0.25;
        m.add_tube(
            8.0 * ang.cos(),
            8.0 * ang.sin(),
            -2.25,
            0.25,
            3.8,
            2.1,
            16,
            Mat::MetalSilver,
        );
    }
    // Стержень Ø5.20 мм сквозь полый вал 2805 (Ø5.40 мм)
    m.add_tube(0.0, 0.0, 0.0, 17.15, 5.20, 2.0, 32, Mat::OrangeM5);
    // Задняя чашка удержания магнита Ø9.0 мм (стенка 1.4 мм вокруг магнита 6×2 мм)
    m.add_cylinder(0.0, 0.0, 17.15, 1.20, 9.0, 36, Mat::OrangeM5);
    m.add_tube(0.0, 0.0, 18.35, 1.85, 9.0, 6.15, 36, Mat::OrangeM5);
    // Диаметрально намагниченный неодимовый магнит Ø6.0 × 2.0 мм (выступает на 0.15 мм за срез чашки)
    m.add_cylinder(0.0, 0.0, 18.35, MAGNET_6X2_H, MAGNET_6X2_D, 36, Mat::MetalSilver);
    m
}

/// Деталь 32: Печатный вал для гимбала `2204` с запрессованным диаметральным магнитом `Ø6.0 × 2.0 мм`!
/// - `z = -0.80..0.0`: передний фланец `Ø16.5 мм` (`4× М2` на `Ø12.0 мм` между ступицей курка и ротором `2204`);
/// - `z = 0.0..16.05`: вал `Ø3.20 мм` сквозь полый статор `2204` (`Ø3.40 мм`) с каналом `Ø1.55 мм` под латунный штифт;
/// - `z = 16.05..18.45`: задняя чашка `Ø8.8 мм` с магнитом **`Ø6.0 × 2.0 мм`** (зазор `1.00 мм` до чипа `MT6835 #2`).
pub fn build_printed_magnet_shaft_2204_local() -> Mesh {
    let mut m = Mesh::new();
    m.add_tube(0.0, 0.0, -0.80, 0.80, 16.5, 1.55, 36, Mat::OrangeM5);
    for k in 0..4 {
        let ang = (k as f32) * (PI * 0.5) + PI * 0.25;
        m.add_tube(
            6.0 * ang.cos(),
            6.0 * ang.sin(),
            -0.85,
            0.20,
            3.4,
            2.1,
            16,
            Mat::MetalSilver,
        );
    }
    m.add_tube(0.0, 0.0, 0.0, 16.05, 3.20, 1.55, 28, Mat::OrangeM5);
    m.add_cylinder(0.0, 0.0, 16.05, 0.40, 8.8, 36, Mat::OrangeM5);
    m.add_tube(0.0, 0.0, 16.45, 1.85, 8.8, 6.15, 36, Mat::OrangeM5);
    m.add_cylinder(0.0, 0.0, 16.45, MAGNET_6X2_H, MAGNET_6X2_D, 36, Mat::MetalSilver);
    m
}

/// Деталь 33: Модульная двухъярусная кассета-крепление `DRV8316CT + ESP32-S3 SuperMini` (`2 шт.` — по одной на мотор!):
/// - нижняя вентилируемая рама `29.6 × 30.4 мм` со стойками `22.00 × 22.00 мм` (`4× М2`) под драйвер `DRV8316CT`
///   и боковыми крепёжными лапками `2× М3` для быстрой фиксации всего спаянного модуля в корпусе;
/// - открытый сквозной туннель обдува `5.9 мм` над алюминиевым радиатором `DRV8316CT` и открытые окна клеммников;
/// - верхние безвинтовые салазки (`z = 15.0..19.2 мм`) с C-образными пазами `1.8 мм` под края платы `ESP32-S3 SuperMini`
///   (`18.0 мм`), упругой задней защёлкой, передним окном под кабель `USB-C` и вырезом под керамическую антенну!
pub fn build_modular_foc_node_mount_local() -> Mesh {
    let mut m = Mesh::new();
    // 1) Нижняя вентилируемая рама (с центральным окном охлаждения 17.6 × 17.6 мм)
    m.add_box_bounds(-14.8, 14.8, -15.2, -11.0, 0.0, 1.8, Mat::IcDark);
    m.add_box_bounds(-14.8, 14.8, 11.0, 15.2, 0.0, 1.8, Mat::IcDark);
    m.add_box_bounds(-14.8, -8.8, -11.0, 11.0, 0.0, 1.8, Mat::IcDark);
    m.add_box_bounds(8.8, 14.8, -11.0, 11.0, 0.0, 1.8, Mat::IcDark);

    // 2 открытые крепёжные проушины М3 по передней кромке кассеты (полный доступ отвёрткой сверху без снятия плат!)
    m.add_tube(-9.5, -14.8, 0.0, 2.2, 5.6, 3.2, 20, Mat::OrangeM5);
    m.add_tube(9.5, -14.8, 0.0, 2.2, 5.6, 3.2, 20, Mat::OrangeM5);

    // 4 стойки М2 на точном квадрате 22.00 × 22.00 мм под плату SuperMini DRV8316CT (z = 1.8..2.4 мм)
    for &(dx, dy) in &[(-11.0f32, -11.0f32), (11.0, -11.0), (11.0, 11.0), (-11.0, 11.0)] {
        m.add_tube(dx, dy, 1.8, 0.6, 4.6, 2.0, 18, Mat::OrangeM5);
    }

    // 4 угловые колонны к верхнему ярусу салазок ESP32-S3 SuperMini (не перекрывают клеммники слева и пины справа!)
    for &(px, py) in &[(-13.6f32, -14.0f32), (13.6, -14.0), (13.6, 14.0), (-13.6, 14.0)] {
        m.add_box_bounds(px - 1.2, px + 1.2, py - 1.2, py + 1.2, 1.8, 15.8, Mat::IcDark);
    }
    // Поперечные балки опоры верхних салазок
    m.add_box_bounds(-14.8, -12.4, -15.2, 15.2, 14.2, 15.8, Mat::IcDark);
    m.add_box_bounds(12.4, 14.8, -15.2, 15.2, 14.2, 15.8, Mat::IcDark);

    // 2) Верхние безвинтовые салазки ESP32-S3 SuperMini (ширина платы 18.00 мм -> направляющие на Y = ±9.15..±11.2 мм):
    // нижняя полка рельса (z = 14.6..15.8), паз под текстолит 1.60 мм (z = 15.8..17.65), верхний буртик (z = 17.65..18.6)
    for s in [-1.0f32, 1.0f32] {
        let y_in_lip = s * 8.15; // оставляет окно 16.3 мм между полками (пины 15.24 мм свободно проходят!)
        let y_slot = s * 9.18;   // зазор 0.18 мм на сторону под текстолит 18.00 мм
        let y_outer = s * 11.4;
        let (ya_bot, yb_bot) = (y_in_lip.min(y_outer), y_in_lip.max(y_outer));
        let (ya_wall, yb_wall) = (y_slot.min(y_outer), y_slot.max(y_outer));
        m.add_box_bounds(-13.5, 13.5, ya_bot, yb_bot, 14.6, 15.8, Mat::OrangeM5);
        m.add_box_bounds(-13.5, 13.5, ya_wall, yb_wall, 15.8, 18.6, Mat::OrangeM5);
        m.add_box_bounds(-11.0, 11.0, ya_bot, yb_bot, 17.65, 18.6, Mat::OrangeM5);
    }
    // Передний упор с П-образным окном под штекер USB-C (`X = -13.5`, окно `Y = -5.5..+5.5`) и задняя упругая защёлка (`X = +12.6`)
    m.add_box_bounds(-14.2, -12.8, -11.4, -5.5, 15.8, 18.6, Mat::OrangeM5);
    m.add_box_bounds(-14.2, -12.8, 5.5, 11.4, 15.8, 18.6, Mat::OrangeM5);
    m.add_box_bounds(12.2, 13.6, -4.0, 4.0, 14.6, 18.4, Mat::OrangeM5);

    m
}

/// Вспомогательное добавление четырёхугольника с автоматической ориентацией нормали наружу по вектору `outward`.
fn push_oriented_quad(
    m: &mut Mesh,
    a: [f32; 3],
    b: [f32; 3],
    c: [f32; 3],
    d: [f32; 3],
    outward: [f32; 3],
    mat: Mat,
) {
    let ux = b[0] - a[0];
    let uy = b[1] - a[1];
    let uz = b[2] - a[2];
    let vx = c[0] - a[0];
    let vy = c[1] - a[1];
    let vz = c[2] - a[2];
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    if nx * outward[0] + ny * outward[1] + nz * outward[2] >= 0.0 {
        m.push_quad(a, b, c, d, mat);
    } else {
        m.push_quad(a, d, c, b, mat);
    }
}

/// Строит водонепроницаемую криволинейную балку переменного сечения в плоскости `XZ` со снятыми продольными фасками `ch`
/// по всем 4 рёбрам вдоль ширины `Y = [-half_y..+half_y]` (8-гранное сглаженное сечение без острых кромок под палец).
fn add_chamfered_strip_xz(
    m: &mut Mesh,
    slices: &[([f32; 2], [f32; 2])],
    half_y: f32,
    ch: f32,
    mat: Mat,
) {
    if slices.len() < 2 {
        return;
    }
    let build_ring = |(pin, pout): ([f32; 2], [f32; 2])| -> ([[f32; 3]; 8], [f32; 3]) {
        let dx = pout[0] - pin[0];
        let dz = pout[1] - pin[1];
        let len = (dx * dx + dz * dz).sqrt().max(0.4);
        let ux = dx / len;
        let uz = dz / len;
        let cr = ch.min(len * 0.36).min(half_y * 0.45);
        let cy = ch.min(half_y * 0.45);
        let p_in_c = [pin[0] + ux * cr, pin[1] + uz * cr];
        let p_out_c = [pout[0] - ux * cr, pout[1] - uz * cr];
        let center = [0.5 * (pin[0] + pout[0]), 0.0, 0.5 * (pin[1] + pout[1])];
        let ring = [
            [pin[0], -(half_y - cy), pin[1]],
            [pin[0], half_y - cy, pin[1]],
            [p_in_c[0], half_y, p_in_c[1]],
            [p_out_c[0], half_y, p_out_c[1]],
            [pout[0], half_y - cy, pout[1]],
            [pout[0], -(half_y - cy), pout[1]],
            [p_out_c[0], -half_y, p_out_c[1]],
            [p_in_c[0], -half_y, p_in_c[1]],
        ];
        (ring, center)
    };

    for i in 0..(slices.len() - 1) {
        let (ra, ca) = build_ring(slices[i]);
        let (rb, cb) = build_ring(slices[i + 1]);
        let cmid = [
            0.5 * (ca[0] + cb[0]),
            0.0,
            0.5 * (ca[2] + cb[2]),
        ];
        for k in 0..8 {
            let kn = (k + 1) % 8;
            let fmid = [
                0.25 * (ra[k][0] + ra[kn][0] + rb[kn][0] + rb[k][0]),
                0.25 * (ra[k][1] + ra[kn][1] + rb[kn][1] + rb[k][1]),
                0.25 * (ra[k][2] + ra[kn][2] + rb[kn][2] + rb[k][2]),
            ];
            let out = [fmid[0] - cmid[0], fmid[1] - cmid[1], fmid[2] - cmid[2]];
            push_oriented_quad(m, ra[k], rb[k], rb[kn], ra[kn], out, mat);
        }
    }

    // Торцевые крышки (start cap и end cap)
    let (r0, c0) = build_ring(slices[0]);
    let (_, c1) = build_ring(slices[1]);
    let out_start = [c0[0] - c1[0], 0.0, c0[2] - c1[2]];
    for k in [0usize, 2, 4, 6] {
        let k1 = (k + 1) % 8;
        let k2 = (k + 2) % 8;
        push_oriented_quad(m, c0, r0[k], r0[k1], r0[k2], out_start, mat);
    }

    let last = slices.len() - 1;
    let (rn, cn) = build_ring(slices[last]);
    let (_, cp) = build_ring(slices[last - 1]);
    let out_end = [cn[0] - cp[0], 0.0, cn[2] - cp[2]];
    for k in [0usize, 2, 4, 6] {
        let k1 = (k + 1) % 8;
        let k2 = (k + 2) % 8;
        push_oriented_quad(m, cn, rn[k], rn[k1], rn[k2], out_end, mat);
    }
}

/// Деталь 24: Анатомический рычаг курка газа Colt 2011 (`±15.0 мм`) под двухопорную ось (`2204` + `608ZZ`):
/// - ступица `Ø17.4 × 7.20 мм` (`Y = -3.60..+3.60 мм`) со сквозным креплением **`4× М2` на `BCD Ø12.0 мм`**
///   (стягивает правую цапфу `35` под `608ZZ`, рычаг курка `24`, фланец магнитного вала `32` и ротор гимбала `2204`);
/// - верхний кулачок механического ограничителя хода (`±30.0°` / `±15.8 мм`) под демпферные упоры в корпусе;
/// - скелетонизированная двухстоечная шейка в стиле спортивного спуска **Colt 2011 / Staccato** (сниженный момент инерции);
/// - верхняя направляющая площадка с П-образным пазом (`ширина 5.70 мм`) и закладной втулкой **`М2.5`** под регулируемую скобу тормоза `34`;
/// - вогнутая анатомическая спинка газа (`R = 15.0 мм`, `ширина 8.4 мм` с фасками `1.3×45°` и `7` тактильными рифлями).
pub fn build_dual_action_trigger_local() -> Mesh {
    let mut body = Mesh::new();

    // 1) Ступица Ø17.4 × 7.20 мм с центральным отверстием Ø4.20 мм и 4× М2 на BCD Ø12.00 мм
    let mut hub = Mesh::new();
    hub.add_tube(0.0, 0.0, -3.60, 7.20, 17.40, 4.20, 40, Mat::IcDark);
    for k in 0..4 {
        let ang = (k as f32) * (PI * 0.5) + PI * 0.25;
        let hx = 6.0 * ang.cos();
        let hy = 6.0 * ang.sin();
        hub.add_tube(hx, hy, -3.66, 0.30, 3.70, 2.15, 18, Mat::MetalSilver);
        hub.add_tube(hx, hy, 3.36, 0.30, 3.70, 2.15, 18, Mat::MetalSilver);
    }
    hub.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
    body.merge_translated(&hub, 0.0, 0.0, 0.0);

    // Верхний секторный кулачок механического safety-упора (±30.0° = ±15.8 мм)
    let cam_slices = [
        ([-3.2, 7.8], [3.2, 7.8]),
        ([-2.8, 9.8], [2.8, 9.8]),
        ([-2.1, 11.5], [2.1, 11.5]),
    ];
    add_chamfered_strip_xz(&mut body, &cam_slices, 2.8, 0.7, Mat::OrangeM5);

    // 2) Скелетонизированная шейка Colt 2011 (задняя и передняя силовые стойки с облегчающим сквозным окном!)
    let rear_neck = [
        ([-6.6, -5.8], [-3.2, -5.8]),
        ([-7.9, -11.5], [-4.5, -11.5]),
        ([-9.3, -16.2], [-5.8, -16.2]),
        ([-10.4, -19.8], [-6.8, -19.8]),
    ];
    add_chamfered_strip_xz(&mut body, &rear_neck, 3.50, 0.90, Mat::IcDark);

    let front_neck = [
        ([2.5, -6.0], [5.8, -6.0]),
        ([3.2, -11.5], [6.6, -11.5]),
        ([3.9, -17.6], [7.5, -17.6]),
    ];
    add_chamfered_strip_xz(&mut body, &front_neck, 3.50, 0.90, Mat::IcDark);

    // 3) Горизонтальный мост-направляющая с П-образным пазом (ширина паза 5.70 мм) под ползун скобы тормоза 34
    let bridge_slices = [
        ([-9.6, -20.2], [-9.6, -18.35]),
        ([-1.5, -20.2], [-1.5, -18.35]),
        ([8.6, -20.2], [8.6, -18.35]),
    ];
    add_chamfered_strip_xz(&mut body, &bridge_slices, 4.20, 0.85, Mat::IcDark);

    // Боковые направляющие бортики П-паза (Y = -4.20..-2.85 и Y = +2.85..+4.20, z = -18.35..-16.10)
    for sy in [-1.0f32, 1.0f32] {
        let ya = (sy * 2.85).min(sy * 4.20);
        let yb = (sy * 2.85).max(sy * 4.20);
        body.add_box_bounds(-1.6, 8.6, ya, yb, -18.35, -16.10, Mat::IcDark);
        body.add_box_bounds(-1.6, 8.6, ya, yb, -16.45, -16.05, Mat::OrangeM5);
    }
    // Латунная резьбовая втулка M2.5 в центре направляющей (x = +3.6, z = -19.8..-18.3)
    body.add_tube(3.6, 0.0, -19.8, 1.50, 4.0, 2.5, 20, Mat::Gold);

    // 4) Вогнутая анатомическая спинка газа (13 сегментов дуги R_in = 15.0 мм вокруг центра пальца cx=+7.5, cz=-31.5)
    let cx_f = 7.5f32;
    let cz_f = -31.5f32;
    let n_arc = 13usize;
    let mut shoe_slices = Vec::with_capacity(n_arc + 1);
    for i in 0..=n_arc {
        let t = i as f32 / n_arc as f32;
        let deg = 139.0 + t * (217.0 - 139.0);
        let a = deg * (PI / 180.0);
        // Плавное скругление нижнего поддерживающего язычка на последних 15% дуги
        let tip_taper = if t > 0.85 { ((t - 0.85) / 0.15) * 1.1 } else { 0.0 };
        let r_in = 15.0 + tip_taper * 0.4;
        let r_out = 18.5 - tip_taper;
        let pin = [cx_f + r_in * a.cos(), cz_f + r_in * a.sin()];
        let pout = [cx_f + r_out * a.cos(), cz_f + r_out * a.sin()];
        shoe_slices.push((pin, pout));
    }
    add_chamfered_strip_xz(&mut body, &shoe_slices, 4.20, 1.30, Mat::IcDark);

    // 7 поперечных противоскользящих рифлей в стиле спортивного спуска Colt 2011
    for k in 0..7 {
        let deg = 154.0 + (k as f32) * 8.5;
        let a0 = (deg - 1.5) * (PI / 180.0);
        let a1 = (deg + 1.5) * (PI / 180.0);
        let rib = [
            ([cx_f + 14.55 * a0.cos(), cz_f + 14.55 * a0.sin()], [cx_f + 15.15 * a0.cos(), cz_f + 15.15 * a0.sin()]),
            ([cx_f + 14.55 * a1.cos(), cz_f + 14.55 * a1.sin()], [cx_f + 15.15 * a1.cos(), cz_f + 15.15 * a1.sin()]),
        ];
        add_chamfered_strip_xz(&mut body, &rib, 3.15, 0.25, Mat::OrangeM5);
    }

    body
}

/// Деталь 34: Съёмная регулируемая скоба тормоза в стиле FlySky Noble NB4+ (`проём пальца 13.5..19.5 мм`):
/// - верхний направляющий ползун (`ширина 5.50 мм`) без люфта скользит в П-пазу рычага газа `24`;
/// - реальный сквозной регулировочный паз **`2.70 × 6.80 мм`** под крепёжный винт **`М2.5`** (ход `6.0 мм`: `adjust_mm ∈ [-2.5..+3.5]`);
/// - серповидная эргономичная дуга тормоза (`R_in = 13.0 мм`, фаски `1.25×45°` по всем рёбрам) с J-образным нижним подхватом
///   и открытым просветом снизу (`5.6 мм`) для свободного входа пальца и независимой регулировки ширины проёма.
pub fn build_trigger_brake_bow_local(adjust_mm: f32) -> Mesh {
    let mut m = Mesh::new();
    let dx = adjust_mm.clamp(TRIG_BOW_ADJ_MIN_MM, TRIG_BOW_ADJ_MAX_MM);

    // 1) Направляющий ползун со сквозным пазом 2.70 × 6.80 мм (вокруг x_slot = 0.2..7.0 + dx, y_slot = -1.35..+1.35)
    let x0 = -1.2 + dx;
    let xs0 = 0.2 + dx;
    let xs1 = 7.0 + dx;
    let x1 = 9.4 + dx;

    // Нижняя направляющая шпонка (ширина 5.50 мм -> Y = -2.75..+2.75, z = -18.30..-16.05) вокруг сквозного паза!
    m.add_box_bounds(x0, x1, -2.75, -1.35, -18.30, -16.05, Mat::RedPlastic);
    m.add_box_bounds(x0, x1, 1.35, 2.75, -18.30, -16.05, Mat::RedPlastic);
    m.add_box_bounds(x0, xs0, -1.35, 1.35, -18.30, -16.05, Mat::RedPlastic);
    m.add_box_bounds(xs1, x1, -1.35, 1.35, -18.30, -16.05, Mat::RedPlastic);

    // Верхняя прижимная шляпка ползуна (ширина 8.20 мм -> Y = -4.10..+4.10, z = -16.05..-14.85) с цековкой паза
    m.add_box_bounds(x0, x1, -4.10, -1.35, -16.05, -14.85, Mat::RedPlastic);
    m.add_box_bounds(x0, x1, 1.35, 4.10, -16.05, -14.85, Mat::RedPlastic);
    m.add_box_bounds(x0, xs0, -1.35, 1.35, -16.05, -14.85, Mat::RedPlastic);
    m.add_box_bounds(xs1, x1, -1.35, 1.35, -16.05, -14.85, Mat::RedPlastic);

    // Шкала регулировки проёма (3 деления по 2 мм сверху ползуна)
    for tick in 0..3 {
        let tx = 1.6 + (tick as f32) * 2.0 + dx;
        m.add_box_bounds(tx - 0.2, tx + 0.2, 2.2, 3.8, -14.85, -14.68, Mat::OrangeM5);
    }

    // 2) Серповидная передняя дуга тормоза NB4+ (13 сегментов вокруг cx_b = -4.5 + dx, cz_b = -29.8, углы +52°..-54°)
    let cx_b = -4.5 + dx;
    let cz_b = -29.8f32;
    let n_arc = 13usize;
    let mut bow_slices = Vec::with_capacity(n_arc + 1);
    for i in 0..=n_arc {
        let t = i as f32 / n_arc as f32;
        let deg = 52.0 - t * (52.0 - (-54.0));
        let b = deg * (PI / 180.0);
        let tip_taper = if t > 0.84 { ((t - 0.84) / 0.16) * 1.1 } else { 0.0 };
        let r_in = 13.0 + tip_taper * 0.4;
        let r_out = 16.2 - tip_taper;
        let pin = [cx_b + r_in * b.cos(), cz_b + r_in * b.sin()];
        let pout = [cx_b + r_out * b.cos(), cz_b + r_out * b.sin()];
        bow_slices.push((pin, pout));
    }
    add_chamfered_strip_xz(&mut m, &bow_slices, 4.10, 1.25, Mat::RedPlastic);

    // 4 мягких тактильных ребра на внутренней контактной зоне тормоза (β = +18°..-18°)
    for k in 0..4 {
        let deg = 15.0 - (k as f32) * 10.0;
        let b0 = (deg + 1.4) * (PI / 180.0);
        let b1 = (deg - 1.4) * (PI / 180.0);
        let rib = [
            ([cx_b + 12.65 * b0.cos(), cz_b + 12.65 * b0.sin()], [cx_b + 13.15 * b0.cos(), cz_b + 13.15 * b0.sin()]),
            ([cx_b + 12.65 * b1.cos(), cz_b + 12.65 * b1.sin()], [cx_b + 13.15 * b1.cos(), cz_b + 13.15 * b1.sin()]),
        ];
        add_chamfered_strip_xz(&mut m, &rib, 2.95, 0.22, Mat::IcDark);
    }

    m
}

/// Деталь 35: Правая опорная фланцевая цапфа курка под разгрузочный шарикоподшипник `608ZZ` (`Ø22 × Ø8 × 7 мм`):
/// - печатается вертикально на плоском фланце `Ø16.50 × 0.70 мм` без поддержек (идеально круглая беговая шейка `Ø8.00 мм`!);
/// - крепится общими сквозными винтами **`4× М2` на `BCD Ø12.00 мм`** к правой грани ступицы рычага `24` (соосно ротору `2204`);
/// - упорный буртик `Ø10.80 × 0.60 мм` давит только во внутреннее кольцо `608ZZ`, а вал `Ø8.00 × 6.50 мм` с заходной фаской
///   входит в подшипник `608ZZ` правой половины корпуса, полностью снимая консольный изгиб с гимбала `2204`!
pub fn build_trigger_608zz_spindle_local() -> Mesh {
    let mut m = Mesh::new();
    // Фланец Ø16.50 × 0.70 мм с центральным каналом Ø3.10 мм и 4× М2 на Ø12.00 мм
    m.add_tube(0.0, 0.0, 0.0, 0.70, 16.50, 3.10, 40, Mat::OrangeM5);
    for k in 0..4 {
        let ang = (k as f32) * (PI * 0.5) + PI * 0.25;
        m.add_tube(
            6.0 * ang.cos(),
            6.0 * ang.sin(),
            0.55,
            0.22,
            3.70,
            2.15,
            18,
            Mat::MetalSilver,
        );
    }
    // Дистанционная ступенька Ø10.80 × 0.60 мм под внутреннюю обойму подшипника 608ZZ
    m.add_tube(0.0, 0.0, 0.70, 0.60, 10.80, 3.10, 36, Mat::OrangeM5);
    // Посадочная цапфа Ø8.00 × 6.50 мм внутрь 608ZZ + заходная фаска 0.50 × 45°
    m.add_tube(0.0, 0.0, 1.30, 6.50, 8.00, 3.10, 36, Mat::OrangeM5);
    m.add_frustum(0.0, 0.0, 7.80, 8.30, 4.00, 3.45, 36, Mat::OrangeM5);
    m
}

/// Компактная накладка-колесо `Ø56.0 мм` на внешний ротор `2805` (крепится 4× М2 сквозь фланец печатного вала `30`!).
pub fn build_steering_wheel_compact_56mm_local() -> Mesh {
    let mut m = Mesh::new();
    m.add_tube(0.0, 0.0, -17.3, 1.8, 53.2, 47.2, 56, Mat::PcbBlack);
    m.add_tube(0.0, 0.0, -15.5, 16.8, STEER_WHEEL_OD, 47.2, 56, Mat::PcbBlack);
    m.add_tube(0.0, 0.0, 1.3, 1.5, 53.2, 47.2, 56, Mat::PcbBlack);
    m.add_tube(0.0, 0.0, -15.5, 18.2, 47.2, 41.0, 56, Mat::IcDark);
    m.add_tube(0.0, 0.0, 2.0, 1.1, 47.4, 43.2, 56, Mat::OrangeM5);

    for i in 0..5 {
        let ang = -90.0 + (i as f32) * 72.0;
        let mut tab = Mesh::new();
        tab.add_box_bounds(26.8, 31.2, -2.1, 2.1, -10.5, 1.0, Mat::IcDark);
        tab.rotate_z_deg(ang, [0.0, 0.0, 0.0]);
        m.merge_translated(&tab, 0.0, 0.0, 0.0);
    }

    m.add_cylinder(0.0, 0.0, 0.0, 3.2, 20.0, 36, Mat::IcDark);
    m.add_tube(0.0, 0.0, 3.2, 1.0, 11.5, 4.5, 28, Mat::MetalSilver);
    for i in 0..8 {
        let ang = (i as f32) * 45.0;
        let mut spoke = Mesh::new();
        spoke.add_box_bounds(9.2, 21.2, -1.25, 1.25, 1.0, 3.1, Mat::MetalSilver);
        spoke.rotate_z_deg(ang, [0.0, 0.0, 0.0]);
        m.merge_translated(&spoke, 0.0, 0.0, 0.0);
    }
    m
}

/// 2-осевой мини-джойстик (`ALPS RKJXV / KY-023`) для сменной площадки скошенного основания.
pub fn build_mini_joystick_2axis_local() -> Mesh {
    let mut m = Mesh::new();
    m.add_box_bounds(-9.5, 9.5, -9.5, 9.5, -11.5, -9.9, Mat::PcbDarkGreen);
    m.add_box_bounds(-8.0, 8.0, -8.0, 8.0, -9.9, -0.5, Mat::MetalSteel);
    m.add_frustum(0.0, 0.0, -1.0, 3.2, 6.2, 3.5, 28, Mat::IcDark);
    m.add_cylinder(0.0, 0.0, 2.5, 5.5, 3.8, 24, Mat::PcbBlack);
    m.add_frustum(0.0, 0.0, 7.5, 10.8, 4.5, 7.8, 36, Mat::PcbBlack);
    m.add_tube(0.0, 0.0, 10.5, 1.6, 15.6, 12.2, 36, Mat::OrangeM5);
    m.add_cylinder(0.0, 0.0, 10.5, 1.1, 12.2, 32, Mat::IcDark);
    m
}

/// Обтекаемый передний кронштейн рулевого гимбала `2805` с посадочным окном под 8-угольную площадку энкодера `29`!
pub fn build_external_steering_bracket() -> Mesh {
    let mut m = Mesh::new();
    let nx = 14usize;
    let x_start = 20.0f32;
    let x_end = 76.0f32;
    for i in 0..nx {
        let xa = x_start + (x_end - x_start) * (i as f32 / nx as f32);
        let xb = x_start + (x_end - x_start) * ((i + 1) as f32 / nx as f32);
        let ring = |x: f32| -> [[f32; 3]; 6] {
            let u = ((x - 48.0) / 28.0).abs().clamp(0.0, 1.0);
            let hz = 13.5 - u * u * 4.5;
            let y_out = -36.5 + u * u * 3.8;
            let y_in = -28.0;
            [
                [x, y_in, STEER_AXIS_Z + hz],
                [x, y_out + 2.2, STEER_AXIS_Z + hz - 1.5],
                [x, y_out, STEER_AXIS_Z + hz * 0.55],
                [x, y_out, STEER_AXIS_Z - hz * 0.55],
                [x, y_out + 2.2, STEER_AXIS_Z - hz + 1.5],
                [x, y_in, STEER_AXIS_Z - hz],
            ]
        };
        let ra = ring(xa);
        let rb = ring(xb);
        for k in 0..5 {
            m.push_quad(ra[k], rb[k], rb[k + 1], ra[k + 1], Mat::IcDark);
        }
    }

    let mut cap = Mesh::new();
    cap.add_frustum(0.0, 0.0, 0.0, 5.5, 10.5, 8.2, 32, Mat::PcbBlack);
    cap.add_frustum(0.0, 0.0, 5.5, 7.0, 8.2, 5.0, 28, Mat::IcDark);
    cap.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    m.merge_translated(&cap, 21.0, -28.8, STEER_AXIS_Z);
    m.merge_translated(&cap, 75.0, -28.8, STEER_AXIS_Z);

    // Защитный кожух вокруг 8-угольной площадки энкодера MT6835 #1 (внутр. Ø34.5 мм, фланец на Y = -41.0 мм под статор 2805)
    let mut hub = Mesh::new();
    hub.add_tube(0.0, 0.0, 0.0, 11.5, 38.5, 34.4, 48, Mat::IcDark);
    hub.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    m.merge_translated(&hub, STEER_AXIS_X, -29.5, STEER_AXIS_Z);

    m
}

/// Сменная площадка на скошенной верхней крышке нижнего основания (`52 × 56 × 3.0 мм`, `4× М3`).
pub fn build_base_swappable_aux_plate_local() -> Mesh {
    let mut m = Mesh::new();
    let len = 52.0f32;
    let wid = 56.0f32;
    let t = 3.0f32;
    let holes = [
        Hole2D { x: 0.0, y: 14.5, d: 13.0 },
        Hole2D { x: -8.5, y: -14.5, d: 6.2 },
        Hole2D { x: 9.5, y: -14.5, d: 6.2 },
        Hole2D { x: -21.5, y: -23.5, d: 3.2 },
        Hole2D { x: 21.5, y: -23.5, d: 3.2 },
        Hole2D { x: -21.5, y: 23.5, d: 3.2 },
        Hole2D { x: 21.5, y: 23.5, d: 3.2 },
    ];
    m.add_pcb_with_holes(len, wid, 0.0, t, &holes, Mat::PcbBlack);
    m.add_box_bounds(-26.0, 26.0, -28.0, -26.7, t, t + 0.5, Mat::OrangeM5);
    m.add_box_bounds(-26.0, 26.0, 26.7, 28.0, t, t + 0.5, Mat::OrangeM5);
    m
}

pub fn build_base_swappable_aux_plate_world() -> Mesh {
    let mut p = build_base_swappable_aux_plate_local();
    p.rotate_y_deg(BASE_SLOPE_DEG, [0.0, 0.0, 0.0]);
    let (_, _, zc) = base_profile_at_x(47.0);
    let mut m = Mesh::new();
    m.merge_translated(&p, 47.0, 0.0, zc - 1.2);
    m
}

fn add_lofted_grip_half(m: &mut Mesh, side: f32) {
    let nz = 24usize;
    let ch = 4.8f32;

    let half_ring = |z: f32, inset: f32| -> [[f32; 3]; 5] {
        let (xb, xf, yh) = grip_x_bounds_at(z);
        let xb_i = xb + inset;
        let xf_i = xf - inset;
        let yh_i = (yh - inset).max(2.0);
        let c = (ch - inset * 0.45).max(1.0);
        let s = if side > 0.0 { 1.0 } else { -1.0 };
        [
            [xb_i, 0.0, z],
            [xb_i + c, s * yh_i, z],
            [xf_i - c, s * yh_i, z],
            [xf_i, s * (yh_i - c).max(0.5), z],
            [xf_i, 0.0, z],
        ]
    };

    for iz in 0..nz {
        let za = GRIP_Z_MIN + (GRIP_Z_MAX - GRIP_Z_MIN) * (iz as f32 / nz as f32);
        let zb = GRIP_Z_MIN + (GRIP_Z_MAX - GRIP_Z_MIN) * ((iz + 1) as f32 / nz as f32);
        let out_a = half_ring(za, 0.0);
        let out_b = half_ring(zb, 0.0);
        let in_a = half_ring(za, GRIP_WALL_T);
        let in_b = half_ring(zb, GRIP_WALL_T);

        for k in 0..4 {
            if side > 0.0 {
                m.push_quad(out_a[k], out_b[k], out_b[k + 1], out_a[k + 1], Mat::IcDark);
                m.push_quad(in_a[k + 1], in_b[k + 1], in_b[k], in_a[k], Mat::IcDark);
            } else {
                m.push_quad(out_a[k + 1], out_b[k + 1], out_b[k], out_a[k], Mat::IcDark);
                m.push_quad(in_a[k], in_b[k], in_b[k + 1], in_a[k + 1], Mat::IcDark);
            }
        }
        if side > 0.0 {
            m.push_quad(in_a[0], in_b[0], out_b[0], out_a[0], Mat::PcbBlack);
            m.push_quad(out_a[4], out_b[4], in_b[4], in_a[4], Mat::PcbBlack);
        } else {
            m.push_quad(out_a[0], out_b[0], in_b[0], in_a[0], Mat::PcbBlack);
            m.push_quad(in_a[4], in_b[4], out_b[4], out_a[4], Mat::PcbBlack);
        }
    }

    let s = if side > 0.0 { 1.0 } else { -1.0 };
    for rib in 0..7 {
        let z_r0 = 48.0 + (rib as f32) * 8.6;
        let z_r1 = z_r0 + 5.5;
        let (_, _, yh0) = grip_x_bounds_at(z_r0);
        let (_, _, yh1) = grip_x_bounds_at(z_r1);
        let xc0 = grip_center_x(z_r0);
        let xc1 = grip_center_x(z_r1);
        let y0a = s * (yh0 + 0.55);
        let y1a = s * (yh1 + 0.55);
        let p0 = [xc0 - 12.8, y0a, z_r0];
        let p1 = [xc0 + 12.8, y0a, z_r0];
        let p2 = [xc1 + 12.8, y1a, z_r1];
        let p3 = [xc1 - 12.8, y1a, z_r1];
        if side > 0.0 {
            m.push_quad(p0, p3, p2, p1, Mat::OrangeM5);
        } else {
            m.push_quad(p0, p1, p2, p3, Mat::OrangeM5);
        }
    }
}

pub fn build_colt2011_battery_base_half(side: f32) -> Mesh {
    let mut m = Mesh::new();
    let s = if side > 0.0 { 1.0f32 } else { -1.0f32 };
    let nx = 24usize;

    let side_contour = |x: f32, inset: f32| -> [[f32; 3]; 5] {
        let (y_bot, y_top, z_top) = base_profile_at_x(x);
        let yb = (y_bot - inset).max(4.0);
        let yt = (y_top - inset).max(4.0);
        let zb = inset;
        let zt = (z_top - inset).max(zb + 3.0);
        [
            [x, 0.0, zb],
            [x, s * (yb - 3.2).max(2.0), zb],
            [x, s * yb, zb + 3.2],
            [x, s * yt, (zt - 3.0).max(zb + 3.5)],
            [x, s * (yt - 3.4).max(2.0), zt],
        ]
    };

    for ix in 0..nx {
        let xa = BASE_X0 + (BASE_X1 - BASE_X0) * (ix as f32 / nx as f32);
        let xb = BASE_X0 + (BASE_X1 - BASE_X0) * ((ix + 1) as f32 / nx as f32);
        let xm = 0.5 * (xa + xb);
        let oa = side_contour(xa, 0.0);
        let ob = side_contour(xb, 0.0);
        let ia = side_contour(xa, WALL_T);
        let ib = side_contour(xb, WALL_T);

        for k in 0..4 {
            if side > 0.0 {
                m.push_quad(oa[k], ob[k], ob[k + 1], oa[k + 1], Mat::IcDark);
                m.push_quad(ia[k + 1], ib[k + 1], ib[k], ia[k], Mat::IcDark);
            } else {
                m.push_quad(oa[k + 1], ob[k + 1], ob[k], oa[k], Mat::IcDark);
                m.push_quad(ia[k], ib[k], ib[k + 1], ia[k + 1], Mat::IcDark);
            }
        }

        let y_inner_edge = if (-46.0..=10.0).contains(&xm) {
            16.5
        } else if (21.0..=73.0).contains(&xm) {
            28.0
        } else {
            0.0
        };
        let top_y_out_a = oa[4][1].abs();
        let top_y_out_b = ob[4][1].abs();
        if top_y_out_a > y_inner_edge + 0.4 && top_y_out_b > y_inner_edge + 0.4 {
            let p_oa = oa[4];
            let p_ob = ob[4];
            let p_ia = [xa, s * y_inner_edge, oa[4][2]];
            let p_ib = [xb, s * y_inner_edge, ob[4][2]];
            let u_oa = ia[4];
            let u_ob = ib[4];
            let u_ia = [xa, s * y_inner_edge, ia[4][2]];
            let u_ib = [xb, s * y_inner_edge, ib[4][2]];
            if side > 0.0 {
                m.push_quad(p_ia, p_ib, p_ob, p_oa, Mat::IcDark);
                m.push_quad(u_oa, u_ob, u_ib, u_ia, Mat::IcDark);
            } else {
                m.push_quad(p_oa, p_ob, p_ib, p_ia, Mat::IcDark);
                m.push_quad(u_ia, u_ib, u_ob, u_oa, Mat::IcDark);
            }
        }
    }

    let front_o = side_contour(BASE_X1, 0.0);
    for k in 1..4 {
        let a = [BASE_X1, 0.0, front_o[k][2]];
        let b = [BASE_X1, 0.0, front_o[k + 1][2]];
        if side > 0.0 {
            m.push_quad(a, front_o[k], front_o[k + 1], b, Mat::IcDark);
        } else {
            m.push_quad(front_o[k], a, b, front_o[k + 1], Mat::IcDark);
        }
    }

    if side > 0.0 {
        m.add_box_bounds(BASE_X0, BASE_X0 + WALL_T, 0.0, 10.0, WALL_T, BASE_Z_REAR - 2.0, Mat::IcDark);
        m.add_box_bounds(BASE_X0, BASE_X0 + WALL_T, 22.0, 31.0, WALL_T, BASE_Z_REAR - 2.0, Mat::IcDark);
        m.add_box_bounds(BASE_X0, BASE_X0 + WALL_T, 10.0, 22.0, 11.2, BASE_Z_REAR - 2.0, Mat::IcDark);
        m.add_box_bounds(BASE_X0, BASE_X0 + WALL_T, 10.0, 22.0, WALL_T, 4.0, Mat::IcDark);
    } else {
        m.add_box_bounds(BASE_X0, BASE_X0 + WALL_T, -3.4, 0.0, WALL_T, BASE_Z_REAR - 2.0, Mat::IcDark);
        m.add_box_bounds(BASE_X0, BASE_X0 + WALL_T, -31.0, -24.6, WALL_T, BASE_Z_REAR - 2.0, Mat::IcDark);
        m.add_box_bounds(BASE_X0, BASE_X0 + WALL_T, -24.6, -3.4, 24.5, BASE_Z_REAR - 2.0, Mat::IcDark);
        m.add_box_bounds(BASE_X0, BASE_X0 + WALL_T, -24.6, -3.4, WALL_T, 9.5, Mat::IcDark);
    }

    let (yb_m0, yt_m0, _) = base_profile_at_x(-42.0);
    let (yb_m1, yt_m1, _) = base_profile_at_x(46.0);
    let ym0 = s * (0.68 * yb_m0 + 0.32 * yt_m0 + 0.45);
    let ym1 = s * (0.68 * yb_m1 + 0.32 * yt_m1 + 0.45);
    let s0 = [-42.0, ym0, 8.0];
    let s1 = [46.0, ym1, 7.2];
    let s2 = [46.0, ym1, 10.4];
    let s3 = [-42.0, ym0, 11.4];
    if side > 0.0 {
        m.push_quad(s0, s3, s2, s1, Mat::MetalSilver);
    } else {
        m.push_quad(s0, s1, s2, s3, Mat::MetalSilver);
    }

    m
}

pub fn build_colt2011_battery_base() -> Mesh {
    let mut m = build_colt2011_battery_base_half(1.0);
    m.merge_translated(&build_colt2011_battery_base_half(-1.0), 0.0, 0.0, 0.0);
    m
}

pub fn build_colt2011_half_shell(side: f32) -> Mesh {
    let mut m = Mesh::new();
    let s = if side > 0.0 { 1.0f32 } else { -1.0f32 };
    add_lofted_grip_half(&mut m, side);

    // Скошенная тактическая защитная скоба Colt 2011 (9 сегментов с продольными фасками 1.6×45° и высоким подрезом рукоятки)
    let guard_pts: &[(f32, f32)] = &[
        (18.5, 102.5),
        (26.5, 99.2),
        (52.0, 99.0),
        (88.0, 99.0),
        (95.5, 101.0),
        (100.5, 105.5),
        (104.0, 113.0),
        (105.8, 123.0),
        (106.5, UPPER_Z0 + 1.5),
    ];
    let build_guard_half_ring = |(gx, gz): (f32, f32), (nx_g, nz_g): (f32, f32)| -> ([[f32; 3]; 6], [f32; 3]) {
        let gl = (nx_g * nx_g + nz_g * nz_g).sqrt().max(0.5);
        let ux = nx_g / gl;
        let uz = nz_g / gl;
        let p_in = [gx + nx_g, gz + nz_g];
        let center = [gx + 0.5 * nx_g, s * 3.6, gz + 0.5 * nz_g];
        let ring = [
            [gx, 0.0, gz],
            [gx, s * 5.9, gz],
            [gx + ux * 1.4, s * 7.5, gz + uz * 1.4],
            [p_in[0] - ux * 1.4, s * 7.5, p_in[1] - uz * 1.4],
            [p_in[0], s * 5.9, p_in[1]],
            [p_in[0], 0.0, p_in[1]],
        ];
        (ring, center)
    };
    let mut guard_normals = Vec::with_capacity(guard_pts.len());
    for i in 0..guard_pts.len() {
        let i0 = i.saturating_sub(1);
        let i1 = (i + 1).min(guard_pts.len() - 1);
        let dx = guard_pts[i1].0 - guard_pts[i0].0;
        let dz = guard_pts[i1].1 - guard_pts[i0].1;
        let l = (dx * dx + dz * dz).sqrt().max(1.0);
        guard_normals.push((-dz / l * 4.5, dx / l * 4.5));
    }
    for i in 0..(guard_pts.len() - 1) {
        let (ra, ca) = build_guard_half_ring(guard_pts[i], guard_normals[i]);
        let (rb, cb) = build_guard_half_ring(guard_pts[i + 1], guard_normals[i + 1]);
        let cmid = [
            0.5 * (ca[0] + cb[0]),
            0.5 * (ca[1] + cb[1]),
            0.5 * (ca[2] + cb[2]),
        ];
        for k in 0..6 {
            let kn = (k + 1) % 6;
            let fmid = [
                0.25 * (ra[k][0] + ra[kn][0] + rb[kn][0] + rb[k][0]),
                0.25 * (ra[k][1] + ra[kn][1] + rb[kn][1] + rb[k][1]),
                0.25 * (ra[k][2] + ra[kn][2] + rb[kn][2] + rb[k][2]),
            ];
            let out = if k == 5 {
                [0.0, -s, 0.0]
            } else {
                [fmid[0] - cmid[0], fmid[1] - cmid[1], fmid[2] - cmid[2]]
            };
            push_oriented_quad(&mut m, ra[k], rb[k], rb[kn], ra[kn], out, Mat::IcDark);
        }
    }

    let nx = 34usize;
    let upper_side = |x: f32, inset: f32| -> [[f32; 3]; 6] {
        let (yh_raw, zb_raw, zt_raw) = upper_profile_at_x(x);
        let yh = (yh_raw - inset).max(6.0);
        let zb = zb_raw + inset;
        let zt = (zt_raw - inset).max(zb + 10.0);
        let ch = (6.0 - inset * 0.35).max(2.0);
        [
            [x, s * (yh - ch), zb],
            [x, s * (yh - ch * 0.35), zb + ch * 0.35],
            [x, s * yh, zb + ch],
            [x, s * yh, zt - ch],
            [x, s * (yh - ch * 0.35), zt - ch * 0.35],
            [x, s * (yh - ch), zt],
        ]
    };

    for ix in 0..nx {
        let xa = UPPER_X0 + (UPPER_X1 - UPPER_X0) * (ix as f32 / nx as f32);
        let xb = UPPER_X0 + (UPPER_X1 - UPPER_X0) * ((ix + 1) as f32 / nx as f32);
        let xm = 0.5 * (xa + xb);
        let oa = upper_side(xa, 0.0);
        let ob = upper_side(xb, 0.0);
        let ia = upper_side(xa, WALL_T);
        let ib = upper_side(xb, WALL_T);

        for k in 0..5 {
            if side > 0.0 {
                m.push_quad(oa[k], ob[k], ob[k + 1], oa[k + 1], Mat::IcDark);
                m.push_quad(ia[k + 1], ib[k + 1], ib[k], ia[k], Mat::IcDark);
            } else {
                m.push_quad(oa[k + 1], ob[k + 1], ob[k], oa[k], Mat::IcDark);
                m.push_quad(ia[k], ib[k], ib[k + 1], ia[k + 1], Mat::IcDark);
            }
        }

        let bot_y_in = if (-14.0..=22.0).contains(&xm) {
            18.0
        } else if (22.0..=86.0).contains(&xm) {
            6.0
        } else {
            0.0
        };
        if oa[0][1].abs() > bot_y_in + 0.3 && ob[0][1].abs() > bot_y_in + 0.3 {
            let p0 = [xa, s * bot_y_in, oa[0][2]];
            let p1 = [xb, s * bot_y_in, ob[0][2]];
            let u0 = [xa, s * bot_y_in, ia[0][2]];
            let u1 = [xb, s * bot_y_in, ib[0][2]];
            if side > 0.0 {
                m.push_quad(oa[0], ob[0], p1, p0, Mat::IcDark);
                m.push_quad(u0, u1, ib[0], ia[0], Mat::IcDark);
            } else {
                m.push_quad(p0, p1, ob[0], oa[0], Mat::IcDark);
                m.push_quad(ia[0], ib[0], u1, u0, Mat::IcDark);
            }
        }

        let dx_m5 = (xm - M5DIAL_HORIZ_X).abs();
        let dx_sw = (xm - PERM_TOGGLE_X).abs();
        if dx_m5 < 22.5 {
            let y_hole = (22.5f32 * 22.5 - dx_m5 * dx_m5).sqrt();
            if oa[5][1].abs() > y_hole + 0.25 && ob[5][1].abs() > y_hole + 0.25 {
                let p0 = [xa, s * y_hole, oa[5][2]];
                let p1 = [xb, s * y_hole, ob[5][2]];
                let u0 = [xa, s * y_hole, ia[5][2]];
                let u1 = [xb, s * y_hole, ib[5][2]];
                if side > 0.0 {
                    m.push_quad(p0, p1, ob[5], oa[5], Mat::IcDark);
                    m.push_quad(ia[5], ib[5], u1, u0, Mat::IcDark);
                } else {
                    m.push_quad(oa[5], ob[5], p1, p0, Mat::IcDark);
                    m.push_quad(u0, u1, ib[5], ia[5], Mat::IcDark);
                }
            }
        } else if dx_sw < 3.2 {
            let y_in_a = PERM_TOGGLE_Y - 3.1;
            let y_in_b = PERM_TOGGLE_Y + 3.1;
            for &(ya_s, yb_s) in &[(0.0f32, y_in_a), (y_in_b, oa[5][1].abs().min(ob[5][1].abs()))] {
                if yb_s > ya_s + 0.25 {
                    let p0 = [xa, s * ya_s, oa[5][2]];
                    let p1 = [xb, s * ya_s, ob[5][2]];
                    let q1 = [xb, s * yb_s, ob[5][2]];
                    let q0 = [xa, s * yb_s, oa[5][2]];
                    let u0 = [xa, s * ya_s, ia[5][2]];
                    let u1 = [xb, s * ya_s, ib[5][2]];
                    let v1 = [xb, s * yb_s, ib[5][2]];
                    let v0 = [xa, s * yb_s, ia[5][2]];
                    if side > 0.0 {
                        m.push_quad(p0, p1, q1, q0, Mat::IcDark);
                        m.push_quad(v0, v1, u1, u0, Mat::IcDark);
                    } else {
                        m.push_quad(q0, q1, p1, p0, Mat::IcDark);
                        m.push_quad(u0, u1, v1, v0, Mat::IcDark);
                    }
                }
            }
        } else {
            let p0 = [xa, 0.0, oa[5][2]];
            let p1 = [xb, 0.0, ob[5][2]];
            let u0 = [xa, 0.0, ia[5][2]];
            let u1 = [xb, 0.0, ib[5][2]];
            if side > 0.0 {
                m.push_quad(p0, p1, ob[5], oa[5], Mat::IcDark);
                m.push_quad(ia[5], ib[5], u1, u0, Mat::IcDark);
            } else {
                m.push_quad(oa[5], ob[5], p1, p0, Mat::IcDark);
                m.push_quad(u0, u1, ib[5], ia[5], Mat::IcDark);
            }
        }
    }

    for &end_x in &[UPPER_X0, UPPER_X1] {
        let eo = upper_side(end_x, 0.0);
        let front_face = end_x > 0.0;
        for k in 0..5 {
            let c0 = [end_x, 0.0, eo[k][2]];
            let c1 = [end_x, 0.0, eo[k + 1][2]];
            if (side > 0.0) == front_face {
                m.push_quad(c0, eo[k], eo[k + 1], c1, Mat::IcDark);
            } else {
                m.push_quad(eo[k], c0, c1, eo[k + 1], Mat::IcDark);
            }
        }
    }

    // Демпфированные механические safety-упоры хода курка (±30.0° = ±15.8 мм) над ступицей курка в обеих половинах
    for stop_sign in [-1.0f32, 1.0f32] {
        let sx = TRIG_PIVOT_X + stop_sign * 9.77;
        let sz = TRIG_PIVOT_Z + 8.95;
        let mut pin = Mesh::new();
        // Жёсткий стержень Ø2.6 мм + упругое демпферное кольцо Ø4.4 мм (силикон/резина O-ring)
        pin.add_cylinder(0.0, 0.0, 0.35, 3.30, 2.6, 20, Mat::PcbBlack);
        pin.add_tube(0.0, 0.0, 0.55, 2.50, 4.4, 2.6, 24, Mat::OrangeM5);
        if side > 0.0 {
            pin.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
            m.merge_translated(&pin, sx, 0.0, sz);
            // Опорная косынка к своду левой половины корпуса
            m.add_box_bounds(sx - 1.5, sx + 1.5, 3.1, 6.2, sz - 1.3, sz + 7.5, Mat::PcbBlack);
        } else {
            pin.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
            m.merge_translated(&pin, sx, 0.0, sz);
            m.add_box_bounds(sx - 1.5, sx + 1.5, -6.2, -3.1, sz - 1.3, sz + 6.5, Mat::PcbBlack);
        }
    }

    if side > 0.0 {
        // Опорный полуфланец статора 2204 в левой половине корпуса (стыкуется с 8-угольной площадкой 31 на Y = +17.8 мм)
        let mut mount_2204 = Mesh::new();
        mount_2204.add_tube(0.0, 0.0, 0.0, 2.4, 31.0, 26.0, 32, Mat::PcbBlack);
        mount_2204.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
        m.merge_translated(&mount_2204, TRIG_PIVOT_X, 17.8, TRIG_PIVOT_Z);

        for (bx, bz) in [
            (-36.0, 145.0),
            (0.0, 178.0),
            (108.0, 168.0),
            (108.0, 143.0),
            (18.0, 120.0),
        ] {
            let mut boss = Mesh::new();
            boss.add_tube(0.0, 0.0, 0.0, 12.0, 5.6, 3.0, 16, Mat::PcbBlack);
            boss.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
            m.merge_translated(&boss, bx, 0.0, bz);
        }
    } else {
        // Соосное посадочное гнездо правого опорного подшипника 608ZZ (Ø22.20 × 7.10 мм + упорный буртик Ø18.60 мм)
        // Разгружает ротор гимбала 2204 и магнитный вал 6×2 мм от любых консольных перекосов курка!
        let mut cup_608 = Mesh::new();
        cup_608.add_tube(0.0, 0.0, 0.0, 7.10, 26.0, 22.20, 44, Mat::PcbBlack);
        cup_608.add_tube(0.0, 0.0, 7.10, 1.40, 26.0, 18.60, 44, Mat::PcbBlack);
        cup_608.rotate_x_deg(90.0, [0.0, 0.0, 0.0]); // простирается по Y = -4.90 .. -13.40 мм
        m.merge_translated(&cup_608, TRIG_PIVOT_X, -4.90, TRIG_PIVOT_Z);
        // Две силовые распорки от стакана подшипника 608ZZ к правому внутреннему борту верхнего ресивера
        m.add_box_bounds(
            TRIG_PIVOT_X - 2.0,
            TRIG_PIVOT_X + 2.0,
            -26.8,
            -12.5,
            TRIG_PIVOT_Z + 9.2,
            TRIG_PIVOT_Z + 12.6,
            Mat::PcbBlack,
        );
        m.add_box_bounds(
            TRIG_PIVOT_X - 2.0,
            TRIG_PIVOT_X + 2.0,
            -26.8,
            -12.5,
            TRIG_PIVOT_Z - 12.6,
            TRIG_PIVOT_Z - 9.2,
            Mat::PcbBlack,
        );
    }

    m
}

pub fn build_packaged_components(trigger_travel_mm: f32) -> Vec<PlacedItem> {
    build_packaged_components_with_bow(trigger_travel_mm, 0.0)
}

pub fn build_packaged_components_with_bow(
    trigger_travel_mm: f32,
    bow_adjust_mm: f32,
) -> Vec<PlacedItem> {
    let mut items = Vec::new();

    // 1. Банка #1 `26650` внутри рукоятки Colt 2011 (18°)
    let mut cell_grip = build_cell_26650();
    cell_grip.rotate_y_deg(GRIP_TILT_DEG, [0.0, 0.0, 0.0]);
    let mut cell_grip_w = Mesh::new();
    cell_grip_w.merge_translated(&cell_grip, -22.1, 0.0, 42.0);
    items.push(PlacedItem {
        name: "cell_26650_in_grip",
        check_collision: true,
        mesh: cell_grip_w,
    });

    // 2. Широкое скошенное основание (82 мм): поперечная банка #2 `26650` + BMS + CD74HC4067 + ЗУ + INA226 + KCD1
    let mut cell_base = build_cell_26650();
    cell_base.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    let mut cell_base_w = Mesh::new();
    cell_base_w.merge_translated(&cell_base, -4.0, 32.6, 16.6);
    items.push(PlacedItem {
        name: "cell_26650_perpendicular_base",
        check_collision: true,
        mesh: cell_base_w,
    });

    let mut bms = build_bms_2s_blue();
    bms.rotate_z_deg(90.0, [0.0, 0.0, 0.0]);
    let mut bms_w = Mesh::new();
    bms_w.merge_translated(&bms, 22.0, 0.0, 3.2);
    items.push(PlacedItem {
        name: "bms_2s_20a_blue",
        check_collision: true,
        mesh: bms_w,
    });

    let mut mux = build_cd74hc4067();
    mux.rotate_z_deg(90.0, [0.0, 0.0, 0.0]);
    let mut mux_w = Mesh::new();
    mux_w.merge_translated(&mux, 22.5, 0.0, 12.0);
    items.push(PlacedItem {
        name: "cd74hc4067_mux_in_base",
        check_collision: true,
        mesh: mux_w,
    });

    let mut lx = build_lx_usc_v2();
    lx.rotate_z_deg(180.0, [0.0, 0.0, 0.0]);
    let mut lx_w = Mesh::new();
    lx_w.merge_translated(&lx, -43.5, 16.0, 4.0);
    items.push(PlacedItem {
        name: "lx_usc_v2_charger",
        check_collision: true,
        mesh: lx_w,
    });

    let mut ina = Mesh::new();
    ina.merge_translated(&build_ina226(), -38.0, 16.0, 17.5);
    items.push(PlacedItem {
        name: "ina226_sensor",
        check_collision: true,
        mesh: ina,
    });

    let mut kcd = build_rocker_kcd1();
    kcd.rotate_z_deg(90.0, [0.0, 0.0, 0.0]);
    kcd.rotate_y_deg(-90.0, [0.0, 0.0, 21.0]);
    let mut kcd_w = Mesh::new();
    kcd_w.merge_translated(&kcd, -60.0, -14.0, -3.8);
    items.push(PlacedItem {
        name: "kcd1_power_switch",
        check_collision: true,
        mesh: kcd_w,
    });

    let mut joy = build_mini_joystick_2axis_local();
    joy.rotate_y_deg(BASE_SLOPE_DEG, [0.0, 0.0, 0.0]);
    let (_, _, z_joy) = base_profile_at_x(47.0);
    let mut joy_w = Mesh::new();
    joy_w.merge_translated(&joy, 47.0, 14.5, z_joy + 1.5);
    items.push(PlacedItem {
        name: "base_mini_joystick_2axis",
        check_collision: true,
        mesh: joy_w,
    });

    for (b_idx, bx) in [41.5f32, 57.5].into_iter().enumerate() {
        let bsw = build_toggle_mts102();
        let mut bsw_local = Mesh::new();
        bsw_local.merge_translated(&bsw, 0.0, 0.0, -15.4);
        bsw_local.rotate_y_deg(BASE_SLOPE_DEG, [0.0, 0.0, 0.0]);
        let (_, _, z_sw) = base_profile_at_x(bx);
        let mut bsw_w = Mesh::new();
        bsw_w.merge_translated(&bsw_local, bx, -14.5, z_sw - 2.0);
        items.push(PlacedItem {
            name: if b_idx == 0 {
                "base_toggle_aux1"
            } else {
                "base_toggle_aux2"
            },
            check_collision: true,
            mesh: bsw_w,
        });
    }

    // =========================================================================
    // 3. РУЛЕВОЙ УЗЕЛ `2805` + 8-УГОЛЬНАЯ ПЛОЩАДКА + ПЕЧАТНЫЙ ВАЛ С МАГНИТОМ 6×2 + MT6835 #1
    // =========================================================================
    let mut enc1 = build_mt6835_pcb_only();
    enc1.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    let mut enc1_w = Mesh::new();
    // Тыльная сторона платы Y = -31.15, посадочная плоскость к стойкам = -32.75, торец чипа MT6835 = -33.85 мм
    enc1_w.merge_translated(&enc1, STEER_AXIS_X, -31.15, STEER_AXIS_Z);
    items.push(PlacedItem {
        name: "mt6835_steer_pcb",
        check_collision: true,
        mesh: enc1_w,
    });

    let mut oct1 = build_oct_encoder_mount_2805_local();
    oct1.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
    let mut oct1_w = Mesh::new();
    // База 8-угольника Y = -41.00..-38.20 (4× М2.5 в статор 2805), 4 стойки с выносом Y = -38.20..-32.80 мм!
    oct1_w.merge_translated(&oct1, STEER_AXIS_X, -41.00, STEER_AXIS_Z);
    items.push(PlacedItem {
        name: "oct_encoder_mount_2805",
        check_collision: true,
        mesh: oct1_w,
    });

    let mut m2805 = build_motor_2805();
    m2805.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    let mut m2805_w = Mesh::new();
    // Статор на Y = -41.10 мм, внешний ротор на Y = -55.30 мм
    m2805_w.merge_translated(&m2805, STEER_AXIS_X, -41.10, STEER_AXIS_Z);
    items.push(PlacedItem {
        name: "motor_2805_external",
        check_collision: true,
        mesh: m2805_w,
    });

    let mut shaft1 = build_printed_magnet_shaft_2805_local();
    shaft1.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
    let mut shaft1_w = Mesh::new();
    // Фланец к ротору Y = -57.50..-55.30, вал Ø5.20 сквозь 2805, торец магнита 6×2 на Y = -34.95 мм (зазор 1.10 мм до чипа!)
    shaft1_w.merge_translated(&shaft1, STEER_AXIS_X, -55.30, STEER_AXIS_Z);
    items.push(PlacedItem {
        name: "printed_magnet_shaft_2805",
        check_collision: false, // проверяется отдельным тестом соосности и зазора!
        mesh: shaft1_w,
    });

    let mut wheel = build_steering_wheel_compact_56mm_local();
    wheel.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    let mut wheel_w = Mesh::new();
    wheel_w.merge_translated(&wheel, STEER_AXIS_X, -57.55, STEER_AXIS_Z);
    items.push(PlacedItem {
        name: "steering_wheel_compact_56mm",
        check_collision: false,
        mesh: wheel_w,
    });

    // =========================================================================
    // 4. ДВУХОПОРНЫЙ УЗЕЛ КУРКА И РЕГУЛИРУЕМОЙ СКОБЫ ГАЗА/ТОРМОЗА (`608ZZ` + `2204` + `MT6835 #2`)
    // =========================================================================
    let clamped_mm = trigger_travel_mm.clamp(-TRIG_MAX_TRAVEL_MM, TRIG_MAX_TRAVEL_MM);
    let trig_deg = (clamped_mm / TRIG_RADIUS_MM).asin() * (180.0 / PI);

    let mut trig = build_dual_action_trigger_local();
    // Крепёжный винт М2.5×6 фиксации скобы тормоза (сидит в резьбовой втулке рычага на x = +3.6 мм)
    trig.add_cylinder(3.6, 0.0, -18.3, 3.45, 2.5, 18, Mat::MetalSilver);
    trig.add_cylinder(3.6, 0.0, -14.85, 1.55, 4.4, 20, Mat::MetalSilver);
    trig.rotate_y_deg(trig_deg, [0.0, 0.0, 0.0]);
    let mut trig_w = Mesh::new();
    trig_w.merge_translated(&trig, TRIG_PIVOT_X, 0.0, TRIG_PIVOT_Z);
    items.push(PlacedItem {
        name: "dual_action_trigger",
        check_collision: true,
        mesh: trig_w,
    });

    let mut bow = build_trigger_brake_bow_local(bow_adjust_mm);
    bow.rotate_y_deg(trig_deg, [0.0, 0.0, 0.0]);
    let mut bow_w = Mesh::new();
    bow_w.merge_translated(&bow, TRIG_PIVOT_X, 0.0, TRIG_PIVOT_Z);
    items.push(PlacedItem {
        name: "trigger_brake_bow",
        check_collision: true,
        mesh: bow_w,
    });

    let mut spindle = build_trigger_608zz_spindle_local();
    spindle.rotate_x_deg(90.0, [0.0, 0.0, 0.0]); // фланец на Y = -3.65..-4.35, цапфа Ø8.0 на Y = -4.95..-11.95
    spindle.rotate_y_deg(trig_deg, [0.0, 0.0, 0.0]);
    let mut spindle_w = Mesh::new();
    spindle_w.merge_translated(&spindle, TRIG_PIVOT_X, -3.65, TRIG_PIVOT_Z);
    items.push(PlacedItem {
        name: "trigger_608zz_spindle",
        check_collision: false, // проверяется отдельным тестом соосности с 608ZZ и отсутствия внешних коллизий
        mesh: spindle_w,
    });

    let mut brg_trig = build_bearing_608zz();
    brg_trig.rotate_x_deg(90.0, [0.0, 0.0, 0.0]); // Y = -4.95..-11.95 мм в гнезде правой половины корпуса!
    let mut brg_trig_w = Mesh::new();
    brg_trig_w.merge_translated(&brg_trig, TRIG_PIVOT_X, -4.95, TRIG_PIVOT_Z);
    items.push(PlacedItem {
        name: "bearing_608zz_trigger",
        check_collision: true,
        mesh: brg_trig_w,
    });

    let mut shaft2 = build_printed_magnet_shaft_2204_local();
    shaft2.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
    shaft2.rotate_y_deg(trig_deg, [0.0, 0.0, 0.0]);
    let mut shaft2_w = Mesh::new();
    // Фланец Y = +3.65..+4.45 между ступицей курка и ротором 2204, вал Ø3.20 сквозь 2204, магнит 6×2 на Y = +22.90 мм!
    shaft2_w.merge_translated(&shaft2, TRIG_PIVOT_X, 4.45, TRIG_PIVOT_Z);
    items.push(PlacedItem {
        name: "printed_magnet_shaft_2204",
        check_collision: false,
        mesh: shaft2_w,
    });

    let mut m2204 = build_motor_2204();
    m2204.rotate_x_deg(90.0, [0.0, 0.0, 0.0]); // ротор на Y = +4.50 (к курку!), статор на Y = +17.80 (к 8-угольнику!)
    let mut m2204_w = Mesh::new();
    m2204_w.merge_translated(&m2204, TRIG_PIVOT_X, 17.80, TRIG_PIVOT_Z);
    items.push(PlacedItem {
        name: "motor_2204_throttle",
        check_collision: true,
        mesh: m2204_w,
    });

    let mut oct2 = build_oct_encoder_mount_2204_local();
    oct2.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
    let mut oct2_w = Mesh::new();
    // База 8-угольника Y = +17.90..+20.50 (4× М2 в статор 2204), 4 выносные стойки Y = +20.50..+25.10 мм!
    oct2_w.merge_translated(&oct2, TRIG_PIVOT_X, 17.90, TRIG_PIVOT_Z);
    items.push(PlacedItem {
        name: "oct_encoder_mount_2204",
        check_collision: true,
        mesh: oct2_w,
    });

    let mut enc2 = build_mt6835_pcb_only();
    enc2.rotate_x_deg(90.0, [0.0, 0.0, 0.0]); // чип обращён на -Y к магниту на валу 2204!
    let mut enc2_w = Mesh::new();
    // Посадочная плоскость к стойкам Y = +25.15, чип на Y = +24.05 (зазор 1.15 мм до магнита 6×2 на +22.90 мм!)
    enc2_w.merge_translated(&enc2, TRIG_PIVOT_X, 26.75, TRIG_PIVOT_Z);
    items.push(PlacedItem {
        name: "mt6835_throttle_pcb",
        check_collision: true,
        mesh: enc2_w,
    });

    // =========================================================================
    // 5. ДВЕ МОДУЛЬНЫЕ КАССЕТЫ `DRV8316CT + ESP32-S3 SUPERMINI` + M5DIAL НА ОСИ РУКОЯТКИ
    // =========================================================================
    for (node_idx, cx) in [(-19.5f32, "steer"), (15.5f32, "throttle")] {
        let cy = -9.2f32;
        let cz = 135.2f32;

        let mut carrier = Mesh::new();
        carrier.merge_translated(&build_modular_foc_node_mount_local(), node_idx, cy, cz);
        items.push(PlacedItem {
            name: if cx == "steer" {
                "modular_foc_carrier_steer"
            } else {
                "modular_foc_carrier_throttle"
            },
            check_collision: false, // проверяется со всеми внешними узлами отдельно
            mesh: carrier,
        });

        let mut drv = Mesh::new();
        drv.merge_translated(&build_drv8316ct(), node_idx, cy, cz + 2.4);
        items.push(PlacedItem {
            name: if cx == "steer" {
                "drv8316ct_steer"
            } else {
                "drv8316ct_throttle"
            },
            check_collision: true,
            mesh: drv,
        });

        let mut s3 = Mesh::new();
        s3.merge_translated(&build_esp32_s3_supermini(), node_idx, cy, cz + 15.8);
        items.push(PlacedItem {
            name: if cx == "steer" {
                "esp32_s3_steer"
            } else {
                "esp32_s3_throttle"
            },
            check_collision: true,
            mesh: s3,
        });
    }

    let mut dial_w = Mesh::new();
    dial_w.merge_translated(&build_m5dial(), M5DIAL_HORIZ_X, 0.0, M5DIAL_HORIZ_Z);
    items.push(PlacedItem {
        name: "m5dial_on_grip_axis",
        check_collision: true,
        mesh: dial_w,
    });

    for (idx, sy) in [-PERM_TOGGLE_Y, PERM_TOGGLE_Y].into_iter().enumerate() {
        let mut sw = Mesh::new();
        sw.merge_translated(&build_toggle_mts102(), PERM_TOGGLE_X, sy, UPPER_Z1 - 15.4);
        items.push(PlacedItem {
            name: if idx == 0 {
                "top_perm_toggle_right"
            } else {
                "top_perm_toggle_left"
            },
            check_collision: true,
            mesh: sw,
        });
    }

    // DC-DC преобразователи на левом борту и в носу верхнего ресивера
    let mut tps = build_weact_tps5450();
    tps.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
    let mut tps_w = Mesh::new();
    tps_w.merge_translated(&tps, -17.0, 18.2, 145.0);
    items.push(PlacedItem {
        name: "weact_tps5450_5v",
        check_collision: true,
        mesh: tps_w,
    });

    let mut dcm = Mesh::new();
    dcm.merge_translated(&build_weact_dcm1(), 15.5, 16.0, 136.0);
    items.push(PlacedItem {
        name: "weact_dcm1_3v3",
        check_collision: true,
        mesh: dcm,
    });

    let mut b1 = Mesh::new();
    b1.merge_translated(&build_mt3608(), 96.5, 13.6, 138.0);
    items.push(PlacedItem {
        name: "mt3608_boost_1",
        check_collision: true,
        mesh: b1,
    });

    let mut b2 = Mesh::new();
    b2.merge_translated(&build_mt3608(), 96.5, -13.6, 138.0);
    items.push(PlacedItem {
        name: "mt3608_boost_2",
        check_collision: true,
        mesh: b2,
    });

    let mut prot = Mesh::new();
    prot.merge_translated(&build_protection_passives(), 93.5, -13.6, 153.2);
    items.push(PlacedItem {
        name: "protection_passives",
        check_collision: true,
        mesh: prot,
    });

    items
}

pub fn verify_packaging_clearances() -> Result<(), String> {
    let axis_x_at_deck = grip_center_x(UPPER_Z1);
    if (M5DIAL_HORIZ_X - axis_x_at_deck).abs() > 0.25 {
        return Err(format!(
            "M5Dial X ({:.2}) does not lie on grip axis intersection ({:.2})",
            M5DIAL_HORIZ_X, axis_x_at_deck
        ));
    }

    for &travel in &[-15.0f32, 0.0, 15.0] {
        for &bow_adj in &[TRIG_BOW_ADJ_MIN_MM, 0.0, TRIG_BOW_ADJ_MAX_MM] {
            let items = build_packaged_components_with_bow(travel, bow_adj);
            for i in 0..items.len() {
                if !items[i].check_collision {
                    continue;
                }
                let (min_a, max_a) = items[i].mesh.bbox();
                for j in (i + 1)..items.len() {
                    if !items[j].check_collision {
                        continue;
                    }
                    let is_mated_pair = matches!(
                        (items[i].name, items[j].name),
                        ("mt6835_steer_pcb", "oct_encoder_mount_2805")
                            | ("oct_encoder_mount_2805", "mt6835_steer_pcb")
                            | ("mt6835_throttle_pcb", "oct_encoder_mount_2204")
                            | ("oct_encoder_mount_2204", "mt6835_throttle_pcb")
                            | ("dual_action_trigger", "trigger_brake_bow")
                            | ("trigger_brake_bow", "dual_action_trigger")
                    );
                    if is_mated_pair {
                        continue;
                    }
                    let (min_b, max_b) = items[j].mesh.bbox();
                    let overlap_x = min_a[0].max(min_b[0]) < max_a[0].min(max_b[0]);
                    let overlap_y = min_a[1].max(min_b[1]) < max_a[1].min(max_b[1]);
                    let overlap_z = min_a[2].max(min_b[2]) < max_a[2].min(max_b[2]);
                    if overlap_x && overlap_y && overlap_z {
                        let dx = max_a[0].min(max_b[0]) - min_a[0].max(min_b[0]);
                        let dy = max_a[1].min(max_b[1]) - min_a[1].max(min_b[1]);
                        let dz = max_a[2].min(max_b[2]) - min_a[2].max(min_b[2]);
                        return Err(format!(
                            "AABB collision at trigger={:.1}mm (bow_adj={:.1}mm) between '{}' and '{}': overlap ({:.2}, {:.2}, {:.2}) mm",
                            travel, bow_adj, items[i].name, items[j].name, dx, dy, dz
                        ));
                    }
                }
            }

            // Проверка соосности правой опорной цапфы 35 внутри подшипника 608ZZ и отсутствия её коллизий с электроникой
            let spindle = items
                .iter()
                .find(|it| it.name == "trigger_608zz_spindle")
                .unwrap();
            let brg = items
                .iter()
                .find(|it| it.name == "bearing_608zz_trigger")
                .unwrap();
            let (smin, smax) = spindle.mesh.bbox();
            let (bmin, bmax) = brg.mesh.bbox();
            let engagement_y = smax[1].min(bmax[1]) - smin[1].max(bmin[1]);
            if engagement_y < 6.5 {
                return Err(format!(
                    "Trigger 608ZZ spindle engagement too shallow: {:.2} mm",
                    engagement_y
                ));
            }
            for it in &items {
                if matches!(
                    it.name,
                    "trigger_608zz_spindle"
                        | "bearing_608zz_trigger"
                        | "dual_action_trigger"
                        | "trigger_brake_bow"
                ) {
                    continue;
                }
                let (imin, imax) = it.mesh.bbox();
                if smin[0].max(imin[0]) < smax[0].min(imax[0])
                    && smin[1].max(imin[1]) < smax[1].min(imax[1])
                    && smin[2].max(imin[2]) < smax[2].min(imax[2])
                {
                    return Err(format!(
                        "Trigger 608ZZ spindle collides with '{}' at trigger={:.1}mm",
                        it.name, travel
                    ));
                }
            }

            // Проверка как рычага газа, так и регулируемой скобы тормоза относительно защитной скобы и рукоятки Colt 2011!
            for part_name in ["dual_action_trigger", "trigger_brake_bow"] {
                let tpart = items.iter().find(|it| it.name == part_name).unwrap();
                let (tmin, tmax) = tpart.mesh.bbox();
                if tmax[0] >= 98.5 {
                    return Err(format!(
                        "{} hits front sloped guard at travel={:.1}mm, bow_adj={:.1}mm (max_x={:.2} >= 98.5)",
                        part_name, travel, bow_adj, tmax[0]
                    ));
                }
                if tmin[2] <= 104.5 {
                    return Err(format!(
                        "{} hits bottom guard at travel={:.1}mm, bow_adj={:.1}mm (min_z={:.2} <= 104.5)",
                        part_name, travel, bow_adj, tmin[2]
                    ));
                }
                for t in &tpart.mesh.tris {
                    for p in &t.v {
                        if p[2] < 130.5 {
                            let (_, x_front, _) = grip_x_bounds_at(p[2]);
                            if p[0] <= x_front + 2.0 {
                                return Err(format!(
                                    "{} too close to Colt 2011 frontstrap at travel={:.1}mm, z={:.1}",
                                    part_name, travel, p[2]
                                ));
                            }
                        }
                    }
                }
            }
        }
        let items = build_packaged_components(travel);
        let _ = TRIG_HARD_STOP_DEG;

        // Проверка обеих модульных кассет FOC со всеми внешними компонентами (включая друг друга, курок и M5Dial!)
        for (carrier_name, own_drv, own_s3) in [
            ("modular_foc_carrier_steer", "drv8316ct_steer", "esp32_s3_steer"),
            (
                "modular_foc_carrier_throttle",
                "drv8316ct_throttle",
                "esp32_s3_throttle",
            ),
        ] {
            let c = items.iter().find(|it| it.name == carrier_name).unwrap();
            let (cmin, cmax) = c.mesh.bbox();
            for it in &items {
                if it.name == carrier_name || it.name == own_drv || it.name == own_s3 {
                    continue;
                }
                let (imin, imax) = it.mesh.bbox();
                if cmin[0].max(imin[0]) < cmax[0].min(imax[0])
                    && cmin[1].max(imin[1]) < cmax[1].min(imax[1])
                    && cmin[2].max(imin[2]) < cmax[2].min(imax[2])
                {
                    return Err(format!(
                        "Modular FOC carrier '{}' collides with '{}' at trigger={:.1}mm",
                        carrier_name, it.name, travel
                    ));
                }
            }
        }

        // Проверка осевых рабочих зазоров (0.8..1.5 мм) между магнитом 6×2 мм на печатном валу и чипом MT6835!
        let sh1 = items
            .iter()
            .find(|it| it.name == "printed_magnet_shaft_2805")
            .unwrap();
        let enc1 = items.iter().find(|it| it.name == "mt6835_steer_pcb").unwrap();
        let min_gap = ENCODER_AIR_GAP - 0.25;
        let max_gap = ENCODER_AIR_GAP + 0.50;
        let gap1 = sh1.mesh.bbox().1[1].abs() - enc1.mesh.bbox().0[1].abs();
        if !(min_gap..=max_gap).contains(&gap1) {
            return Err(format!(
                "2805 printed shaft 6x2 magnet air gap out of spec: {:.2} mm",
                gap1
            ));
        }

        let sh2 = items
            .iter()
            .find(|it| it.name == "printed_magnet_shaft_2204")
            .unwrap();
        let enc2 = items
            .iter()
            .find(|it| it.name == "mt6835_throttle_pcb")
            .unwrap();
        let gap2 = enc2.mesh.bbox().0[1] - sh2.mesh.bbox().1[1];
        if !(min_gap..=max_gap).contains(&gap2) {
            return Err(format!(
                "2204 printed shaft 6x2 magnet air gap out of spec: {:.2} mm",
                gap2
            ));
        }

        // Проверка компактного колеса Ø56 мм со всеми неконцентрическими узлами
        let wheel = items
            .iter()
            .find(|it| it.name == "steering_wheel_compact_56mm")
            .unwrap();
        let (wmin, wmax) = wheel.mesh.bbox();
        for it in &items {
            if matches!(
                it.name,
                "steering_wheel_compact_56mm"
                    | "motor_2805_external"
                    | "printed_magnet_shaft_2805"
                    | "oct_encoder_mount_2805"
            ) {
                continue;
            }
            let (imin, imax) = it.mesh.bbox();
            if wmin[0].max(imin[0]) < wmax[0].min(imax[0])
                && wmin[1].max(imin[1]) < wmax[1].min(imax[1])
                && wmin[2].max(imin[2]) < wmax[2].min(imax[2])
            {
                return Err(format!(
                    "Compact 56mm steering wheel collides with '{}'",
                    it.name
                ));
            }
        }

        let grip_cell = items
            .iter()
            .find(|it| it.name == "cell_26650_in_grip")
            .unwrap();
        for t in &grip_cell.mesh.tris {
            for p in &t.v {
                let (xb, xf, yh) = grip_x_bounds_at(p[2]);
                if p[0] <= xb + GRIP_WALL_T || p[0] >= xf - GRIP_WALL_T || p[1].abs() >= yh - GRIP_WALL_T {
                    return Err(format!(
                        "Grip 26650 cell pierces Colt 2011 grip cavity at z={:.1}",
                        p[2]
                    ));
                }
            }
        }

        let base_cell = items
            .iter()
            .find(|it| it.name == "cell_26650_perpendicular_base")
            .unwrap();
        for t in &base_cell.mesh.tris {
            for p in &t.v {
                let (y_bot, y_top, z_top) = base_profile_at_x(p[0]);
                let frac_z = (p[2] / z_top.max(1.0)).clamp(0.0, 1.0);
                let y_wall_in = y_bot + (y_top - y_bot) * frac_z - WALL_T;
                if p[2] <= WALL_T || p[2] >= z_top - WALL_T || p[1].abs() >= y_wall_in {
                    return Err(format!(
                        "Perpendicular base 26650 pierces sloped base at ({:.2},{:.2},{:.2})",
                        p[0], p[1], p[2]
                    ));
                }
            }
        }

        let _ = items.iter().find(|it| it.name == "dual_action_trigger").unwrap();
    }
    Ok(())
}

/// Строит демонстрационную подсборку двухопорного узла скобы газа/тормоза (в сборе и во взрыв-схеме):
/// `608ZZ` -> цапфа `35` -> рычаг газа `24` + регулируемая скоба тормоза `34` -> вал `32` (магнит `6×2`) -> `2204` -> 8-угольник `31` -> `MT6835`.
pub fn build_trigger_bow_showcase_meshes() -> (Mesh, Mesh) {
    // 1) Полный узел скобы газа/тормоза в сборе (в естественной ориентации курка вниз по -Z)
    let mut assy = build_dual_action_trigger_local();
    assy.add_cylinder(3.6, 0.0, -18.3, 3.45, 2.5, 18, Mat::MetalSilver);
    assy.add_cylinder(3.6, 0.0, -14.85, 1.55, 4.4, 20, Mat::MetalSilver);
    assy.merge_translated(&build_trigger_brake_bow_local(0.0), 0.0, 0.0, 0.0);

    let mut sp = build_trigger_608zz_spindle_local();
    sp.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    assy.merge_translated(&sp, 0.0, -3.65, 0.0);

    let mut brg = build_bearing_608zz();
    brg.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    assy.merge_translated(&brg, 0.0, -4.95, 0.0);

    let mut sh = build_printed_magnet_shaft_2204_local();
    sh.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
    assy.merge_translated(&sh, 0.0, 4.45, 0.0);

    let mut m2 = build_motor_2204();
    m2.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    assy.merge_translated(&m2, 0.0, 17.80, 0.0);

    let mut oct = build_oct_encoder_mount_2204_local();
    oct.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
    assy.merge_translated(&oct, 0.0, 17.90, 0.0);

    let mut pcb = build_mt6835_pcb_only();
    pcb.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    assy.merge_translated(&pcb, 0.0, 26.75, 0.0);

    // 2) Разнесённая взрыв-схема узла скобы газа/тормоза вдоль осей Y и X
    let mut exp = build_dual_action_trigger_local();
    // Смещаем регулируемую скобу тормоза вперёд (+14 мм по X) и винт М2.5 вверх (+7 мм по Z) для наглядности паза!
    exp.merge_translated(&build_trigger_brake_bow_local(0.0), 14.5, 0.0, 2.5);
    exp.add_cylinder(18.1, 0.0, -10.5, 3.45, 2.5, 18, Mat::MetalSilver);
    exp.add_cylinder(18.1, 0.0, -7.05, 1.55, 4.4, 20, Mat::MetalSilver);

    let mut sp_e = build_trigger_608zz_spindle_local();
    sp_e.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    exp.merge_translated(&sp_e, 0.0, -12.0, 0.0);

    let mut brg_e = build_bearing_608zz();
    brg_e.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    exp.merge_translated(&brg_e, 0.0, -25.0, 0.0);

    let mut sh_e = build_printed_magnet_shaft_2204_local();
    sh_e.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
    exp.merge_translated(&sh_e, 0.0, 12.0, 0.0);

    let mut m2_e = build_motor_2204();
    m2_e.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    exp.merge_translated(&m2_e, 0.0, 35.0, 0.0);

    let mut oct_e = build_oct_encoder_mount_2204_local();
    oct_e.rotate_x_deg(-90.0, [0.0, 0.0, 0.0]);
    exp.merge_translated(&oct_e, 0.0, 44.0, 0.0);

    let mut pcb_e = build_mt6835_pcb_only();
    pcb_e.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    exp.merge_translated(&pcb_e, 0.0, 58.0, 0.0);

    (assy, exp)
}

/// Строит демонстрационные подсборки крупным планом для визуальной проверки 8-угольных креплений энкодеров,
/// печатных полых валов с магнитом `6×2 мм` и модульной двухъярусной кассеты `DRV8316CT + ESP32-S3 SuperMini`.
pub fn build_subassembly_showcase_meshes() -> (Mesh, Mesh, Mesh) {
    // 1) Узел гимбала 2805 в сборе + разнесённый вид: мотор 2805 + печатный вал 6×2 + 8-угольник + MT6835
    let mut assy_2805 = Mesh::new();
    let mut m = build_motor_2805();
    m.rotate_x_deg(180.0, [0.0, 0.0, 7.1]); // ротор внизу z=0, статор сверху z=14.2!
    assy_2805.merge_translated(&m, 0.0, 0.0, 0.0);
    assy_2805.merge_translated(&build_printed_magnet_shaft_2805_local(), 0.0, 0.0, 0.0);
    assy_2805.merge_translated(&build_oct_encoder_mount_2805_local(), 0.0, 0.0, 14.25);
    let mut pcb1 = build_mt6835_pcb_only();
    pcb1.rotate_x_deg(180.0, [0.0, 0.0, 0.8]); // чип вниз к магниту!
    assy_2805.merge_translated(&pcb1, 0.0, 0.0, 22.50);

    // 2) Узел гимбала 2204 (разнесённый по оси Z на +9 мм для наглядности вала с магнитом 6×2 и 8-угольника!)
    let mut exploded_2204 = Mesh::new();
    let mut m2 = build_motor_2204();
    m2.rotate_x_deg(180.0, [0.0, 0.0, 6.65]);
    exploded_2204.merge_translated(&m2, 0.0, 0.0, 0.0);
    exploded_2204.merge_translated(&build_printed_magnet_shaft_2204_local(), 0.0, 0.0, -7.0);
    exploded_2204.merge_translated(&build_oct_encoder_mount_2204_local(), 0.0, 0.0, 21.0);
    let mut pcb2 = build_mt6835_pcb_only();
    pcb2.rotate_x_deg(180.0, [0.0, 0.0, 0.8]);
    exploded_2204.merge_translated(&pcb2, 0.0, 0.0, 34.0);

    // 3) Модульная кассета FOC в сборе: рамка + DRV8316CT снизу + ESP32-S3 SuperMini в салазках сверху
    let mut foc_module = build_modular_foc_node_mount_local();
    foc_module.merge_translated(&build_drv8316ct(), 0.0, 0.0, 2.4);
    foc_module.merge_translated(&build_esp32_s3_supermini(), 0.0, 0.0, 15.8);

    (assy_2805, exploded_2204, foc_module)
}

pub fn build_enclosure_specs() -> (Mesh, Mesh, Mesh, Vec<PartSpec>) {
    let left_shell = build_colt2011_half_shell(1.0);
    let right_shell = build_colt2011_half_shell(-1.0);
    let battery_base = build_colt2011_battery_base();
    let battery_base_left = build_colt2011_battery_base_half(1.0);
    let ext_bracket = build_external_steering_bracket();
    let base_aux_plate_world = build_base_swappable_aux_plate_world();
    let base_aux_plate_local = build_base_swappable_aux_plate_local();
    let mini_joy_local = build_mini_joystick_2axis_local();
    let oct_2805 = build_oct_encoder_mount_2805_local();
    let shaft_2805 = build_printed_magnet_shaft_2805_local();
    let oct_2204 = build_oct_encoder_mount_2204_local();
    let shaft_2204 = build_printed_magnet_shaft_2204_local();
    let foc_mount = build_modular_foc_node_mount_local();
    let internals = build_packaged_components(0.0);

    let mut internals_only = Mesh::new();
    for it in &internals {
        internals_only.merge_translated(&it.mesh, 0.0, 0.0, 0.0);
    }

    let mut cutaway = Mesh::new();
    cutaway.merge_translated(&left_shell, 0.0, 0.0, 0.0);
    cutaway.merge_translated(&battery_base_left, 0.0, 0.0, 0.0);
    cutaway.merge_translated(&ext_bracket, 0.0, 0.0, 0.0);
    cutaway.merge_translated(&internals_only, 0.0, 0.0, 0.0);

    let mut full_assy = Mesh::new();
    full_assy.merge_translated(&left_shell, 0.0, 0.0, 0.0);
    full_assy.merge_translated(&right_shell, 0.0, 0.0, 0.0);
    full_assy.merge_translated(&battery_base, 0.0, 0.0, 0.0);
    full_assy.merge_translated(&ext_bracket, 0.0, 0.0, 0.0);
    full_assy.merge_translated(&base_aux_plate_world, 0.0, 0.0, 0.0);
    full_assy.merge_translated(&internals_only, 0.0, 0.0, 0.0);

    let trigger_part = build_dual_action_trigger_local();
    let brake_bow_part = build_trigger_brake_bow_local(0.0);
    let trigger_spindle_part = build_trigger_608zz_spindle_local();
    let wheel_part = build_steering_wheel_compact_56mm_local();

    let extra_parts = vec![
        PartSpec {
            id: "21_enclosure_left_shell",
            title: "Сглаженный корпус — Левая половина (M5Dial на оси рукоятки + задний тумблер)",
            qty_in_kit: "1 печатная деталь",
            nominal_dims: "Монолитный верх, M5Dial на оси рукоятки (X=+28.9 мм), тумблер сзади (X=-18 мм)",
            mount_spec: "Гнездо M5Dial Ø45 мм + левый задний тумблер + опора 8-угольника 2204 + шахта 26650",
            expected_bbox: left_shell.size(),
            mesh: left_shell,
        },
        PartSpec {
            id: "22_enclosure_right_shell",
            title: "Сглаженный корпус — Правая половина (M5Dial на оси рукоятки + задний тумблер)",
            qty_in_kit: "1 печатная деталь",
            nominal_dims: "Монолитный сглаженный верх, рукоятка Colt 2011 18° + база кронштейна руля",
            mount_spec: "Правый задний тумблер Ø6.2 мм + посадка переднего кронштейна 2805",
            expected_bbox: right_shell.size(),
            mesh: right_shell,
        },
        PartSpec {
            id: "23_enclosure_battery_base",
            title: "Широкое скошенное основание (поперечная 26650 + CD74HC4067 + сменная площадка)",
            qty_in_kit: "1 печатная деталь",
            nominal_dims: "142.0 × 82.0 × 34→17 мм (трапециевидные скосы бортов и крышки 13.3°)",
            mount_spec: "Банка 26650 #2 поперёк + BMS + CD74HC4067 + LX-USC-V2 + INA226 + KCD1 + окно 52×56 мм",
            expected_bbox: battery_base.size(),
            mesh: battery_base,
        },
        PartSpec {
            id: "24_trigger_colt2011_pm15mm",
            title: "Рычаг курка газа Colt 2011 (скелетонизированный, П-паз скобы, упоры ±15.8 мм)",
            qty_in_kit: "1 печатная деталь",
            nominal_dims: "Плечо R = 31.5 мм, дуга газа R = 15 мм (7 рифлей), П-паз 5.7 мм под скобу тормоза",
            mount_spec: "Ступица Ø17.4 мм (4× М2 Ø12 мм между цапфой 35 и ротором 2204) + втулка М2.5",
            expected_bbox: trigger_part.size(),
            mesh: trigger_part,
        },
        PartSpec {
            id: "25_steering_wheel_56mm",
            title: "Компактная накладка-колесо Ø56.0 мм на внешний ротор 2805",
            qty_in_kit: "1 печатная деталь",
            nominal_dims: "Шина Ø56.0 мм (8 спиц + 5 упоров) × 20.5 мм",
            mount_spec: "Крепится 4× М2 (Ø16 мм) к внешнему ротору 2805 через фланец печатного вала 30",
            expected_bbox: wheel_part.size(),
            mesh: wheel_part,
        },
        PartSpec {
            id: "26_steering_external_bracket",
            title: "Обтекаемый передний кронштейн рулевого гимбала 2805",
            qty_in_kit: "1 печатная деталь",
            nominal_dims: "75.0 × 18.5 × 40.0 мм (защитный кожух вокруг 8-угольной площадки 29)",
            mount_spec: "Стяжка 4× М2.5: 8-угольная площадка 29 -> фланец кронштейна -> статор 2805",
            expected_bbox: ext_bracket.size(),
            mesh: ext_bracket,
        },
        PartSpec {
            id: "27_base_swappable_aux_plate",
            title: "Сменная площадка скошенного основания (под тумблеры или джойстики)",
            qty_in_kit: "1 сменная панель",
            nominal_dims: "52.0 × 56.0 × 3.0 мм (крепление 4× М3 на скошенной крышке основания 13.3°)",
            mount_spec: "Штатно: 2-осевой мини-джойстик + 2 тумблера (к CD74HC4067 внутри базы)",
            expected_bbox: base_aux_plate_local.size(),
            mesh: base_aux_plate_local,
        },
        PartSpec {
            id: "28_mini_joystick_2axis",
            title: "2-осевой мини-джойстик (ALPS RKJXV / KY-023) для площадки основания",
            qty_in_kit: "1–2 шт. (опция базы)",
            nominal_dims: "19.0 × 19.0 × 23.6 мм (шляпка Ø15.6 мм)",
            mount_spec: "Устанавливается в отверстие Ø13.0 мм сменной площадки основания",
            expected_bbox: mini_joy_local.size(),
            mesh: mini_joy_local,
        },
        PartSpec {
            id: "29_oct_encoder_mount_2805",
            title: "8-угольная площадка энкодера MT6835 на гимбал 2805 (4 в статор + 4 с выносом)",
            qty_in_kit: "1 печатная деталь",
            nominal_dims: "Восьмиугольник 31.0 мм (опис. Ø33.6 мм) × 8.2 мм, центр. окно Ø13.6 мм",
            mount_spec: "0°/90°/180°/270°: 4× М2.5 в статор 2805 (Ø16/19); 45°: 4× М2 вынос 5.4 мм (17.5×17.5)",
            expected_bbox: oct_2805.size(),
            mesh: oct_2805,
        },
        PartSpec {
            id: "30_printed_magnet_shaft_2805",
            title: "Печатный полый вал ротора 2805 с магнитом Ø6×2 мм",
            qty_in_kit: "1 печатная деталь + магнит 6×2",
            nominal_dims: "Фланец Ø21.0 мм, вал Ø5.20 мм (сквозь Ø5.40), чашка Ø9.0 мм под магнит 6×2",
            mount_spec: "4× М2 на ротор 2805 (Ø16 мм); удерживает магнит 6×2 на зазоре 1.1 мм от MT6835 #1",
            expected_bbox: shaft_2805.size(),
            mesh: shaft_2805,
        },
        PartSpec {
            id: "31_oct_encoder_mount_2204",
            title: "8-угольная площадка энкодера MT6835 на гимбал 2204 (4 в статор + 4 с выносом)",
            qty_in_kit: "1 печатная деталь",
            nominal_dims: "Восьмиугольник 29.6 мм (опис. Ø32.0 мм) × 7.2 мм, центр. окно Ø12.6 мм",
            mount_spec: "0°/90°/180°/270°: 4× М2 в статор 2204 (Ø12/16); 45°: 4× М2 вынос 4.6 мм (17.5×17.5)",
            expected_bbox: oct_2204.size(),
            mesh: oct_2204,
        },
        PartSpec {
            id: "32_printed_magnet_shaft_2204",
            title: "Печатный вал ротора 2204 с магнитом Ø6×2 мм (канал армирования Ø1.55 мм)",
            qty_in_kit: "1 печатная деталь + магнит 6×2",
            nominal_dims: "Фланец Ø16.5 мм, вал Ø3.20 мм (сквозь Ø3.40), чашка Ø8.8 мм под магнит 6×2",
            mount_spec: "4× М2 между курком и ротором 2204 (Ø12 мм); зазор 1.1 мм от магнита 6×2 до MT6835 #2",
            expected_bbox: shaft_2204.size(),
            mesh: shaft_2204,
        },
        PartSpec {
            id: "33_modular_foc_node_mount",
            title: "Модульная кассета-крепление DRV8316CT + ESP32-S3 SuperMini",
            qty_in_kit: "2 печатные кассеты (Руль #1 + Курок #2)",
            nominal_dims: "29.6 × 32.8 × 18.6 мм (в сборе с платами 20.6 мм)",
            mount_spec: "Низ: 4× М2 (22×22 мм) под DRV8316CT + туннель обдува; Верх: салазки + защёлка под S3",
            expected_bbox: foc_mount.size(),
            mesh: foc_mount,
        },
        PartSpec {
            id: "34_trigger_brake_bow",
            title: "Съёмная регулируемая скоба тормоза NB4+ (проём пальца 13.5..19.5 мм)",
            qty_in_kit: "1 печатная деталь + винт М2.5×6",
            nominal_dims: "Серповидная дуга R_in = 13.0 мм со снятыми фасками + ползун 5.5 мм с пазом 2.7×6.8 мм",
            mount_spec: "Скользит в П-пазу рычага 24 (ход 6.0 мм) и фиксируется сверху винтом М2.5",
            expected_bbox: brake_bow_part.size(),
            mesh: brake_bow_part,
        },
        PartSpec {
            id: "35_trigger_608zz_spindle",
            title: "Опорная фланцевая цапфа курка Ø8.0 мм под подшипник 608ZZ",
            qty_in_kit: "1 печатная деталь",
            nominal_dims: "Фланец Ø16.5 × 0.7 мм, упор обоймы Ø10.8 мм, шейка Ø8.00 × 7.0 мм",
            mount_spec: "4× М2 (Ø12 мм) сквозь ступицу курка 24 в ротор 2204; входит в 608ZZ правой крышки",
            expected_bbox: trigger_spindle_part.size(),
            mesh: trigger_spindle_part,
        },
    ];

    (cutaway, full_assy, internals_only, extra_parts)
}

pub fn render_subassemblies_4view_png(path: &Path) -> std::io::Result<()> {
    let w = 1800usize;
    let h = 1160usize;
    let mut rgb = vec![[12u8, 18, 30]; w * h];
    let hw = w / 2;
    let hh = h / 2;
    for x in 0..w {
        rgb[hh * w + x] = [45, 62, 90];
    }
    for y in 0..h {
        rgb[y * w + hw] = [45, 62, 90];
    }

    let (assy_2805, exploded_2204, foc_module) = build_subassembly_showcase_meshes();

    // Q1: 8-угольная площадка 2805 + печатный вал с магнитом 6×2 отдельно крупным планом
    let mut oct_and_shaft = build_oct_encoder_mount_2805_local();
    oct_and_shaft.merge_translated(&build_printed_magnet_shaft_2805_local(), 38.0, 0.0, 2.2);

    render_quadrant(&mut rgb, w, (0, 0, hw - 1, hh - 1), &oct_and_shaft, -0.55, -0.52);
    render_quadrant(&mut rgb, w, (hw + 1, 0, hw - 1, hh - 1), &exploded_2204, -0.52, -0.28);
    render_quadrant(&mut rgb, w, (0, hh + 1, hw - 1, hh - 1), &foc_module, -0.58, -0.38);
    render_quadrant(&mut rgb, w, (hw + 1, hh + 1, hw - 1, hh - 1), &assy_2805, -0.45, -0.24);

    write_stored_png(path, w as u32, h as u32, &rgb)
}

pub fn render_colt2011_4view_png(
    path: &Path,
    cutaway: &Mesh,
    full_assy: &Mesh,
    internals_only: &Mesh,
) -> std::io::Result<()> {
    let w = 1800usize;
    let h = 1160usize;
    let mut rgb = vec![[12u8, 18, 30]; w * h];

    let hw = w / 2;
    let hh = h / 2;
    for x in 0..w {
        rgb[hh * w + x] = [45, 62, 90];
    }
    for y in 0..h {
        rgb[y * w + hw] = [45, 62, 90];
    }

    let mut profile_section = Mesh::new();
    profile_section.merge_translated(&build_colt2011_half_shell(1.0), 0.0, 0.0, 0.0);
    profile_section.merge_translated(&build_colt2011_battery_base_half(1.0), 0.0, 0.0, 0.0);
    for it in build_packaged_components(0.0) {
        if !matches!(
            it.name,
            "steering_wheel_compact_56mm"
                | "motor_2805_external"
                | "printed_magnet_shaft_2805"
                | "oct_encoder_mount_2805"
                | "mt6835_steer_pcb"
                | "bearing_608zz_trigger"
                | "trigger_608zz_spindle"
        ) {
            profile_section.merge_translated(&it.mesh, 0.0, 0.0, 0.0);
        }
    }
    for &ghost_mm in &[-15.0f32, 15.0] {
        let deg = (ghost_mm / TRIG_RADIUS_MM).asin() * (180.0 / PI);
        let mut g = build_dual_action_trigger_local();
        g.merge_translated(&build_trigger_brake_bow_local(0.0), 0.0, 0.0, 0.0);
        for t in &mut g.tris {
            t.mat = Mat::Gold;
            for p in &mut t.v {
                p[1] *= 0.94;
            }
        }
        g.rotate_y_deg(deg, [0.0, 0.0, 0.0]);
        profile_section.merge_translated(&g, TRIG_PIVOT_X, 0.0, TRIG_PIVOT_Z);
    }

    render_quadrant(&mut rgb, w, (0, 0, hw - 1, hh - 1), cutaway, -0.46, -0.32);
    render_quadrant(&mut rgb, w, (hw + 1, 0, hw - 1, hh - 1), &profile_section, 0.0, 0.0);
    render_quadrant(&mut rgb, w, (0, hh + 1, hw - 1, hh - 1), full_assy, -0.52, -0.36);
    render_quadrant(&mut rgb, w, (hw + 1, hh + 1, hw - 1, hh - 1), internals_only, -0.48, -0.32);

    write_stored_png(path, w as u32, h as u32, &rgb)
}

/// Рендерит детальный 4-проекционный лист нового двухопорного узла скобы газа/тормоза:
/// Q1: взрыв-схема всей кинематической цепи (`608ZZ` + цапфа `35` + рычаг `24` + скоба тормоза `34` + вал `32` + `2204` + 8-угольник `31` + `MT6835`);
/// Q2: демонстрация диапазона регулировки проёма пальца (`13.5 мм` / `16.0 мм` / `19.5 мм`);
/// Q3: три печатные детали узла (`24_trigger_colt2011_pm15mm`, `34_trigger_brake_bow`, `35_trigger_608zz_spindle`);
/// Q4: собранный двухопорный модуль курка в сборе с `608ZZ`, `2204` и `MT6835`.
pub fn render_trigger_bow_4view_png(path: &Path) -> std::io::Result<()> {
    let w = 1800usize;
    let h = 1160usize;
    let mut rgb = vec![[12u8, 18, 30]; w * h];
    let hw = w / 2;
    let hh = h / 2;
    for x in 0..w {
        rgb[hh * w + x] = [45, 62, 90];
    }
    for y in 0..h {
        rgb[y * w + hw] = [45, 62, 90];
    }

    let (assy_trig, exp_trig) = build_trigger_bow_showcase_meshes();

    // Q2: Чистый боковой вид (XZ) регулировки ширины проёма пальца: минимум 13.5 мм (-2.5), номинал 16.0 мм (0.0) и максимум 19.5 мм (+3.5 золотой контур)
    let mut adj_demo = build_dual_action_trigger_local();
    adj_demo.add_cylinder(3.6, 0.0, -18.3, 3.45, 2.5, 18, Mat::MetalSilver);
    adj_demo.add_cylinder(3.6, 0.0, -14.85, 1.55, 4.4, 20, Mat::MetalSilver);
    adj_demo.merge_translated(&build_trigger_brake_bow_local(0.0), 0.0, 0.0, 0.0);
    for &(adj_val, col_mat, y_scale) in &[
        (TRIG_BOW_ADJ_MIN_MM, Mat::PcbBlue, 0.92f32),
        (TRIG_BOW_ADJ_MAX_MM, Mat::Gold, 0.96f32),
    ] {
        let mut g_bow = build_trigger_brake_bow_local(adj_val);
        for t in &mut g_bow.tris {
            t.mat = col_mat;
            for p in &mut t.v {
                p[1] *= y_scale;
            }
        }
        adj_demo.merge_translated(&g_bow, 0.0, 0.0, 0.0);
    }

    // Q3: Печатные детали 24, 34 и 35 рядом крупным планом (вид сквозного паза 2.7×6.8 мм, П-салазок и фланца 4×М2)
    let mut parts_trio = build_dual_action_trigger_local();
    parts_trio.merge_translated(&build_trigger_brake_bow_local(0.0), 18.0, 0.0, 0.0);
    let mut sp_up = build_trigger_608zz_spindle_local();
    sp_up.merge_translated(&Mesh::new(), 0.0, 0.0, 0.0);
    parts_trio.merge_translated(&sp_up, -22.0, 0.0, -28.0);

    render_quadrant(&mut rgb, w, (0, 0, hw - 1, hh - 1), &exp_trig, -0.62, -0.26);
    render_quadrant(&mut rgb, w, (hw + 1, 0, hw - 1, hh - 1), &adj_demo, 0.0, 0.0);
    render_quadrant(&mut rgb, w, (0, hh + 1, hw - 1, hh - 1), &parts_trio, -0.45, -0.34);
    render_quadrant(&mut rgb, w, (hw + 1, hh + 1, hw - 1, hh - 1), &assy_trig, -0.58, -0.28);

    write_stored_png(path, w as u32, h as u32, &rgb)
}

fn render_quadrant(
    canvas: &mut [[u8; 3]],
    stride: usize,
    rect: (usize, usize, usize, usize),
    mesh: &Mesh,
    yaw: f32,
    pitch: f32,
) {
    let (ox, oy, rw, rh) = rect;
    let mut zbuf = vec![f32::NEG_INFINITY; rw * rh];

    let (mn, mx) = mesh.bbox();
    let cx = 0.5 * (mn[0] + mx[0]);
    let cy = 0.5 * (mn[1] + mx[1]);
    let cz = 0.5 * (mn[2] + mx[2]);

    let (sy, cyw) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();

    let project = |p: [f32; 3]| -> [f32; 3] {
        let dx = p[0] - cx;
        let dy = p[1] - cy;
        let dz = p[2] - cz;
        let rx = dx * cyw - dy * sy;
        let ry = dx * sy + dy * cyw;
        let vy = dz * cp - ry * sp;
        let vz = -ry * cp - dz * sp;
        [rx, vy, vz]
    };

    let mut pmin = [f32::INFINITY; 2];
    let mut pmax = [f32::NEG_INFINITY; 2];
    for t in &mesh.tris {
        for v in &t.v {
            let pv = project(*v);
            pmin[0] = pmin[0].min(pv[0]);
            pmin[1] = pmin[1].min(pv[1]);
            pmax[0] = pmax[0].max(pv[0]);
            pmax[1] = pmax[1].max(pv[1]);
        }
    }
    let scale = ((rw as f32 * 0.88) / (pmax[0] - pmin[0]).max(1.0))
        .min((rh as f32 * 0.88) / (pmax[1] - pmin[1]).max(1.0));
    let midx = 0.5 * (pmin[0] + pmax[0]);
    let midy = 0.5 * (pmin[1] + pmax[1]);

    let l1 = [0.35f32, -0.78, 0.52];
    let l2 = [-0.60f32, -0.35, 0.72];

    for t in &mesh.tris {
        let n = t.normal();
        let d1 = (n[0] * l1[0] + n[1] * l1[1] + n[2] * l1[2]).abs();
        let d2 = (n[0] * l2[0] + n[1] * l2[1] + n[2] * l2[2]).max(0.0);
        let shade = (0.24 + 0.62 * d1 + 0.24 * d2).min(1.12);
        let base = t.mat.rgb();
        let col = [
            ((base[0] * shade).clamp(0.0, 1.0) * 255.0) as u8,
            ((base[1] * shade).clamp(0.0, 1.0) * 255.0) as u8,
            ((base[2] * shade).clamp(0.0, 1.0) * 255.0) as u8,
        ];

        let mut sc = [[0.0f32; 3]; 3];
        for i in 0..3 {
            let pv = project(t.v[i]);
            sc[i][0] = (rw as f32) * 0.5 + (pv[0] - midx) * scale;
            sc[i][1] = (rh as f32) * 0.5 - (pv[1] - midy) * scale;
            sc[i][2] = pv[2];
        }

        let min_x = sc[0][0].min(sc[1][0]).min(sc[2][0]).floor().max(0.0) as i32;
        let max_x = sc[0][0]
            .max(sc[1][0])
            .max(sc[2][0])
            .ceil()
            .min((rw - 1) as f32) as i32;
        let min_y = sc[0][1].min(sc[1][1]).min(sc[2][1]).floor().max(0.0) as i32;
        let max_y = sc[0][1]
            .max(sc[1][1])
            .max(sc[2][1])
            .ceil()
            .min((rh - 1) as f32) as i32;

        let edge = |a: [f32; 3], b: [f32; 3], px: f32, py: f32| -> f32 {
            (px - a[0]) * (b[1] - a[1]) - (py - a[1]) * (b[0] - a[0])
        };
        let area = edge(sc[0], sc[1], sc[2][0], sc[2][1]);
        if area.abs() < 1e-4 {
            continue;
        }
        let inv = 1.0 / area;

        for py in min_y..=max_y {
            for px in min_x..=max_x {
                let fx = px as f32 + 0.5;
                let fy = py as f32 + 0.5;
                let w0 = edge(sc[1], sc[2], fx, fy) * inv;
                let w1 = edge(sc[2], sc[0], fx, fy) * inv;
                let w2 = edge(sc[0], sc[1], fx, fy) * inv;
                if w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0 {
                    let z = w0 * sc[0][2] + w1 * sc[1][2] + w2 * sc[2][2];
                    let zidx = (py as usize) * rw + (px as usize);
                    if z > zbuf[zidx] {
                        zbuf[zidx] = z;
                        canvas[(oy + py as usize) * stride + (ox + px as usize)] = col;
                    }
                }
            }
        }
    }
}
