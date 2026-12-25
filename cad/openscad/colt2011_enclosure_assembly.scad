// ============================================================================
// WheelDongle Rev 2.6 — Параметрическая 3D-сборка + двухопорная скоба газа/тормоза,
// 8-угольные крепления энкодеров MT6835 и модульные кассеты FOC
// Единицы измерения: миллиметры (1 ед. = 1.0 мм)
// ============================================================================

use <wheeldongle_equipment.scad>;

/* [Режим просмотра] */
view_mode = "cutaway"; // [cutaway, full, internals, subassy_trigger_bow, subassy_foc_cassette, subassy_2805_encoder, subassy_2204_exploded, oct_mount_2805, shaft_2805, oct_mount_2204, shaft_2204, foc_carrier, left_shell, right_shell, battery_base, trigger, brake_bow, trigger_spindle, steering_wheel, external_bracket, base_aux_plate, mini_joystick]
trigger_travel_mm = 0.0;  // [-15.0:0.5:15.0]
trigger_bow_adj_mm = 0.0; // [-2.5:0.25:3.5] (проём пальца 13.5..19.5 мм, номинал 16.0 мм)
show_trigger_ghosts = true;

$fn = 56;

/* [1. Параметры магнитов 6×2 мм и 8-угольных креплений энкодеров MT6835] */
mt6835_pitch_sq     = 17.50;  // точный квадрат отверстий LIZAO MT6835 (BCD = 24.75 мм)
magnet_6x2_d        = 6.00;   // диаметральный магнит Ø6.0 × 2.0 мм
magnet_6x2_h        = 2.00;
magnet_pocket_tol   = 0.15;   // посадочное гнездо Ø6.15 мм под запрессовку с клеем

/* [2. Рукоятка Colt 2011 (18°, внутри — банка #1 26650)] */
grip_tilt_deg       = 18.0;
grip_base_x         = -20.5;
grip_z_min          = 34.0;
grip_z_max          = 132.0;
grip_chord_x        = 50.0;
grip_width_y        = 33.0;
grip_wall_t         = 2.6;
wall_t              = 2.8;

/* [3. Кинематика курка Colt 2011 (±15.0 мм)] */
trig_pivot_x        = 61.5;   // Trigger Reach = 72.9 мм
trig_pivot_z        = 149.5;
trig_finger_z       = 118.0;
trig_radius_mm      = trig_pivot_z - trig_finger_z; // 31.5 мм
trig_max_travel_mm  = 15.0;

/* [4. Выносной передний гимбал 2805 + компактное колесо Ø56.0 мм] */
steer_axis_x        = 52.0;
steer_axis_z        = 150.5;
steer_wheel_od      = 56.0;

/* [5. Горизонтальный M5Dial НА ОСИ РУКОЯТКИ и 2 тумблера СЗАДИ] */
upper_x0            = -43.0;
upper_x1            = 120.0;
upper_z0            = 132.0;
upper_z1            = 188.2;
upper_half_y        = 30.0;
m5dial_horiz_x      = grip_base_x + (upper_z1 - grip_z_min) * tan(grip_tilt_deg); // +29.60 мм
m5dial_horiz_z      = 166.2;
perm_toggle_x       = -18.0;
perm_toggle_y       = 13.5;

/* [6. Широкое скошенное нижнее основание (82 мм, поперечная 26650 + площадка джойстиков)] */
base_x0             = -62.0;
base_x1             = 80.0;
base_z_rear         = 34.0;
base_z_front        = 17.0;
base_slope_start_x  = 8.0;
base_half_y_bot     = 41.0;
base_slope_deg      = 13.28;

// ------------------- Вспомогательные функции профилей -------------------
function grip_center_x(z) =
    grip_base_x + (z - grip_z_min) * tan(grip_tilt_deg);

function beaver_ext_at(z) =
    (z > 113.0) ? pow((z - 113.0) / 19.0, 2) * 14.5 : 0.0;

function magwell_ext_at(z) =
    (z < 46.0) ? pow((46.0 - z) / 12.0, 2) * 5.5 : 0.0;

function undercut_in_at(z) =
    (z > 101.0)
        ? (let(u = min(1.0, max(0.0, (z - 101.0) / 22.0))) sin(u * 180.0) * 5.5 + u * 2.5)
        : 0.0;

function grip_x_back(z) =
    grip_center_x(z) - grip_chord_x * 0.5 - beaver_ext_at(z) - magwell_ext_at(z);

function grip_x_front(z) =
    grip_center_x(z) + grip_chord_x * 0.5 + magwell_ext_at(z) * 0.65 - undercut_in_at(z);

function grip_y_half(z) =
    grip_width_y * 0.5 + magwell_ext_at(z) * 0.45;

function base_z_top_at(x) =
    (x <= base_slope_start_x)
        ? base_z_rear
        : base_z_rear - min(1.0, max(0.0, (x - base_slope_start_x) / (base_x1 - base_slope_start_x))) * (base_z_rear - base_z_front);

function base_y_bot_at(x) =
    base_half_y_bot
    - ((x > 48.0) ? pow((x - 48.0) / (base_x1 - 48.0), 2) * 9.5 : 0.0)
    - ((x < -44.0) ? pow((-44.0 - x) / (-44.0 - base_x0), 2) * 6.5 : 0.0);

function base_y_top_at(x) =
    let(zt = base_z_top_at(x))
    max(18.0, base_y_bot_at(x) - (3.6 + 2.6 * ((zt - base_z_front) / (base_z_rear - base_z_front))));

// ------------------- Плата энкодера MT6835 (без плавающего магнита) -------------------
module model_mt6835_pcb_only() {
    hp = mt6835_pitch_sq * 0.5;
    color("#14532d")
    difference() {
        translate([-11.25, -11.25, 0.0]) cube([22.50, 22.50, 1.60]);
        for (sx = [-hp, hp]) for (sy = [-hp, hp]) {
            translate([sx, sy, -0.5]) cylinder(d = 2.2, h = 2.6);
        }
    }
    color("#1e293b") translate([-2.55, -2.20, 1.60]) cube([5.10, 4.40, 1.10]);
}

// ============================================================================
// ДЕТАЛИ 29 и 31: 8-УГОЛЬНЫЕ ПЛОЩАДКИ КРЕПЛЕНИЯ ЭНКОДЕРА MT6835 К ГИМБАЛАМ
// 4 винта (0°/90°/180°/270°) входят с потаем в статор гимбала,
// другие 4 угла (45°/135°/225°/315°) несут выносные стойки 17.50 × 17.50 мм под MT6835!
// ============================================================================
module part_octagonal_encoder_mount(apothem, base_t, bore_d, stator_r_min, stator_r_max, stator_screw_d, standoff_h) {
    r_vert = apothem / cos(22.5);
    hp = mt6835_pitch_sq * 0.5;

    color("#ea580c")
    difference() {
        union() {
            // Правильная 8-угольная база (вершины строго на 0°, 45°, 90°, ..., 315°)
            linear_extrude(height = base_t)
                polygon(points = [for (k = [0:7]) [r_vert * cos(k * 45), r_vert * sin(k * 45)]]);
            // 4 выносные стойки под плату энкодера MT6835 (квадрат 17.50 × 17.50 мм)
            for (ex = [-hp, hp]) for (ey = [-hp, hp]) {
                translate([ex, ey, base_t]) cylinder(d1 = 6.4, d2 = 5.2, h = 1.2);
                translate([ex, ey, base_t + 1.2]) cylinder(d = 5.2, h = standoff_h - 1.2);
            }
        }
        // Центральное окно свободного вращения чашки магнита 6×2 мм
        translate([0, 0, -0.5]) cylinder(d = bore_d, h = base_t + 1.0);

        // 4 радиальных паза с потаем под винты в статор гимбала (0°, 90°, 180°, 270°)
        for (k = [0:3]) {
            rotate([0, 0, k * 90]) {
                hull() {
                    translate([stator_r_min, 0, -0.5]) cylinder(d = stator_screw_d, h = base_t + 1.0);
                    translate([stator_r_max, 0, -0.5]) cylinder(d = stator_screw_d, h = base_t + 1.0);
                }
                hull() {
                    translate([stator_r_min, 0, base_t - 1.3]) cylinder(d = stator_screw_d + 2.4, h = 2.0);
                    translate([stator_r_max, 0, base_t - 1.3]) cylinder(d = stator_screw_d + 2.4, h = 2.0);
                }
            }
        }

        // 4 отверстия Ø2.0 мм в выносных стойках под немагнитные винты М2 платы MT6835
        for (ex = [-hp, hp]) for (ey = [-hp, hp]) {
            translate([ex, ey, -0.5]) cylinder(d = 2.0, h = base_t + standoff_h + 1.0);
        }
    }
}

module part_oct_encoder_mount_2805() {
    // Под статор 2805: пазы М2.5 от Ø16 до Ø19 мм (R = 8.0..9.5 мм), вынос стоек 5.4 мм
    part_octagonal_encoder_mount(15.5, 2.80, 13.6, 8.0, 9.5, 2.65, 5.40);
}

module part_oct_encoder_mount_2204() {
    // Под статор 2204: пазы М2 от Ø12 до Ø16 мм (R = 6.0..8.0 мм), вынос стоек 4.6 мм
    part_octagonal_encoder_mount(14.8, 2.60, 12.6, 6.0, 8.0, 2.20, 4.60);
}

// ============================================================================
// ДЕТАЛИ 30 и 32: ПЕЧАТНЫЕ ПОЛЫЕ ВАЛЫ С ГНЕЗДОМ ПОД МАГНИТ Ø6.0 × 2.0 ММ
// ============================================================================
module part_printed_magnet_shaft_2805(with_magnet = true) {
    color("#ea580c")
    difference() {
        union() {
            translate([0, 0, -2.20]) cylinder(d = 21.0, h = 2.20);
            cylinder(d = 5.20, h = 17.15);
            translate([0, 0, 17.15]) cylinder(d = 9.0, h = 3.05);
        }
        // Гнездо Ø6.15 × 1.85 мм под диаметральный магнит 6×2 мм
        translate([0, 0, 18.35]) cylinder(d = magnet_6x2_d + magnet_pocket_tol, h = 2.5);
        // Сквозной вентиляционный/выталкивающий канал Ø2.0 мм
        translate([0, 0, -3.0]) cylinder(d = 2.0, h = 23.0);
        // 4 отверстия Ø2.15 мм на BCD Ø16.0 мм под крепление к ротору 2805
        for (k = [0:3]) {
            rotate([0, 0, 45 + k * 90])
                translate([8.0, 0, -3.0]) cylinder(d = 2.15, h = 4.0);
        }
    }
    if (with_magnet) {
        color("#cbd5e1") translate([0, 0, 18.35]) cylinder(d = magnet_6x2_d, h = magnet_6x2_h);
    }
}

module part_printed_magnet_shaft_2204(with_magnet = true) {
    color("#ea580c")
    difference() {
        union() {
            translate([0, 0, -0.80]) cylinder(d = 16.5, h = 0.80);
            cylinder(d = 3.20, h = 16.05);
            translate([0, 0, 16.05]) cylinder(d = 8.8, h = 2.25);
        }
        // Гнездо Ø6.15 × 1.85 мм под диаметральный магнит 6×2 мм
        translate([0, 0, 16.45]) cylinder(d = magnet_6x2_d + magnet_pocket_tol, h = 2.5);
        // Осевой канал Ø1.55 мм под армирующий латунный/карбоновый штифт Ø1.5 мм
        translate([0, 0, -2.0]) cylinder(d = 1.55, h = 20.0);
        // 4 отверстия Ø2.15 мм на BCD Ø12.0 мм под крепление между курком и ротором 2204
        for (k = [0:3]) {
            rotate([0, 0, 45 + k * 90])
                translate([6.0, 0, -2.0]) cylinder(d = 2.15, h = 3.0);
        }
    }
    if (with_magnet) {
        color("#cbd5e1") translate([0, 0, 16.45]) cylinder(d = magnet_6x2_d, h = magnet_6x2_h);
    }
}

// ============================================================================
// ДЕТАЛЬ 33: МОДУЛЬНАЯ КАССЕТА-КРЕПЛЕНИЕ DRV8316CT + ESP32-S3 SUPERMINI (2 шт.)
// ============================================================================
module part_modular_foc_node_mount() {
    // Нижняя вентилируемая рама 29.6 × 30.4 мм
    color("#1e293b")
    difference() {
        translate([-14.8, -15.2, 0.0]) cube([29.6, 30.4, 1.8]);
        translate([ -8.8, -11.0, -0.5]) cube([17.6, 22.0, 2.8]);
    }
    // 2 открытые крепёжные проушины М3 спереди (доступ отвёрткой сверху без снятия плат)
    color("#ea580c")
    for (mx = [-9.5, 9.5]) {
        translate([mx, -14.8, 0.0])
        difference() {
            cylinder(d = 5.6, h = 2.2);
            translate([0, 0, -0.5]) cylinder(d = 3.2, h = 3.2);
        }
    }
    // 4 стойки М2 на квадрате 22.00 × 22.00 мм под драйвер SuperMini DRV8316CT
    color("#ea580c")
    for (dx = [-11.0, 11.0]) for (dy = [-11.0, 11.0]) {
        translate([dx, dy, 1.8])
        difference() {
            cylinder(d = 4.6, h = 0.6);
            translate([0, 0, -2.0]) cylinder(d = 2.0, h = 3.2);
        }
    }
    // 4 угловые колонны + поперечины второго яруса (оставляют туннель обдува радиатора DRV8316!)
    color("#1e293b") {
        for (px = [-13.6, 13.6]) for (py = [-14.0, 14.0]) {
            translate([px - 1.2, py - 1.2, 1.8]) cube([2.4, 2.4, 14.0]);
        }
        translate([-14.8, -15.2, 14.2]) cube([2.4, 30.4, 1.6]);
        translate([ 12.4, -15.2, 14.2]) cube([2.4, 30.4, 1.6]);
    }
    // Верхние C-образные салазки с защёлкой под безвинтовую плату ESP32-S3 SuperMini (18.0 × 23.5 мм)
    color("#ea580c") {
        for (s = [-1, 1]) {
            ya = min(s * 8.15, s * 11.4);
            yw = min(s * 9.18, s * 11.4);
            translate([-13.5, ya, 14.6]) cube([27.0, 3.25, 1.2]);
            translate([-13.5, yw, 15.8]) cube([27.0, 2.22, 2.8]);
            translate([-11.0, ya, 17.65]) cube([22.0, 3.25, 0.95]);
        }
        // Передний упор с окном под USB-C и задняя упругая защёлка
        translate([-14.2, -11.4, 15.8]) cube([1.4, 5.9, 2.8]);
        translate([-14.2,   5.5, 15.8]) cube([1.4, 5.9, 2.8]);
        translate([ 12.2,  -4.0, 14.6]) cube([1.4, 8.0, 3.8]);
    }
}

module subassembly_foc_cassette() {
    part_modular_foc_node_mount();
    translate([0, 0,  2.4]) model_drv8316ct();
    translate([0, 0, 15.8]) model_esp32_s3_supermini();
}

// ------------------- Детали узла скобы газа/тормоза (24, 34, 35) -------------------
module part_dual_action_trigger() {
    // 1) Ступица Ø17.4 × 7.20 мм (4× М2 на BCD Ø12.00 мм)
    color("#1e293b")
    rotate([-90, 0, 0])
    translate([0, 0, -3.60])
    difference() {
        cylinder(d = 17.40, h = 7.20);
        translate([0, 0, -0.5]) cylinder(d = 4.20, h = 8.20);
        for (k = [0:3]) {
            ang = 45 + k * 90;
            translate([6.0 * cos(ang), 6.0 * sin(ang), -0.5]) cylinder(d = 2.15, h = 8.20);
        }
    }
    // 2) Верхний кулачок механического safety-упора (±30.0° = ±15.8 мм)
    color("#ea580c")
    hull() {
        translate([-3.0, -2.8,  7.8]) cube([6.0, 5.6, 0.6]);
        translate([-2.1, -2.8, 10.9]) cube([4.2, 5.6, 0.6]);
    }
    // 3) Скелетонизированная двухстоечная шейка Colt 2011 + П-образная направляющая скобы тормоза
    color("#1e293b") {
        hull() {
            translate([-6.6, -3.5,  -6.0]) cube([3.4, 7.0, 0.4]);
            translate([-10.4, -3.5, -19.8]) cube([3.6, 7.0, 0.4]);
        }
        hull() {
            translate([2.5, -3.5,  -6.2]) cube([3.3, 7.0, 0.4]);
            translate([3.9, -3.5, -17.8]) cube([3.6, 7.0, 0.4]);
        }
        difference() {
            translate([-9.6, -4.20, -20.2]) cube([18.2, 8.40, 4.10]);
            translate([-2.0, -2.85, -18.35]) cube([11.2, 5.70, 3.0]);
            translate([ 3.6,  0.0,  -20.5]) cylinder(d = 2.5, h = 3.0);
        }
    }
    // 4) Вогнутая анатомическая спинка газа (R_in = 15.0 мм вокруг cx = +7.5, cz = -31.5) + 7 рифлей
    color("#1e293b")
    translate([7.5, 4.20, -31.5])
    rotate([90, 0, 0])
    linear_extrude(height = 8.40)
    polygon(points = concat(
        [for (i = [0:14]) let(a = 139 + i * (78 / 14)) [15.0 * cos(a), 15.0 * sin(a)]],
        [for (i = [14:-1:0]) let(a = 139 + i * (78 / 14)) [18.4 * cos(a), 18.4 * sin(a)]]
    ));
    color("#ea580c")
    for (k = [0:6]) {
        a = 154 + k * 8.5;
        translate([7.5 + 14.8 * cos(a), 0, -31.5 + 14.8 * sin(a)])
            rotate([0, -(a - 180), 0])
            translate([-0.35, -3.1, -0.4]) cube([0.7, 6.2, 0.8]);
    }
}

module part_trigger_brake_bow(adj_mm = 0.0) {
    dx = min(3.5, max(-2.5, adj_mm));
    color("#dc2626") {
        // Направляющий ползун со сквозным пазом 2.70 × 6.80 мм под винт М2.5
        difference() {
            union() {
                translate([-1.2 + dx, -2.75, -18.30]) cube([10.6, 5.50, 2.25]);
                translate([-1.2 + dx, -4.10, -16.05]) cube([10.6, 8.20, 1.20]);
            }
            translate([0.2 + dx, -1.35, -19.0]) cube([6.80, 2.70, 5.0]);
        }
        // Серповидная передняя дуга тормоза NB4+ (R_in = 13.0 мм вокруг cx = -4.5 + dx, cz = -29.8)
        translate([-4.5 + dx, 4.10, -29.8])
        rotate([90, 0, 0])
        linear_extrude(height = 8.20)
        polygon(points = concat(
            [for (i = [0:14]) let(b = 52 - i * (106 / 14)) [13.0 * cos(b), 13.0 * sin(b)]],
            [for (i = [14:-1:0]) let(b = 52 - i * (106 / 14)) [16.2 * cos(b), 16.2 * sin(b)]]
        ));
    }
}

module part_trigger_608zz_spindle() {
    color("#ea580c")
    difference() {
        union() {
            cylinder(d = 16.50, h = 0.70);
            translate([0, 0, 0.70]) cylinder(d = 10.80, h = 0.60);
            translate([0, 0, 1.30]) cylinder(d = 8.00,  h = 6.50);
            translate([0, 0, 7.80]) cylinder(d1 = 8.00, d2 = 6.90, h = 0.50);
        }
        translate([0, 0, -0.5]) cylinder(d = 3.10, h = 9.5);
        for (k = [0:3]) {
            ang = 45 + k * 90;
            translate([6.0 * cos(ang), 6.0 * sin(ang), -0.5]) cylinder(d = 2.15, h = 2.0);
        }
    }
}

module part_steering_wheel_compact_56mm() {
    color("#0f172a")
    translate([0, 0, -15.5])
    difference() {
        cylinder(d = steer_wheel_od, h = 16.8);
        translate([0, 0, -0.5]) cylinder(d = 47.2, h = 17.8);
    }
    color("#0f172a")
    for (zf = [-17.3, 1.3]) {
        translate([0, 0, zf])
        difference() {
            cylinder(d = 53.2, h = 1.6);
            translate([0, 0, -0.5]) cylinder(d = 47.2, h = 2.6);
        }
    }
    color("#1e293b")
    translate([0, 0, -15.5])
    difference() {
        cylinder(d = 47.2, h = 18.2);
        translate([0, 0, -0.5]) cylinder(d = 41.0, h = 19.2);
    }
    color("#ea580c")
    translate([0, 0, 2.0])
    difference() {
        cylinder(d = 47.4, h = 1.1);
        translate([0, 0, -0.5]) cylinder(d = 43.2, h = 2.1);
    }
    color("#1e293b")
    for (i = [0:4]) {
        rotate([0, 0, -90 + i * 72])
            translate([26.8, -2.1, -10.5]) cube([4.4, 4.2, 11.5]);
    }
    color("#1e293b") cylinder(d = 20.0, h = 3.2);
    color("#cbd5e1")
    for (i = [0:7]) {
        rotate([0, 0, i * 45])
            translate([9.2, -1.25, 1.0]) cube([12.0, 2.5, 2.1]);
    }
}

module part_mini_joystick_2axis() {
    color("#14532d") translate([-9.5, -9.5, -11.5]) cube([19.0, 19.0, 1.6]);
    color("#64748b") translate([-8.0, -8.0,  -9.9]) cube([16.0, 16.0, 9.4]);
    color("#1e293b") translate([0, 0, -1.0]) cylinder(d1 = 12.4, d2 = 7.0, h = 4.2);
    color("#0f172a") translate([0, 0,  2.5]) cylinder(d = 3.8, h = 5.5);
    color("#0f172a") translate([0, 0,  7.5]) cylinder(d1 = 9.0, d2 = 15.6, h = 3.3);
    color("#ea580c") translate([0, 0, 10.5])
        difference() {
            cylinder(d = 15.6, h = 1.6);
            translate([0, 0, -0.5]) cylinder(d = 12.2, h = 2.6);
        }
}

module part_external_steering_bracket() {
    color("#1e293b")
    hull() {
        translate([21.0, -28.8, steer_axis_z]) rotate([90, 0, 0]) cylinder(d1 = 21.0, d2 = 15.0, h = 6.5);
        translate([75.0, -28.8, steer_axis_z]) rotate([90, 0, 0]) cylinder(d1 = 21.0, d2 = 15.0, h = 6.5);
    }
    color("#1e293b")
    translate([steer_axis_x, -29.5, steer_axis_z])
        rotate([90, 0, 0])
        difference() {
            cylinder(d = 38.5, h = 11.5);
            translate([0, 0, -0.5]) cylinder(d = 34.4, h = 12.5);
        }
}

module part_base_swappable_aux_plate_local() {
    color("#0f172a")
    difference() {
        translate([-26.0, -28.0, 0.0]) cube([52.0, 56.0, 3.0]);
        translate([0.0, 14.5, -0.5]) cylinder(d = 13.0, h = 4.0);
        translate([-8.5, -14.5, -0.5]) cylinder(d = 6.2, h = 4.0);
        translate([ 9.5, -14.5, -0.5]) cylinder(d = 6.2, h = 4.0);
        for (cx = [-21.5, 21.5]) for (cy = [-23.5, 23.5]) {
            translate([cx, cy, -0.5]) cylinder(d = 3.2, h = 4.0);
        }
    }
    color("#ea580c") {
        translate([-26.0, -28.0, 3.0]) cube([52.0, 1.3, 0.5]);
        translate([-26.0,  26.7, 3.0]) cube([52.0, 1.3, 0.5]);
    }
}

module grip_solid_slice(z, inset) {
    xb = grip_x_back(z) + inset;
    xf = grip_x_front(z) - inset;
    yh = max(2.0, grip_y_half(z) - inset);
    ch = max(1.0, 4.8 - inset * 0.45);
    translate([0, 0, z])
    linear_extrude(height = 0.2)
        polygon(points = [
            [xb, -(yh - ch)], [xb + ch, -yh], [xf - ch, -yh], [xf, -(yh - ch)],
            [xf,  (yh - ch)], [xf - ch,  yh], [xb + ch,  yh], [xb,  (yh - ch)]
        ]);
}

module colt2011_grip_shell_full() {
    steps = 16;
    difference() {
        union() {
            for (i = [0 : steps - 1]) {
                hull() {
                    grip_solid_slice(grip_z_min + (grip_z_max - grip_z_min) * (i / steps), 0.0);
                    grip_solid_slice(grip_z_min + (grip_z_max - grip_z_min) * ((i + 1) / steps), 0.0);
                }
            }
        }
        for (i = [0 : steps - 1]) {
            hull() {
                grip_solid_slice(grip_z_min - 0.5 + (grip_z_max - grip_z_min + 1.0) * (i / steps), grip_wall_t);
                grip_solid_slice(grip_z_min - 0.5 + (grip_z_max - grip_z_min + 1.0) * ((i + 1) / steps), grip_wall_t);
            }
        }
    }
}

module upper_solid_slice(x, inset) {
    rear_t = (x < -30.0) ? min(1.0, max(0.0, (-30.0 - x) / (-30.0 - upper_x0))) : 0.0;
    deck_slope = (x > 53.0) ? min(1.0, max(0.0, (x - 53.0) / (105.0 - 53.0))) * 8.5 : 0.0;
    nose_t = (x > 105.0) ? min(1.0, max(0.0, (x - 105.0) / (upper_x1 - 105.0))) : 0.0;
    yh = max(6.0, upper_half_y - pow(rear_t, 2) * 7.0 - pow(nose_t, 2) * 8.5 - inset);
    zb = upper_z0 + pow(rear_t, 2) * 7.0 + pow(nose_t, 2) * 8.0 + inset;
    zt = max(zb + 10.0, upper_z1 - pow(rear_t, 2) * 8.0 - deck_slope - pow(nose_t, 2) * 14.0 - inset);
    ch = max(2.0, 6.0 - inset * 0.35);

    translate([x, 0, 0])
    rotate([0, 90, 0])
    linear_extrude(height = 0.25)
        polygon(points = [
            [-zb, -(yh - ch)], [-(zb + ch), -yh], [-(zt - ch), -yh], [-zt, -(yh - ch)],
            [-zt,  (yh - ch)], [-(zt - ch),  yh], [-(zb + ch),  yh], [-zb,  (yh - ch)]
        ]);
}

module smooth_upper_hull_full() {
    steps = 22;
    difference() {
        union() {
            for (i = [0 : steps - 1]) {
                hull() {
                    upper_solid_slice(upper_x0 + (upper_x1 - upper_x0) * (i / steps), 0.0);
                    upper_solid_slice(upper_x0 + (upper_x1 - upper_x0) * ((i + 1) / steps), 0.0);
                }
            }
        }
        for (i = [0 : steps - 1]) {
            hull() {
                upper_solid_slice(upper_x0 + wall_t + (upper_x1 - upper_x0 - 2 * wall_t) * (i / steps), wall_t);
                upper_solid_slice(upper_x0 + wall_t + (upper_x1 - upper_x0 - 2 * wall_t) * ((i + 1) / steps), wall_t);
            }
        }
        translate([m5dial_horiz_x, 0.0, upper_z1 - wall_t - 4.0]) cylinder(d = 45.0, h = wall_t + 8.0);
        for (sy = [-perm_toggle_y, perm_toggle_y]) {
            translate([perm_toggle_x, sy, upper_z1 - wall_t - 2.0]) cylinder(d = 6.2, h = wall_t + 4.0);
        }
        translate([-14.0, -18.0, upper_z0 - 1.0]) cube([36.0, 36.0, wall_t + 4.0]);
        translate([ 22.0,  -6.0, upper_z0 - 1.0]) cube([56.0, 12.0, wall_t + 4.0]);
    }
}

module part_colt2011_half_shell(side = 1) {
    y_clip0 = (side > 0) ? 0.0 : -65.0;
    intersection() {
        translate([-120, y_clip0, 30]) cube([280, 65.0, 175]);
        union() {
            color("#1e293b") colt2011_grip_shell_full();
            color("#1e293b") smooth_upper_hull_full();
            color("#ea580c")
            for (rib = [0:6]) {
                zr = 48.0 + rib * 8.6;
                translate([grip_center_x(zr + 2.75), side * grip_y_half(zr + 2.75), zr + 2.75])
                    cube([25.6, 1.1, 5.5], center = true);
            }
            color("#1e293b") {
                hull() {
                    translate([22.0, -8.0, 100.0]) cube([4.0, 16.0, 4.6]);
                    translate([88.0, -8.0, 100.0]) cube([4.0, 16.0, 4.6]);
                }
                hull() {
                    translate([88.0, -8.0, 100.0]) cube([4.6, 16.0, 4.6]);
                    translate([99.5, -8.0, upper_z0]) cube([4.6, 16.0, 4.6]);
                }
            }
        }
    }
}

module base_solid_slice(x, inset) {
    yb = max(6.0, base_y_bot_at(x) - inset);
    yt = max(6.0, base_y_top_at(x) - inset);
    zb = inset;
    zt = max(zb + 4.0, base_z_top_at(x) - inset);
    translate([x, 0, 0])
    rotate([0, 90, 0])
    linear_extrude(height = 0.25)
        polygon(points = [
            [-zb, -(yb - 3.2)], [-(zb + 3.2), -yb], [-(zt - 3.0), -yt], [-zt, -(yt - 3.4)],
            [-zt,  (yt - 3.4)], [-(zt - 3.0),  yt], [-(zb + 3.2),  yb], [-zb,  (yb - 3.2)]
        ]);
}

module part_colt2011_battery_base(half_cut = false) {
    y0 = half_cut ? 0.0 : -50.0;
    y_span = half_cut ? 50.0 : 100.0;
    steps = 18;
    intersection() {
        translate([base_x0 - 2, y0, -1]) cube([base_x1 - base_x0 + 4, y_span, 40]);
        color("#1e293b")
        difference() {
            union() {
                for (i = [0 : steps - 1]) {
                    hull() {
                        base_solid_slice(base_x0 + (base_x1 - base_x0) * (i / steps), 0.0);
                        base_solid_slice(base_x0 + (base_x1 - base_x0) * ((i + 1) / steps), 0.0);
                    }
                }
            }
            for (i = [0 : steps - 1]) {
                hull() {
                    base_solid_slice(base_x0 + wall_t + (base_x1 - base_x0 - 2 * wall_t) * (i / steps), wall_t);
                    base_solid_slice(base_x0 + wall_t + (base_x1 - base_x0 - 2 * wall_t) * ((i + 1) / steps), wall_t);
                }
            }
            translate([-46.0, -16.5, base_z_rear - wall_t - 1.5]) cube([56.0, 33.0, wall_t + 3.0]);
            translate([47.0, 0.0, base_z_top_at(47.0) - 1.5])
                rotate([0, base_slope_deg, 0])
                translate([-26.0, -28.0, -4.0]) cube([52.0, 56.0, 10.0]);
            translate([base_x0 - 1.0,  10.0, 4.0]) cube([wall_t + 3.0, 12.0, 7.2]);
            translate([base_x0 - 1.0, -24.6, 9.5]) cube([wall_t + 3.0, 21.2, 15.0]);
        }
    }
}

// ------------------- Полная 3D-укладка всех 29 узлов -------------------
module packaged_internals(travel_mm = 0.0) {
    // 1. АКБ и электроника широкого скошенного основания
    translate([-22.1,  0.0, 42.0]) rotate([0, grip_tilt_deg, 0]) model_cell_26650();
    translate([ -4.0, 32.6, 16.6]) rotate([90, 0, 0]) model_cell_26650();
    translate([ 22.0,  0.0,  3.2]) rotate([0, 0, 90]) model_bms_2s_blue();
    translate([ 22.5,  0.0, 12.0]) rotate([0, 0, 90]) model_cd74hc4067();
    translate([-43.5, 16.0,  4.0]) rotate([0, 0, 180]) model_lx_usc_v2();
    translate([-38.0, 16.0, 17.5]) model_ina226();
    translate([-60.0, -14.0, -3.8])
        translate([0, 0, 21.0]) rotate([0, -90, 0]) translate([0, 0, -21.0])
        rotate([0, 0, 90]) model_rocker_kcd1();

    translate([47.0, 14.5, base_z_top_at(47.0) + 1.5])
        rotate([0, base_slope_deg, 0]) part_mini_joystick_2axis();
    for (bx = [41.5, 57.5]) {
        translate([bx, -14.5, base_z_top_at(bx) - 2.0])
            rotate([0, base_slope_deg, 0]) translate([0, 0, -15.4]) model_toggle_mts102();
    }

    // 2. РУЛЕВОЙ УЗЕЛ 2805 + 8-УГОЛЬНАЯ ПЛОЩАДКА + ПЕЧАТНЫЙ ВАЛ 6×2 + MT6835 #1
    translate([steer_axis_x, -31.15, steer_axis_z]) rotate([ 90, 0, 0]) model_mt6835_pcb_only();
    translate([steer_axis_x, -41.00, steer_axis_z]) rotate([-90, 0, 0]) part_oct_encoder_mount_2805();
    translate([steer_axis_x, -41.10, steer_axis_z]) rotate([ 90, 0, 0]) model_motor_2805();
    translate([steer_axis_x, -55.30, steer_axis_z]) rotate([-90, 0, 0]) part_printed_magnet_shaft_2805(true);
    translate([steer_axis_x, -57.55, steer_axis_z]) rotate([ 90, 0, 0]) part_steering_wheel_compact_56mm();

    // 3. ДВУХОПОРНЫЙ УЗЕЛ СКОБЫ ГАЗА/ТОРМОЗА (608ZZ + ЦАПФА 35 + КУРОК 24 + СКОБА 34 + ВАЛ 32 + 2204 + MT6835 #2)
    clamped = min(trig_max_travel_mm, max(-trig_max_travel_mm, travel_mm));
    t_deg = asin(clamped / trig_radius_mm);
    translate([trig_pivot_x, 0.0, trig_pivot_z]) rotate([0, t_deg, 0]) {
        part_dual_action_trigger();
        part_trigger_brake_bow(trigger_bow_adj_mm);
        color("#cbd5e1") translate([3.6, 0, -14.85]) cylinder(d = 4.4, h = 1.55);
    }
    translate([trig_pivot_x, -3.65, trig_pivot_z]) rotate([0, t_deg, 0]) rotate([90, 0, 0]) part_trigger_608zz_spindle();
    translate([trig_pivot_x, -4.95, trig_pivot_z]) rotate([90, 0, 0]) model_bearing_608zz();
    translate([trig_pivot_x, 4.45, trig_pivot_z]) rotate([0, t_deg, 0]) rotate([-90, 0, 0]) part_printed_magnet_shaft_2204(true);
    translate([trig_pivot_x, 17.80, trig_pivot_z]) rotate([ 90, 0, 0]) model_motor_2204();
    translate([trig_pivot_x, 17.90, trig_pivot_z]) rotate([-90, 0, 0]) part_oct_encoder_mount_2204();
    translate([trig_pivot_x, 26.75, trig_pivot_z]) rotate([ 90, 0, 0]) model_mt6835_pcb_only();

    // 4. ДВЕ МОДУЛЬНЫЕ КАССЕТЫ DRV8316CT + ESP32-S3 SUPERMINI + M5DIAL НА ОСИ РУКОЯТКИ
    translate([-19.5, -9.2, 135.2]) subassembly_foc_cassette();
    translate([ 15.5, -9.2, 135.2]) subassembly_foc_cassette();

    translate([m5dial_horiz_x, 0.0, m5dial_horiz_z]) model_m5dial();
    for (sy = [-perm_toggle_y, perm_toggle_y]) {
        translate([perm_toggle_x, sy, upper_z1 - 15.4]) model_toggle_mts102();
    }

    translate([-17.0,  18.2, 145.0]) rotate([-90, 0, 0]) model_weact_tps5450();
    translate([ 15.5,  16.0, 136.0]) model_weact_dcm1();
    translate([ 96.5,  13.6, 138.0]) model_mt3608();
    translate([ 96.5, -13.6, 138.0]) model_mt3608();
    translate([ 93.5, -13.6, 153.2]) model_protection_passives();
}

// ------------------- Диспетчер отображения -------------------
if (view_mode == "cutaway") {
    part_colt2011_half_shell(1);
    part_colt2011_battery_base(true);
    part_external_steering_bracket();
    packaged_internals(trigger_travel_mm);
} else if (view_mode == "full") {
    part_colt2011_half_shell(1);
    part_colt2011_half_shell(-1);
    part_colt2011_battery_base(false);
    part_external_steering_bracket();
    translate([47.0, 0.0, base_z_top_at(47.0) - 1.2])
        rotate([0, base_slope_deg, 0]) part_base_swappable_aux_plate_local();
    packaged_internals(trigger_travel_mm);
} else if (view_mode == "internals") {
    packaged_internals(trigger_travel_mm);
} else if (view_mode == "subassy_trigger_bow") {
    part_dual_action_trigger();
    part_trigger_brake_bow(trigger_bow_adj_mm);
    color("#cbd5e1") translate([3.6, 0, -14.85]) cylinder(d = 4.4, h = 1.55);
    translate([0, -3.65, 0]) rotate([90, 0, 0]) part_trigger_608zz_spindle();
    translate([0, -4.95, 0]) rotate([90, 0, 0]) model_bearing_608zz();
    translate([0,  4.45, 0]) rotate([-90, 0, 0]) part_printed_magnet_shaft_2204(true);
    translate([0, 17.80, 0]) rotate([ 90, 0, 0]) model_motor_2204();
    translate([0, 17.90, 0]) rotate([-90, 0, 0]) part_oct_encoder_mount_2204();
    translate([0, 26.75, 0]) rotate([ 90, 0, 0]) model_mt6835_pcb_only();
} else if (view_mode == "subassy_foc_cassette") {
    subassembly_foc_cassette();
} else if (view_mode == "subassy_2805_encoder") {
    translate([0, 0, 14.2]) rotate([180, 0, 0]) model_motor_2805();
    part_printed_magnet_shaft_2805(true);
    translate([0, 0, 14.25]) part_oct_encoder_mount_2805();
    translate([0, 0, 24.1]) rotate([180, 0, 0]) model_mt6835_pcb_only();
} else if (view_mode == "subassy_2204_exploded") {
    translate([0, 0, 13.3]) rotate([180, 0, 0]) model_motor_2204();
    translate([0, 0, -7.0]) part_printed_magnet_shaft_2204(true);
    translate([0, 0, 21.0]) part_oct_encoder_mount_2204();
    translate([0, 0, 35.6]) rotate([180, 0, 0]) model_mt6835_pcb_only();
} else if (view_mode == "oct_mount_2805") {
    part_oct_encoder_mount_2805();
} else if (view_mode == "shaft_2805") {
    part_printed_magnet_shaft_2805(false);
} else if (view_mode == "oct_mount_2204") {
    part_oct_encoder_mount_2204();
} else if (view_mode == "shaft_2204") {
    part_printed_magnet_shaft_2204(false);
} else if (view_mode == "foc_carrier") {
    part_modular_foc_node_mount();
} else if (view_mode == "left_shell") {
    part_colt2011_half_shell(1);
} else if (view_mode == "right_shell") {
    part_colt2011_half_shell(-1);
} else if (view_mode == "battery_base") {
    part_colt2011_battery_base(false);
} else if (view_mode == "trigger") {
    part_dual_action_trigger();
} else if (view_mode == "brake_bow") {
    part_trigger_brake_bow(trigger_bow_adj_mm);
} else if (view_mode == "trigger_spindle") {
    part_trigger_608zz_spindle();
} else if (view_mode == "steering_wheel") {
    part_steering_wheel_compact_56mm();
} else if (view_mode == "external_bracket") {
    part_external_steering_bracket();
} else if (view_mode == "base_aux_plate") {
    part_base_swappable_aux_plate_local();
} else if (view_mode == "mini_joystick") {
    part_mini_joystick_2axis();
}
