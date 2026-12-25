// ============================================================================
// WheelDongle Rev 2.0 — Параметрическая библиотека 3D-моделей оборудования
// Единицы измерения: миллиметры (1 ед. = 1.0 мм)
// Все габариты и посадочные размеры вынесены в именованные параметры.
// ============================================================================

/* [Выбор детали для отображения / экспорта] */
// "all" — вся раскладка комплекта, либо имя отдельного узла:
part = "all"; // [all, m5dial, esp32_s3_supermini, drv8316ct, mt6835, motor_2805, motor_2204, cell_26650, pack_2s_26650, bms_2s_blue, bms_2s_green, lx_usc_v2, ina226, mt3608, weact_tps5450, weact_dcm1, cd74hc4067, toggle_mts102, rocker_kcd1, bearing_608zz, protection_passives]

$fn = 64;

/* [1. M5Stack M5Dial (K130)] */
m5dial_bezel_d        = 51.0;
m5dial_bezel_h        = 10.3;
m5dial_barrel_d       = 44.6; // под вырез панели Ø45.0 ± 0.2 мм
m5dial_total_h        = 32.3;
m5dial_screen_d       = 32.5;

/* [2. ESP32-S3 SuperMini] */
s3_mini_len           = 23.50;
s3_mini_wid           = 18.00;
s3_mini_pcb_t         = 1.60;
s3_mini_row_pitch     = 15.24;
s3_mini_pin_pitch     = 2.54;

/* [3. SuperMini DRV8316CT FOC Driver] */
drv8316_size          = 27.00;
drv8316_pcb_t         = 1.60;
drv8316_hole_pitch    = 22.00;
drv8316_hole_d        = 2.20;
drv8316_heatsink_w    = 9.00;
drv8316_heatsink_h    = 5.00;

/* [4. LIZAO MT6835 Magnetic Encoder] */
mt6835_size           = 22.50;
mt6835_pcb_t          = 1.60;
mt6835_hole_pitch     = 17.50;
mt6835_hole_d         = 2.20;
mt6835_mag_d          = 6.00;
mt6835_mag_h          = 2.50;
mt6835_air_gap        = 1.00;

/* [5. BLDC Gimbal 2805 140KV (Руль)] */
m2805_outer_d         = 34.50;
m2805_total_h         = 14.20;
m2805_bore_d          = 5.40;
m2805_stator_bcd1     = 16.00;
m2805_stator_bcd2     = 19.00;
m2805_rotor_bcd       = 16.00;

/* [6. BLDC Gimbal 2204 260KV (Курок)] */
m2204_outer_d         = 28.00;
m2204_total_h         = 13.30;
m2204_bore_d          = 3.40;
m2204_stator_bcd1     = 12.00;
m2204_stator_bcd2     = 16.00;
m2204_rotor_bcd       = 12.00;

/* [7-8. Аккумуляторы 26650 и сборка 2S] */
cell_26650_d          = 26.40;
cell_26650_h          = 65.20;
holder_2s_len         = 56.50;
holder_2s_wid         = 29.00;
holder_2s_band_h      = 9.00;
holder_2s_pitch       = 27.50;

/* [9-10. Платы защиты 2S BMS 20A (Синяя №1 и Зелёная №2 HW-391)] */
bms_len               = 48.00;
bms_wid               = 20.00;
bms_pcb_t             = 1.60;

/* [11. Зарядный модуль LX-USC-V2 (IP2326)] */
lx_len                = 31.00;
lx_wid                = 18.00;
lx_pcb_t              = 1.60;

/* [12. Датчик тока и напряжения INA226 (CJMCU-226)] */
ina226_len            = 27.00;
ina226_wid            = 20.00;
ina226_pcb_t          = 1.60;
ina226_mount_d        = 3.20;

/* [13. Повышающий DC-DC MT3608] */
mt3608_len            = 36.50;
mt3608_wid            = 17.00;
mt3608_pcb_t          = 1.60;
mt3608_trim_h         = 10.00;

/* [14. WeAct Buck TPS5450 (5V @ 5A)] */
tps5450_len           = 33.80;
tps5450_wid           = 18.00;
tps5450_pcb_t         = 1.60;

/* [15. WeAct Buck DCM1 (LGS5148, 3.3V @ 0.6A)] */
dcm1_len              = 18.00;
dcm1_wid              = 11.22;
dcm1_pcb_t            = 1.60;

/* [16. Мультиплексор CD74HC4067 (16 каналов)] */
mux_len               = 40.60;
mux_wid               = 17.80;
mux_pcb_t             = 1.60;
mux_row_pitch         = 15.24;

/* [17-19. Тумблеры, выключатель питания и опорный подшипник] */
mts_body_l            = 13.20;
mts_body_w            = 8.00;
mts_body_h            = 10.00;
mts_bushing_d         = 6.00;
mts_bushing_h         = 8.80;
mts_lever_h           = 12.00;

kcd1_cutout_l         = 20.80;
kcd1_cutout_w         = 14.60;
kcd1_flange_l         = 23.00;
kcd1_flange_w         = 17.00;
kcd1_body_depth       = 19.00;

brg_608_od            = 22.00;
brg_608_id            = 8.00;
brg_608_w             = 7.00;

// ------------------- Вспомогательные примитивы -------------------

module rounded_pcb(l, w, t, r = 1.2) {
    linear_extrude(height = t)
        offset(r = r)
            square([max(0.2, l - 2*r), max(0.2, w - 2*r)], center = true);
}

module usb_c_receptacle() {
    color("#cbd5e1")
    translate([0, 0, 1.6])
        cube([7.4, 8.9, 3.2], center = true);
}

// ------------------- 1. M5Stack M5Dial -------------------
module model_m5dial() {
    barrel_h = m5dial_total_h - m5dial_bezel_h;
    // Задний посадочный корпус Ø44.6 мм
    color("#1e293b")
    difference() {
        cylinder(d = m5dial_barrel_d, h = barrel_h);
        // Ниши разъёмов сзади
        translate([0, -13, -0.1]) cube([10, 8, 5], center = true);
    }
    // Разъёмы сзади: USB-C + Port A (красный) + Port B (чёрный)
    color("#94a3b8") translate([0, 13, 2.0]) cube([9.0, 6.5, 3.4], center = true);
    color("#dc2626") translate([-9.5, -10, 3.0]) cube([8.2, 6.2, 6.0], center = true);
    color("#0f172a") translate([9.5, -10, 3.0]) cube([8.2, 6.2, 6.0], center = true);

    // Переднее поворотное кольцо-энкодер Ø51.0 мм
    color("#ea580c")
    translate([0, 0, barrel_h])
    difference() {
        cylinder(d = m5dial_bezel_d, h = m5dial_bezel_h);
        translate([0, 0, m5dial_bezel_h - 1.2])
            cylinder(d = m5dial_screen_d + 2.0, h = 2.0);
    }
    // Экран GC9A01 1.28"
    color("#020617")
    translate([0, 0, m5dial_total_h - 1.1])
        cylinder(d = m5dial_screen_d, h = 1.15);
}

// ------------------- 2. ESP32-S3 SuperMini -------------------
module model_esp32_s3_supermini() {
    difference() {
        color("#111827") rounded_pcb(s3_mini_len, s3_mini_wid, s3_mini_pcb_t, 1.0);
        for (ix = [0:8], side = [-1, 1]) {
            px = -10.16 + ix * s3_mini_pin_pitch;
            py = side * (s3_mini_row_pitch / 2);
            translate([px, py, -0.5]) cylinder(d = 1.0, h = 3.0);
        }
    }
    // USB-C с выступом 1.5 мм
    translate([-s3_mini_len/2 + 2.2, 0, s3_mini_pcb_t])
        rotate([0, 0, 90]) usb_c_receptacle();
    // Чип ESP32-S3 QFN
    color("#334155") translate([1.5, 0, s3_mini_pcb_t + 0.5])
        rotate([0, 0, 45]) cube([7.0, 7.0, 1.0], center = true);
    // Керамическая 2.4 ГГц антенна
    color("#f43f5e") translate([s3_mini_len/2 - 2.2, 0, s3_mini_pcb_t + 0.7])
        cube([2.2, 6.5, 1.4], center = true);
    // Кнопки BOOT / RESET и RGB LED GP48
    color("#e2e8f0") translate([-4.5, 4.2, s3_mini_pcb_t + 0.5]) cube([2.6, 2.0, 1.0], center = true);
    color("#e2e8f0") translate([-4.5, -4.2, s3_mini_pcb_t + 0.5]) cube([2.6, 2.0, 1.0], center = true);
    color("#f8fafc") translate([5.5, 4.2, s3_mini_pcb_t + 0.4]) cube([2.0, 2.0, 0.8], center = true);
}

// ------------------- 3. SuperMini DRV8316CT -------------------
module model_drv8316ct() {
    difference() {
        color("#0f172a") rounded_pcb(drv8316_size, drv8316_size, drv8316_pcb_t, 1.5);
        for (sx = [-1, 1], sy = [-1, 1])
            translate([sx * drv8316_hole_pitch/2, sy * drv8316_hole_pitch/2, -0.5])
                cylinder(d = drv8316_hole_d, h = 3.0);
    }
    // Микросхема DRV8316 + 4-рёберный алюминиевый радиатор
    color("#1e293b") translate([0, -1.0, drv8316_pcb_t + 0.5]) cube([7.0, 5.0, 1.0], center = true);
    color("#cbd5e1") translate([0, -1.0, drv8316_pcb_t + 1.0]) {
        translate([-4.5, -4.5, 0]) cube([drv8316_heatsink_w, drv8316_heatsink_w, 1.4]);
        for (i = [0:3])
            translate([-4.5 + i * 2.6, -4.5, 1.4])
                cube([1.1, drv8316_heatsink_w, drv8316_heatsink_h - 1.4]);
    }
    // Винтовые клеммники: Power (2P, 5.0 мм) и Motor (3P, 3.5 мм)
    color("#16a34a") translate([-7.5, 7.2, drv8316_pcb_t + 4.8]) cube([8.0, 10.2, 9.6], center = true);
    color("#22c55e") translate([-7.5, -7.2, drv8316_pcb_t + 4.2]) cube([7.2, 10.8, 8.4], center = true);
    // Штыревой разъём 2x5 (2.54 мм)
    color("#1e293b") translate([8.5, 0, drv8316_pcb_t + 1.25]) cube([5.1, 12.7, 2.5], center = true);
    color("#eab308") for (ix = [-1, 1], iy = [-2:2])
        translate([8.5 + ix * 1.27, iy * 2.54, drv8316_pcb_t + 4.5])
            cube([0.64, 0.64, 8.5], center = true);
}

// ------------------- 4. LIZAO MT6835 + магнит -------------------
module model_mt6835() {
    difference() {
        color("#064e3b") rounded_pcb(mt6835_size, mt6835_size, mt6835_pcb_t, 1.8);
        for (sx = [-1, 1], sy = [-1, 1])
            translate([sx * mt6835_hole_pitch/2, sy * mt6835_hole_pitch/2, -0.5])
                cylinder(d = mt6835_hole_d, h = 3.0);
    }
    // Чип MT6835 TSSOP-16 строго по центру отверстий 17.5x17.5
    color("#1e293b") translate([0, 0, mt6835_pcb_t + 0.55]) cube([5.0, 4.4, 1.1], center = true);
    // Диаметральный магнит Ø6x2.5 мм на рабочем зазоре 1.0 мм
    color("#e2e8f0")
    translate([0, 0, mt6835_pcb_t + 1.1 + mt6835_air_gap])
        cylinder(d = mt6835_mag_d, h = mt6835_mag_h);
}

// ------------------- 5-6. BLDC Гимбалы 2805 и 2204 -------------------
module gimbal_motor(od, total_h, bore_d, st_bcd1, st_bcd2, rot_bcd) {
    base_h = 3.0;
    bell_h = total_h - base_h - 0.6;
    difference() {
        union() {
            // Фланец статора
            color("#1e293b") cylinder(d = od - 2.0, h = base_h);
            // Медные обмотки статора внутри
            color("#b45309") translate([0, 0, base_h]) cylinder(d = od - 5.5, h = bell_h - 1.5);
            // Внешний колокол ротора
            color("#0f172a") translate([0, 0, base_h + 0.6])
            difference() {
                cylinder(d = od, h = bell_h);
                translate([0, 0, -0.2]) cylinder(d = od - 3.2, h = bell_h - 2.0);
            }
        }
        // Полый вал
        translate([0, 0, -0.5]) cylinder(d = bore_d, h = total_h + 1.0);
        // Крепёжные отверстия статора (снизу)
        for (a = [0, 90, 180, 270]) {
            bcd = (a % 180 == 0) ? st_bcd1 : st_bcd2;
            rotate([0, 0, a]) translate([bcd/2, 0, -0.5]) cylinder(d = 2.4, h = base_h + 1.0);
        }
        // Крепёжные отверстия ротора (сверху)
        for (a = [45, 135, 225, 315])
            rotate([0, 0, a]) translate([rot_bcd/2, 0, total_h - 3.0]) cylinder(d = 2.1, h = 4.0);
    }
}

module model_motor_2805() {
    gimbal_motor(m2805_outer_d, m2805_total_h, m2805_bore_d, m2805_stator_bcd1, m2805_stator_bcd2, m2805_rotor_bcd);
}

module model_motor_2204() {
    gimbal_motor(m2204_outer_d, m2204_total_h, m2204_bore_d, m2204_stator_bcd1, m2204_stator_bcd2, m2204_rotor_bcd);
}

// ------------------- 7-8. 26650 Li-Ion и сборка 2S -------------------
module model_cell_26650() {
    color("#2563eb") cylinder(d = cell_26650_d, h = cell_26650_h - 0.6);
    color("#e2e8f0") translate([0, 0, cell_26650_h - 0.6]) cylinder(d = 14.5, h = 0.6);
}

module model_pack_2s_26650() {
    for (sx = [-1, 1])
        translate([sx * holder_2s_pitch/2, 0, 1.0])
            model_cell_26650();
    // Нижняя и верхняя секции-обоймы 2x26650
    for (zpos = [0, cell_26650_h + 2.0 - holder_2s_band_h]) {
        color("#1e293b")
        translate([0, 0, zpos])
        difference() {
            translate([-holder_2s_len/2, -holder_2s_wid/2, 0])
                cube([holder_2s_len, holder_2s_wid, holder_2s_band_h]);
            for (sx = [-1, 1])
                translate([sx * holder_2s_pitch/2, 0, 1.0])
                    cylinder(d = cell_26650_d + 0.3, h = holder_2s_band_h + 1.0);
        }
    }
    // Никелевая перемычка BM сверху
    color("#cbd5e1") translate([0, 0, cell_26650_h + 1.2]) cube([holder_2s_pitch + 8.0, 8.0, 0.3], center = true);
}

// ------------------- 9-10. Платы 2S BMS 20A -------------------
module model_bms_2s_blue() {
    difference() {
        color("#1d4ed8") rounded_pcb(bms_len, bms_wid, bms_pcb_t, 0.8);
        // Сквозные отверстия B-, BM, B+ слева и P-, P+ справа
        for (py = [-6.5, 0, 6.5]) translate([-bms_len/2 + 3.2, py, -0.5]) cylinder(d = 2.6, h = 3.0);
        for (py = [-5.0, 5.0])    translate([ bms_len/2 - 3.2, py, -0.5]) cylinder(d = 2.8, h = 3.0);
    }
    // 4x TO-252 D4184 MOSFET + 2x R005 + 2x 101 (балансир)
    color("#1e293b") for (ix = [-1, 1], iy = [-1, 1])
        translate([2.0 + ix * 5.5, iy * 4.2, bms_pcb_t + 1.15]) cube([6.6, 6.2, 2.3], center = true);
    color("#0f172a") for (iy = [-1, 1]) {
        translate([-13.0, 4.5 + iy * 2.2, bms_pcb_t + 0.45]) cube([6.3, 3.2, 0.9], center = true);
        translate([-13.0, -5.0 + iy * 2.2, bms_pcb_t + 0.45]) cube([6.3, 3.2, 0.9], center = true);
    }
}

module model_bms_2s_green() {
    color("#15803d") rounded_pcb(bms_len, bms_wid, bms_pcb_t, 0.6);
    color("#1e293b") for (ix = [-1, 1], iy = [-1, 1])
        translate([-4.0 + ix * 5.5, -2.0 + iy * 4.2, bms_pcb_t + 1.15]) cube([6.6, 6.2, 2.3], center = true);
    // Два резистора балансировки 430 (2512) вдоль верхнего края
    color("#0f172a") for (sx = [-1, 1])
        translate([sx * 14.0, 7.2, bms_pcb_t + 0.45]) cube([6.3, 3.2, 0.9], center = true);
}

// ------------------- 11. Зарядный модуль LX-USC-V2 (IP2326) -------------------
module model_lx_usc_v2() {
    difference() {
        color("#0f172a") rounded_pcb(lx_len, lx_wid, lx_pcb_t, 0.8);
        for (py = [-5.5, -1.8, 1.8, 5.5])
            translate([-lx_len/2 + 2.4, py, -0.5]) cylinder(d = 1.6, h = 3.0);
    }
    translate([lx_len/2 - 2.5, 0, lx_pcb_t]) rotate([0, 0, 90]) usb_c_receptacle();
    // Дроссель 2R2 (7x7x4 мм) и IP2326
    color("#475569") translate([2.0, -1.0, lx_pcb_t + 2.0]) cube([7.0, 7.0, 4.0], center = true);
    color("#1e293b") translate([-6.0, -1.0, lx_pcb_t + 0.45]) cube([4.0, 4.0, 0.9], center = true);
}

// ------------------- 12. Датчик INA226 (CJMCU-226) -------------------
module model_ina226() {
    difference() {
        color("#581c87") rounded_pcb(ina226_len, ina226_wid, ina226_pcb_t, 1.0);
        translate([-ina226_len/2 + 3.2, ina226_wid/2 - 3.2, -0.5]) cylinder(d = ina226_mount_d, h = 3.0);
    }
    // Шунт R010/R020 (2512) и чип INA226 MSOP-10
    color("#0f172a") translate([-4.5, 0, ina226_pcb_t + 0.5]) cube([6.3, 3.2, 1.0], center = true);
    color("#1e293b") translate([3.0, 0, ina226_pcb_t + 0.55]) cube([3.2, 4.9, 1.1], center = true);
}

// ------------------- 13. Повышающий DC-DC MT3608 -------------------
module model_mt3608() {
    color("#1d4ed8") rounded_pcb(mt3608_len, mt3608_wid, mt3608_pcb_t, 0.8);
    // Многооборотный потенциометр 3296W с верхним латунным винтом
    color("#2563eb") translate([-3.0, 0, mt3608_pcb_t + mt3608_trim_h/2])
        cube([9.5, 4.8, mt3608_trim_h], center = true);
    color("#eab308") translate([-5.8, 0, mt3608_pcb_t + mt3608_trim_h])
        cylinder(d = 2.3, h = 1.6);
    // Дроссель 220 и диод SS34
    color("#334155") translate([7.5, -1.5, mt3608_pcb_t + 2.2]) cylinder(d = 7.4, h = 4.4);
    color("#0f172a") translate([-2.0, 5.8, mt3608_pcb_t + 1.1]) cube([5.2, 2.7, 2.2], center = true);
}

// ------------------- 14. WeAct Buck TPS5450 (5A) -------------------
module model_weact_tps5450() {
    difference() {
        color("#0f172a") rounded_pcb(tps5450_len, tps5450_wid, tps5450_pcb_t, 0.8);
        translate([-7.5, -6.5, -0.5]) cylinder(d = 2.1, h = 3.0);
        translate([ 7.5,  6.5, -0.5]) cylinder(d = 2.1, h = 3.0);
    }
    color("#64748b") translate([-5.5, 1.0, tps5450_pcb_t + 2.1]) cube([10.0, 10.0, 4.2], center = true);
    color("#1e293b") translate([5.5, 0.5, tps5450_pcb_t + 0.8]) cube([5.0, 6.0, 1.6], center = true);
}

// ------------------- 15. WeAct Buck DCM1 (0.6A) -------------------
module model_weact_dcm1() {
    color("#0f172a") rounded_pcb(dcm1_len, dcm1_wid, dcm1_pcb_t, 0.6);
    color("#475569") translate([2.2, 0, dcm1_pcb_t + 1.2]) cube([4.5, 4.5, 2.4], center = true);
    color("#1e293b") translate([-3.2, 0, dcm1_pcb_t + 0.6]) cube([3.0, 3.0, 1.2], center = true);
}

// ------------------- 16. Мультиплексор CD74HC4067 -------------------
module model_cd74hc4067() {
    difference() {
        color("#1e3a8a") rounded_pcb(mux_len, mux_wid, mux_pcb_t, 0.8);
        for (i = [0:11], s = [-1, 1])
            translate([-13.97 + i * 2.54, s * mux_row_pitch/2, -0.5])
                cylinder(d = 1.0, h = 3.0);
    }
    color("#1e293b") translate([0, 0, mux_pcb_t + 0.6]) cube([8.2, 5.3, 1.2], center = true);
}

// ------------------- 17. Мини-тумблер MTS-102 / MTS-103 -------------------
module model_toggle_mts102() {
    // Красный корпус + металлическая крышка
    color("#b91c1c") translate([0, 0, mts_body_h/2]) cube([mts_body_l, mts_body_w, mts_body_h], center = true);
    color("#cbd5e1") translate([0, 0, mts_body_h + 0.6]) cube([mts_body_l + 0.2, mts_body_w + 0.2, 1.2], center = true);
    // Резьбовая втулка M6 + гайка
    color("#e2e8f0") translate([0, 0, mts_body_h + 1.2]) cylinder(d = mts_bushing_d, h = mts_bushing_h);
    color("#94a3b8") translate([0, 0, mts_body_h + 4.0]) cylinder(d = 10.0, h = 2.0, $fn = 6);
    // Наклонённый рычажок 12 мм
    color("#f1f5f9") translate([0, 0, mts_body_h + 1.2 + mts_bushing_h - 1.0])
        rotate([0, 16, 0]) cylinder(d1 = 3.0, d2 = 4.2, h = mts_lever_h);
    // 3 паяльных вывода снизу
    color("#cbd5e1") for (sx = [-4.7, 0, 4.7])
        translate([sx, 0, -2.1]) cube([0.8, 2.0, 4.2], center = true);
}

// ------------------- 18. Выключатель питания KCD1 -------------------
module model_rocker_kcd1() {
    color("#0f172a") translate([0, 0, kcd1_body_depth/2])
        cube([kcd1_cutout_l, kcd1_cutout_w, kcd1_body_depth], center = true);
    color("#1e293b") translate([0, 0, kcd1_body_depth + 1.0])
        cube([kcd1_flange_l, kcd1_flange_w, 2.0], center = true);
    color("#dc2626") translate([0, 0, kcd1_body_depth + 3.0])
        rotate([0, 10, 0]) cube([16.5, 10.8, 3.6], center = true);
    color("#cbd5e1") for (sx = [-5.0, 5.0])
        translate([sx, 0, -3.5]) cube([0.8, 4.8, 7.0], center = true);
}

// ------------------- 19. Опорный подшипник 608ZZ -------------------
module model_bearing_608zz() {
    color("#94a3b8")
    difference() {
        cylinder(d = brg_608_od, h = brg_608_w);
        translate([0, 0, -0.5]) cylinder(d = brg_608_id, h = brg_608_w + 1.0);
    }
}

// ------------------- 20. Защитные пассивные элементы -------------------
module model_protection_passives() {
    // Электролит 1000 мкФ 25В (Ø10x16 мм)
    color("#1e293b") translate([-10, 0, 0]) cylinder(d = 10.0, h = 16.0);
    // TVS SMBJ15CA (DO-214AA / SMB)
    color("#0f172a") translate([3, 0, 1.05]) cube([4.4, 3.6, 2.1], center = true);
    // PTC 1A диск
    color("#d97706") translate([14, 0, 4.5]) rotate([90, 0, 0]) cylinder(d = 7.5, h = 2.6, center = true);
}

// ------------------- Диспетчер выбора модели -------------------
if (part == "m5dial") model_m5dial();
else if (part == "esp32_s3_supermini") model_esp32_s3_supermini();
else if (part == "drv8316ct") model_drv8316ct();
else if (part == "mt6835") model_mt6835();
else if (part == "motor_2805") model_motor_2805();
else if (part == "motor_2204") model_motor_2204();
else if (part == "cell_26650") model_cell_26650();
else if (part == "pack_2s_26650") model_pack_2s_26650();
else if (part == "bms_2s_blue") model_bms_2s_blue();
else if (part == "bms_2s_green") model_bms_2s_green();
else if (part == "lx_usc_v2") model_lx_usc_v2();
else if (part == "ina226") model_ina226();
else if (part == "mt3608") model_mt3608();
else if (part == "weact_tps5450") model_weact_tps5450();
else if (part == "weact_dcm1") model_weact_dcm1();
else if (part == "cd74hc4067") model_cd74hc4067();
else if (part == "toggle_mts102") model_toggle_mts102();
else if (part == "rocker_kcd1") model_rocker_kcd1();
else if (part == "bearing_608zz") model_bearing_608zz();
else if (part == "protection_passives") model_protection_passives();
else {
    // Полная витрина всего комплекта оборудования WheelDongle Rev 2.0
    translate([  0,  70, 0]) model_m5dial();
    translate([ 55,  75, 0]) model_motor_2805();
    translate([100,  75, 0]) model_motor_2204();
    translate([140,  75, 0]) model_bearing_608zz();

    translate([  0,  20, 0]) model_esp32_s3_supermini();
    translate([ 35,  20, 0]) model_esp32_s3_supermini();
    translate([ 72,  20, 0]) model_drv8316ct();
    translate([108,  20, 0]) model_drv8316ct();
    translate([142,  20, 0]) model_mt6835();
    translate([172,  20, 0]) model_mt6835();

    translate([ 10, -45, 0]) model_pack_2s_26650();
    translate([ 75, -30, 0]) model_bms_2s_blue();
    translate([ 75, -60, 0]) model_bms_2s_green();
    translate([132, -30, 0]) model_lx_usc_v2();
    translate([132, -60, 0]) model_ina226();

    translate([  0, -105, 0]) model_mt3608();
    translate([ 45, -105, 0]) model_mt3608();
    translate([ 90, -105, 0]) model_weact_tps5450();
    translate([130, -105, 0]) model_weact_dcm1();
    translate([170, -105, 0]) model_cd74hc4067();

    translate([210,  75, 0]) model_toggle_mts102();
    translate([210,  40, 0]) model_rocker_kcd1();
    translate([210,   0, 0]) model_protection_passives();
}
