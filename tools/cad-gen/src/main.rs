//! Генератор 3D-моделей оборудования WheelDongle Rev 2.0 (масштаб 1:1, единицы — мм).
//!
//! Без внешних зависимостей (`std`-only) строит твердотельные полигональные сетки всех 20 узлов
//! и общей раскладки комплекта:
//! - бинарные `.stl` в `cad/stl/` (для слайсеров, FreeCAD, SolidWorks, Fusion 360);
//! - многоцветные `.obj` + `materials.mtl` в `cad/obj/` (для Blender / CAD-сборок);
//! - автономный интерактивный WebGL 3D-просмотрщик `docs/equipment_3d_viewer.html` (0 внешних CDN).

mod enclosure;

use std::f32::consts::{PI, TAU};
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Mat {
    PcbBlack,
    PcbBlue,
    PcbDarkGreen,
    PcbGreen,
    PcbPurple,
    IcDark,
    MetalSilver,
    MetalSteel,
    Aluminum,
    Gold,
    Copper,
    OrangeM5,
    ScreenGlass,
    RedPlastic,
    GreenTerm,
    BluePot,
    CellBlue,
    PinkCeramic,
    AmberPtc,
}

impl Mat {
    const ALL: [Mat; 19] = [
        Mat::PcbBlack,
        Mat::PcbBlue,
        Mat::PcbDarkGreen,
        Mat::PcbGreen,
        Mat::PcbPurple,
        Mat::IcDark,
        Mat::MetalSilver,
        Mat::MetalSteel,
        Mat::Aluminum,
        Mat::Gold,
        Mat::Copper,
        Mat::OrangeM5,
        Mat::ScreenGlass,
        Mat::RedPlastic,
        Mat::GreenTerm,
        Mat::BluePot,
        Mat::CellBlue,
        Mat::PinkCeramic,
        Mat::AmberPtc,
    ];

    fn name(self) -> &'static str {
        match self {
            Mat::PcbBlack => "pcb_black",
            Mat::PcbBlue => "pcb_blue",
            Mat::PcbDarkGreen => "pcb_dark_green",
            Mat::PcbGreen => "pcb_green",
            Mat::PcbPurple => "pcb_purple",
            Mat::IcDark => "ic_dark",
            Mat::MetalSilver => "metal_silver",
            Mat::MetalSteel => "metal_steel",
            Mat::Aluminum => "aluminum",
            Mat::Gold => "gold_pin",
            Mat::Copper => "copper_winding",
            Mat::OrangeM5 => "orange_m5",
            Mat::ScreenGlass => "screen_glass",
            Mat::RedPlastic => "red_plastic",
            Mat::GreenTerm => "green_terminal",
            Mat::BluePot => "blue_trimmer",
            Mat::CellBlue => "cell_26650_blue",
            Mat::PinkCeramic => "pink_ceramic",
            Mat::AmberPtc => "amber_ptc",
        }
    }

    pub(crate) fn rgb(self) -> [f32; 3] {
        match self {
            Mat::PcbBlack => [0.10, 0.12, 0.15],
            Mat::PcbBlue => [0.11, 0.30, 0.78],
            Mat::PcbDarkGreen => [0.04, 0.32, 0.24],
            Mat::PcbGreen => [0.09, 0.50, 0.24],
            Mat::PcbPurple => [0.36, 0.11, 0.55],
            Mat::IcDark => [0.16, 0.19, 0.23],
            Mat::MetalSilver => [0.82, 0.85, 0.89],
            Mat::MetalSteel => [0.58, 0.63, 0.70],
            Mat::Aluminum => [0.76, 0.80, 0.85],
            Mat::Gold => [0.90, 0.72, 0.15],
            Mat::Copper => [0.74, 0.38, 0.12],
            Mat::OrangeM5 => [0.92, 0.36, 0.06],
            Mat::ScreenGlass => [0.03, 0.05, 0.10],
            Mat::RedPlastic => [0.78, 0.13, 0.13],
            Mat::GreenTerm => [0.12, 0.64, 0.28],
            Mat::BluePot => [0.15, 0.42, 0.88],
            Mat::CellBlue => [0.16, 0.40, 0.86],
            Mat::PinkCeramic => [0.92, 0.32, 0.44],
            Mat::AmberPtc => [0.86, 0.52, 0.08],
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Tri {
    pub(crate) v: [[f32; 3]; 3],
    pub(crate) mat: Mat,
}

impl Tri {
    pub(crate) fn normal(&self) -> [f32; 3] {
        let u = sub(self.v[1], self.v[0]);
        let w = sub(self.v[2], self.v[0]);
        let n = [
            u[1] * w[2] - u[2] * w[1],
            u[2] * w[0] - u[0] * w[2],
            u[0] * w[1] - u[1] * w[0],
        ];
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if len > 1e-12 {
            [n[0] / len, n[1] / len, n[2] / len]
        } else {
            [0.0, 0.0, 1.0]
        }
    }

    fn area2(&self) -> f32 {
        let u = sub(self.v[1], self.v[0]);
        let w = sub(self.v[2], self.v[0]);
        let n = [
            u[1] * w[2] - u[2] * w[1],
            u[2] * w[0] - u[0] * w[2],
            u[0] * w[1] - u[1] * w[0],
        ];
        (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt()
    }
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[derive(Clone, Default)]
pub(crate) struct Mesh {
    pub(crate) tris: Vec<Tri>,
}

#[derive(Clone, Copy)]
pub(crate) struct Hole2D {
    pub(crate) x: f32,
    pub(crate) y: f32,
    pub(crate) d: f32,
}

impl Mesh {
    pub(crate) fn new() -> Self {
        Self { tris: Vec::new() }
    }

    fn push_tri(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3], mat: Mat) {
        let t = Tri { v: [a, b, c], mat };
        if t.area2() > 1e-9 {
            self.tris.push(t);
        }
    }

    pub(crate) fn push_quad(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3], mat: Mat) {
        self.push_tri(a, b, c, mat);
        self.push_tri(a, c, d, mat);
    }

    pub(crate) fn merge_translated(&mut self, other: &Mesh, dx: f32, dy: f32, dz: f32) {
        for t in &other.tris {
            self.tris.push(Tri {
                v: [
                    [t.v[0][0] + dx, t.v[0][1] + dy, t.v[0][2] + dz],
                    [t.v[1][0] + dx, t.v[1][1] + dy, t.v[1][2] + dz],
                    [t.v[2][0] + dx, t.v[2][1] + dy, t.v[2][2] + dz],
                ],
                mat: t.mat,
            });
        }
    }

    pub(crate) fn rotate_y_deg(&mut self, deg: f32, pivot: [f32; 3]) {
        let rad = deg * PI / 180.0;
        let (s, c) = rad.sin_cos();
        for t in &mut self.tris {
            for p in &mut t.v {
                let x = p[0] - pivot[0];
                let z = p[2] - pivot[2];
                p[0] = pivot[0] + x * c + z * s;
                p[2] = pivot[2] - x * s + z * c;
            }
        }
    }

    pub(crate) fn rotate_x_deg(&mut self, deg: f32, pivot: [f32; 3]) {
        let rad = deg * PI / 180.0;
        let (s, c) = rad.sin_cos();
        for t in &mut self.tris {
            for p in &mut t.v {
                let y = p[1] - pivot[1];
                let z = p[2] - pivot[2];
                p[1] = pivot[1] + y * c - z * s;
                p[2] = pivot[2] + y * s + z * c;
            }
        }
    }

    pub(crate) fn rotate_z_deg(&mut self, deg: f32, pivot: [f32; 3]) {
        let rad = deg * PI / 180.0;
        let (s, c) = rad.sin_cos();
        for t in &mut self.tris {
            for p in &mut t.v {
                let x = p[0] - pivot[0];
                let y = p[1] - pivot[1];
                p[0] = pivot[0] + x * c - y * s;
                p[1] = pivot[1] + x * s + y * c;
            }
        }
    }

    pub(crate) fn bbox(&self) -> ([f32; 3], [f32; 3]) {
        let mut mn = [f32::INFINITY; 3];
        let mut mx = [f32::NEG_INFINITY; 3];
        for t in &self.tris {
            for p in &t.v {
                for k in 0..3 {
                    mn[k] = mn[k].min(p[k]);
                    mx[k] = mx[k].max(p[k]);
                }
            }
        }
        (mn, mx)
    }

    pub(crate) fn size(&self) -> [f32; 3] {
        let (mn, mx) = self.bbox();
        [mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]]
    }

    /// Осевой параллелепипед [x0..x1, y0..y1, z0..z1] с наружными нормалями.
    pub(crate) fn add_box_bounds(&mut self, x0: f32, x1: f32, y0: f32, y1: f32, z0: f32, z1: f32, mat: Mat) {
        let p000 = [x0, y0, z0];
        let p100 = [x1, y0, z0];
        let p110 = [x1, y1, z0];
        let p010 = [x0, y1, z0];
        let p001 = [x0, y0, z1];
        let p101 = [x1, y0, z1];
        let p111 = [x1, y1, z1];
        let p011 = [x0, y1, z1];
        self.push_quad(p000, p010, p110, p100, mat); // bottom (-Z)
        self.push_quad(p001, p101, p111, p011, mat); // top (+Z)
        self.push_quad(p000, p100, p101, p001, mat); // front (-Y)
        self.push_quad(p110, p010, p011, p111, mat); // back (+Y)
        self.push_quad(p010, p000, p001, p011, mat); // left (-X)
        self.push_quad(p100, p110, p111, p101, mat); // right (+X)
    }

    fn add_box_centered(&mut self, cx: f32, cy: f32, z0: f32, lx: f32, ly: f32, hz: f32, mat: Mat) {
        self.add_box_bounds(
            cx - lx * 0.5,
            cx + lx * 0.5,
            cy - ly * 0.5,
            cy + ly * 0.5,
            z0,
            z0 + hz,
            mat,
        );
    }

    /// Сплошной цилиндр / усечённый конус (при segs=6 даёт шестигранную гайку).
    #[allow(clippy::too_many_arguments)]
    fn add_frustum(
        &mut self,
        cx: f32,
        cy: f32,
        z0: f32,
        z1: f32,
        r0: f32,
        r1: f32,
        segs: usize,
        mat: Mat,
    ) {
        let cb = [cx, cy, z0];
        let ct = [cx, cy, z1];
        for i in 0..segs {
            let a0 = (i as f32 / segs as f32) * TAU;
            let a1 = ((i + 1) as f32 / segs as f32) * TAU;
            let b0 = [cx + r0 * a0.cos(), cy + r0 * a0.sin(), z0];
            let b1 = [cx + r0 * a1.cos(), cy + r0 * a1.sin(), z0];
            let t0 = [cx + r1 * a0.cos(), cy + r1 * a0.sin(), z1];
            let t1 = [cx + r1 * a1.cos(), cy + r1 * a1.sin(), z1];
            self.push_tri(cb, b1, b0, mat);
            self.push_tri(ct, t0, t1, mat);
            self.push_quad(b0, b1, t1, t0, mat);
        }
    }

    pub(crate) fn add_cylinder(&mut self, cx: f32, cy: f32, z0: f32, h: f32, d: f32, segs: usize, mat: Mat) {
        self.add_frustum(cx, cy, z0, z0 + h, d * 0.5, d * 0.5, segs, mat);
    }

    /// Полая труба / кольцо с реальным сквозным отверстием (100% замкнутая оболочка).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn add_tube(
        &mut self,
        cx: f32,
        cy: f32,
        z0: f32,
        h: f32,
        d_outer: f32,
        d_inner: f32,
        segs: usize,
        mat: Mat,
    ) {
        let z1 = z0 + h;
        let ro = d_outer * 0.5;
        let ri = d_inner * 0.5;
        for i in 0..segs {
            let a0 = (i as f32 / segs as f32) * TAU;
            let a1 = ((i + 1) as f32 / segs as f32) * TAU;
            let (c0, s0) = (a0.cos(), a0.sin());
            let (c1, s1) = (a1.cos(), a1.sin());

            let ob0 = [cx + ro * c0, cy + ro * s0, z0];
            let ob1 = [cx + ro * c1, cy + ro * s1, z0];
            let ot0 = [cx + ro * c0, cy + ro * s0, z1];
            let ot1 = [cx + ro * c1, cy + ro * s1, z1];

            let ib0 = [cx + ri * c0, cy + ri * s0, z0];
            let ib1 = [cx + ri * c1, cy + ri * s1, z0];
            let it0 = [cx + ri * c0, cy + ri * s0, z1];
            let it1 = [cx + ri * c1, cy + ri * s1, z1];

            self.push_quad(ob0, ob1, ot1, ot0, mat); // outer wall
            self.push_quad(ib1, ib0, it0, it1, mat); // inner bore wall
            self.push_quad(ib0, ob0, ob1, ib1, mat); // bottom ring (-Z)
            self.push_quad(ot0, it0, it1, ot1, mat); // top ring (+Z)
        }
    }

    /// Печатная плата `lx × ly × t` с реальными сквозными круглыми отверстиями `holes` (конформная сетка).
    pub(crate) fn add_pcb_with_holes(&mut self, lx: f32, ly: f32, z0: f32, t: f32, holes: &[Hole2D], mat: Mat) {
        let z1 = z0 + t;
        let x_min = -lx * 0.5;
        let x_max = lx * 0.5;
        let y_min = -ly * 0.5;
        let y_max = ly * 0.5;

        if holes.is_empty() {
            self.add_box_bounds(x_min, x_max, y_min, y_max, z0, z1, mat);
            return;
        }

        // Собираем уникальные координаты центров отверстий для разбиения платы на прямоугольные ячейки,
        // каждая из которых содержит не более одного отверстия.
        let mut xs: Vec<f32> = Vec::new();
        let mut ys: Vec<f32> = Vec::new();
        for h in holes {
            if !xs.iter().any(|&v| (v - h.x).abs() < 0.8) {
                xs.push(h.x);
            }
            if !ys.iter().any(|&v| (v - h.y).abs() < 0.8) {
                ys.push(h.y);
            }
        }
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        ys.sort_by(|a, b| a.partial_cmp(b).unwrap());

        let mut x_splits = vec![x_min];
        for w in xs.windows(2) {
            x_splits.push(0.5 * (w[0] + w[1]));
        }
        x_splits.push(x_max);

        let mut y_splits = vec![y_min];
        for w in ys.windows(2) {
            y_splits.push(0.5 * (w[0] + w[1]));
        }
        y_splits.push(y_max);

        const EDGE_SUB: usize = 6; // 24 узла по периметру каждой ячейки -> 100% совпадение узлов на стыках

        for ix in 0..(x_splits.len() - 1) {
            let xa = x_splits[ix];
            let xb = x_splits[ix + 1];
            for iy in 0..(y_splits.len() - 1) {
                let ya = y_splits[iy];
                let yb = y_splits[iy + 1];

                // Строим упорядоченный против часовой стрелки список точек периметра ячейки
                let mut perim = Vec::with_capacity(EDGE_SUB * 4);
                for k in 0..EDGE_SUB {
                    let f = k as f32 / EDGE_SUB as f32;
                    perim.push([xa + (xb - xa) * f, ya]);
                }
                for k in 0..EDGE_SUB {
                    let f = k as f32 / EDGE_SUB as f32;
                    perim.push([xb, ya + (yb - ya) * f]);
                }
                for k in 0..EDGE_SUB {
                    let f = k as f32 / EDGE_SUB as f32;
                    perim.push([xb - (xb - xa) * f, yb]);
                }
                for k in 0..EDGE_SUB {
                    let f = k as f32 / EDGE_SUB as f32;
                    perim.push([xa, yb - (yb - ya) * f]);
                }

                // Проверяем, есть ли внутри этой ячейки отверстие
                let found = holes
                    .iter()
                    .find(|h| h.x > xa && h.x < xb && h.y > ya && h.y < yb);

                if let Some(h) = found {
                    let r = h.d * 0.5;
                    let n = perim.len();
                    let mut circ = Vec::with_capacity(n);
                    for p in &perim {
                        let ang = (p[1] - h.y).atan2(p[0] - h.x);
                        circ.push([h.x + r * ang.cos(), h.y + r * ang.sin()]);
                    }
                    for i in 0..n {
                        let j = (i + 1) % n;
                        let pb0 = [perim[i][0], perim[i][1], z0];
                        let pb1 = [perim[j][0], perim[j][1], z0];
                        let pt0 = [perim[i][0], perim[i][1], z1];
                        let pt1 = [perim[j][0], perim[j][1], z1];

                        let cb0 = [circ[i][0], circ[i][1], z0];
                        let cb1 = [circ[j][0], circ[j][1], z0];
                        let ct0 = [circ[i][0], circ[i][1], z1];
                        let ct1 = [circ[j][0], circ[j][1], z1];

                        self.push_quad(pt0, pt1, ct1, ct0, mat); // top (+Z)
                        self.push_quad(pb1, pb0, cb0, cb1, mat); // bottom (-Z)
                        self.push_quad(cb1, cb0, ct0, ct1, mat); // inner hole wall
                    }
                } else {
                    // Ячейка без отверстия (разбиваем веером от центра ячейки для сохранения конформных узлов на рёбрах)
                    let cx = 0.5 * (xa + xb);
                    let cy = 0.5 * (ya + yb);
                    let n = perim.len();
                    for i in 0..n {
                        let j = (i + 1) % n;
                        self.push_tri(
                            [cx, cy, z1],
                            [perim[i][0], perim[i][1], z1],
                            [perim[j][0], perim[j][1], z1],
                            mat,
                        );
                        self.push_tri(
                            [cx, cy, z0],
                            [perim[j][0], perim[j][1], z0],
                            [perim[i][0], perim[i][1], z0],
                            mat,
                        );
                    }
                }

                // Внешние борта платы (только на внешних границах всей платы)
                if iy == 0 {
                    for k in 0..EDGE_SUB {
                        let x0e = xa + (xb - xa) * (k as f32 / EDGE_SUB as f32);
                        let x1e = xa + (xb - xa) * ((k + 1) as f32 / EDGE_SUB as f32);
                        self.push_quad([x0e, ya, z0], [x1e, ya, z0], [x1e, ya, z1], [x0e, ya, z1], mat);
                    }
                }
                if iy + 1 == y_splits.len() - 1 {
                    for k in 0..EDGE_SUB {
                        let x0e = xb - (xb - xa) * (k as f32 / EDGE_SUB as f32);
                        let x1e = xb - (xb - xa) * ((k + 1) as f32 / EDGE_SUB as f32);
                        self.push_quad([x0e, yb, z0], [x1e, yb, z0], [x1e, yb, z1], [x0e, yb, z1], mat);
                    }
                }
                if ix == 0 {
                    for k in 0..EDGE_SUB {
                        let y0e = yb - (yb - ya) * (k as f32 / EDGE_SUB as f32);
                        let y1e = yb - (yb - ya) * ((k + 1) as f32 / EDGE_SUB as f32);
                        self.push_quad([xa, y0e, z0], [xa, y1e, z0], [xa, y1e, z1], [xa, y0e, z1], mat);
                    }
                }
                if ix + 1 == x_splits.len() - 1 {
                    for k in 0..EDGE_SUB {
                        let y0e = ya + (yb - ya) * (k as f32 / EDGE_SUB as f32);
                        let y1e = ya + (yb - ya) * ((k + 1) as f32 / EDGE_SUB as f32);
                        self.push_quad([xb, y0e, z0], [xb, y1e, z0], [xb, y1e, z1], [xb, y0e, z1], mat);
                    }
                }
            }
        }
    }

    fn add_usb_c(&mut self, cx: f32, cy: f32, z0: f32, along_x: bool) {
        if along_x {
            self.add_box_centered(cx, cy, z0, 7.4, 8.9, 3.2, Mat::MetalSilver);
            self.add_box_centered(cx, cy, z0 + 1.3, 6.2, 6.8, 0.6, Mat::IcDark);
        } else {
            self.add_box_centered(cx, cy, z0, 8.9, 7.4, 3.2, Mat::MetalSilver);
            self.add_box_centered(cx, cy, z0 + 1.3, 6.8, 6.2, 0.6, Mat::IcDark);
        }
    }
}

pub(crate) struct PartSpec {
    pub(crate) id: &'static str,
    pub(crate) title: &'static str,
    pub(crate) qty_in_kit: &'static str,
    pub(crate) nominal_dims: &'static str,
    pub(crate) mount_spec: &'static str,
    pub(crate) expected_bbox: [f32; 3],
    pub(crate) mesh: Mesh,
}

// ======================= 20 МОДЕЛЕЙ ОБОРУДОВАНИЯ =======================

pub(crate) fn build_m5dial() -> Mesh {
    let mut m = Mesh::new();
    // Задний посадочный стакан Ø44.6 × 22.0 мм (под вырез панели Ø45.0 мм)
    m.add_cylinder(0.0, 0.0, 0.0, 22.0, 44.6, 56, Mat::IcDark);
    // Разъёмы на торце/боковине задней части: USB-C + Port A (красный) + Port B (чёрный)
    m.add_box_centered(0.0, 12.5, 0.0, 9.0, 6.8, 3.4, Mat::MetalSilver);
    m.add_box_centered(-9.5, -10.5, 0.0, 8.2, 6.2, 5.5, Mat::RedPlastic);
    m.add_box_centered(9.5, -10.5, 0.0, 8.2, 6.2, 5.5, Mat::PcbBlack);
    // Переднее поворотное кольцо-энкодер Ø51.0 × 10.3 мм
    m.add_tube(0.0, 0.0, 22.0, 10.3, 51.0, 34.5, 64, Mat::OrangeM5);
    // Внутренний фланец и экран GC9A01 1.28" Ø32.5 мм
    m.add_cylinder(0.0, 0.0, 22.0, 9.3, 34.5, 48, Mat::PcbBlack);
    m.add_cylinder(0.0, 0.0, 31.3, 1.0, 32.5, 48, Mat::ScreenGlass);
    // Кнопка под нижней частью кольца
    m.add_box_centered(0.0, -19.8, 31.9, 9.0, 3.2, 0.4, Mat::OrangeM5);
    m
}

pub(crate) fn build_esp32_s3_supermini() -> Mesh {
    let mut m = Mesh::new();
    let mut holes = Vec::new();
    for i in 0..9 {
        let px = -10.16 + (i as f32) * 2.54;
        holes.push(Hole2D { x: px, y: -7.62, d: 1.0 });
        holes.push(Hole2D { x: px, y: 7.62, d: 1.0 });
    }
    m.add_pcb_with_holes(23.50, 18.00, 0.0, 1.60, &holes, Mat::PcbBlack);
    // Золотые площадки вокруг отверстий
    for h in &holes {
        m.add_tube(h.x, h.y, 1.60, 0.08, 1.85, 1.0, 14, Mat::Gold);
    }
    // USB-C с выступом 1.5 мм за левый торец платы (-11.75 - 1.5 = -13.25)
    m.add_usb_c(-9.55, 0.0, 1.60, true);
    // Чип ESP32-S3 QFN (повёрнут на 45°)
    let mut chip = Mesh::new();
    chip.add_box_centered(0.0, 0.0, 1.60, 6.5, 6.5, 1.0, Mat::IcDark);
    chip.rotate_z_deg(45.0, [0.0, 0.0, 0.0]);
    m.merge_translated(&chip, 1.4, 0.0, 0.0);
    // Керамическая 2.4 ГГц антенна, кнопки BOOT/RESET и WS2818 (GP48)
    m.add_box_centered(9.6, 0.0, 1.60, 2.2, 6.6, 1.4, Mat::PinkCeramic);
    m.add_box_centered(-4.2, 4.2, 1.60, 2.6, 2.0, 1.1, Mat::MetalSilver);
    m.add_box_centered(-4.2, -4.2, 1.60, 2.6, 2.0, 1.1, Mat::MetalSilver);
    m.add_box_centered(5.8, 4.2, 1.60, 2.0, 2.0, 0.8, Mat::MetalSilver);
    m
}

pub(crate) fn build_drv8316ct() -> Mesh {
    let mut m = Mesh::new();
    let hp = 11.0; // шаг 22.0 × 22.0 мм по углам платы 27 × 27 мм
    let holes = [
        Hole2D { x: -hp, y: -hp, d: 2.2 },
        Hole2D { x: hp, y: -hp, d: 2.2 },
        Hole2D { x: -hp, y: hp, d: 2.2 },
        Hole2D { x: hp, y: hp, d: 2.2 },
    ];
    m.add_pcb_with_holes(27.0, 27.0, 0.0, 1.60, &holes, Mat::PcbBlack);
    for h in &holes {
        m.add_tube(h.x, h.y, 1.60, 0.08, 3.8, 2.2, 18, Mat::Gold);
    }
    // Чип DRV8316CT + 4-рёберный алюминиевый радиатор 9x9x5 мм
    m.add_box_centered(0.2, -1.0, 1.60, 7.2, 5.2, 1.0, Mat::IcDark);
    m.add_box_centered(0.2, -1.0, 2.60, 9.0, 9.0, 1.4, Mat::Aluminum);
    for i in 0..4 {
        let fx = 0.2 - 3.9 + (i as f32) * 2.6;
        m.add_box_centered(fx, -1.0, 4.00, 1.1, 9.0, 3.6, Mat::Aluminum);
    }
    // Зелёные винтовые клеммники: Power (2P, 5.0 мм) и Motor (3P, 3.5 мм)
    m.add_box_centered(-7.8, 6.8, 1.60, 7.6, 10.2, 9.9, Mat::GreenTerm);
    for sy in [-2.5, 2.5] {
        m.add_cylinder(-7.8, 6.8 + sy, 11.50, 0.2, 3.2, 16, Mat::MetalSilver);
    }
    m.add_box_centered(-7.8, -6.8, 1.60, 7.0, 10.6, 8.6, Mat::GreenTerm);
    for sy in [-3.5, 0.0, 3.5] {
        m.add_cylinder(-7.8, -6.8 + sy, 10.20, 0.2, 2.5, 16, Mat::MetalSilver);
    }
    // Штыревой разъём 2x5 (2.54 мм) справа
    m.add_box_centered(8.6, 0.0, 1.60, 5.08, 12.70, 2.50, Mat::IcDark);
    for ix in [-1.27, 1.27] {
        for iy in -2..=2 {
            m.add_box_centered(
                8.6 + ix,
                (iy as f32) * 2.54,
                1.60,
                0.64,
                0.64,
                8.6,
                Mat::Gold,
            );
        }
    }
    m
}

pub(crate) fn build_mt6835() -> Mesh {
    let mut m = Mesh::new();
    let hp = 8.75; // точный шаг 17.50 × 17.50 мм на плате 22.50 × 22.50 мм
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
    // Чип MT6835 TSSOP-16 строго в центре (0, 0)
    m.add_box_centered(0.0, 0.0, 1.60, 5.1, 4.4, 1.1, Mat::IcDark);
    // Контактные площадки 7-pin SPI слева
    for i in 0..7 {
        let py = -6.0 + (i as f32) * 2.0;
        m.add_box_centered(-9.6, py, 1.60, 2.4, 1.3, 0.08, Mat::Gold);
    }
    // Диаметральный магнит Ø6.0 × 2.5 мм на рабочем зазоре 1.0 мм над чипом
    m.add_cylinder(0.0, 0.0, 3.70, 2.50, 6.0, 36, Mat::MetalSilver);
    m
}

fn build_gimbal_motor(od: f32, total_h: f32, bore_d: f32, st_bcd: f32, rot_bcd: f32) -> Mesh {
    let mut m = Mesh::new();
    let base_h = 2.8;
    // Нижний фланец статора с полым валом
    m.add_tube(0.0, 0.0, 0.0, base_h, od - 2.0, bore_d, 48, Mat::MetalSteel);
    // Медный пакет статора внутри
    m.add_tube(0.0, 0.0, base_h, total_h - base_h - 2.2, od - 5.6, bore_d + 2.4, 36, Mat::Copper);
    // Центральная втулка полого вала
    m.add_tube(0.0, 0.0, 0.0, total_h, bore_d + 2.4, bore_d, 36, Mat::MetalSilver);
    // Внешняя юбка ротора (колокол)
    let bell_z0 = base_h + 0.6;
    let bell_h = total_h - bell_z0;
    m.add_tube(0.0, 0.0, bell_z0, bell_h - 1.8, od, od - 2.8, 56, Mat::PcbBlack);
    // Верхняя крышка ротора
    m.add_tube(0.0, 0.0, total_h - 1.8, 1.8, od, bore_d + 2.4, 56, Mat::PcbBlack);
    // Метки крепёжных отверстий ротора (сверху) и статора (снизу)
    for i in 0..4 {
        let ang_r = (i as f32) * (PI * 0.5) + PI * 0.25;
        m.add_cylinder(
            (rot_bcd * 0.5) * ang_r.cos(),
            (rot_bcd * 0.5) * ang_r.sin(),
            total_h - 0.1,
            0.15,
            2.1,
            14,
            Mat::MetalSilver,
        );
        let ang_s = (i as f32) * (PI * 0.5);
        m.add_cylinder(
            (st_bcd * 0.5) * ang_s.cos(),
            (st_bcd * 0.5) * ang_s.sin(),
            -0.05,
            0.12,
            2.4,
            14,
            Mat::MetalSilver,
        );
    }
    m
}

pub(crate) fn build_motor_2805() -> Mesh {
    build_gimbal_motor(34.50, 14.20, 5.40, 19.00, 16.00)
}

pub(crate) fn build_motor_2204() -> Mesh {
    build_gimbal_motor(28.00, 13.30, 3.40, 16.00, 12.00)
}

pub(crate) fn build_cell_26650() -> Mesh {
    let mut m = Mesh::new();
    m.add_cylinder(0.0, 0.0, 0.0, 64.60, 26.40, 48, Mat::CellBlue);
    m.add_tube(0.0, 0.0, 64.60, 0.35, 25.60, 15.00, 40, Mat::PcbBlack);
    m.add_cylinder(0.0, 0.0, 64.60, 0.60, 14.50, 36, Mat::MetalSilver);
    m
}

pub(crate) fn build_pack_2s_26650() -> Mesh {
    let mut m = Mesh::new();
    let cell = build_cell_26650();
    m.merge_translated(&cell, -13.75, 0.0, 1.15);
    m.merge_translated(&cell, 13.75, 0.0, 1.15);
    // Нижняя и верхняя пластиковые рамки-обоймы 56.5 × 29.0 × 9.0 мм
    let bracket_holes = [
        Hole2D { x: -13.75, y: 0.0, d: 26.45 },
        Hole2D { x: 13.75, y: 0.0, d: 26.45 },
    ];
    m.add_pcb_with_holes(56.50, 29.00, 0.0, 9.00, &bracket_holes, Mat::IcDark);
    m.add_pcb_with_holes(56.50, 29.00, 58.50, 9.00, &bracket_holes, Mat::IcDark);
    // Никелевая перемычка последовательного соединения (BM) и лепестки B+ / B-
    m.add_box_centered(0.0, 0.0, 66.35, 35.5, 8.0, 0.25, Mat::MetalSilver);
    m.add_box_centered(-13.75, 0.0, 0.85, 10.0, 8.0, 0.25, Mat::MetalSilver);
    m.add_box_centered(13.75, 0.0, 0.85, 10.0, 8.0, 0.25, Mat::MetalSilver);
    m
}

pub(crate) fn build_bms_2s_blue() -> Mesh {
    let mut m = Mesh::new();
    let holes = [
        Hole2D { x: -20.8, y: -6.5, d: 2.6 }, // B+
        Hole2D { x: -20.8, y: 0.0, d: 2.6 },  // BM
        Hole2D { x: -20.8, y: 6.5, d: 2.6 },  // B-
        Hole2D { x: 20.8, y: -5.0, d: 2.8 },  // P+
        Hole2D { x: 20.8, y: 5.0, d: 2.8 },   // P-
    ];
    m.add_pcb_with_holes(48.00, 20.00, 0.0, 1.60, &holes, Mat::PcbBlue);
    for h in &holes {
        m.add_tube(h.x, h.y, 1.60, 0.08, 4.6, h.d, 18, Mat::MetalSilver);
    }
    // 4× TO-252 D4184 MOSFET
    for ix in [-1.0, 1.0] {
        for iy in [-1.0, 1.0] {
            m.add_box_centered(2.5 + ix * 5.2, iy * 4.4, 1.60, 6.6, 6.1, 2.30, Mat::IcDark);
        }
    }
    // 2× шунта R005 и 2× резистора балансировки 101 (корпус 2512)
    m.add_box_centered(-12.5, 6.2, 1.60, 6.3, 3.2, 0.9, Mat::PcbBlack);
    m.add_box_centered(-12.5, 2.2, 1.60, 6.3, 3.2, 0.9, Mat::PcbBlack);
    m.add_box_centered(-12.5, -3.0, 1.60, 6.3, 3.2, 0.9, Mat::PcbBlack);
    m.add_box_centered(-12.5, -7.0, 1.60, 6.3, 3.2, 0.9, Mat::PcbBlack);
    // Чип защиты SOT-23-6
    m.add_box_centered(14.5, -3.5, 1.60, 3.0, 2.8, 1.1, Mat::IcDark);
    m
}

fn build_bms_2s_green() -> Mesh {
    let mut m = Mesh::new();
    m.add_pcb_with_holes(48.00, 20.00, 0.0, 1.60, &[], Mat::PcbGreen);
    // Накладные SMD-пятаки 8.4V, 0V, 4.2V и центральные +/-
    m.add_box_centered(-21.5, 6.5, 1.60, 4.2, 4.8, 0.08, Mat::MetalSilver);
    m.add_box_centered(-21.5, -6.5, 1.60, 4.2, 4.8, 0.08, Mat::MetalSilver);
    m.add_box_centered(22.0, 0.0, 1.60, 3.4, 10.0, 0.08, Mat::MetalSilver);
    m.add_box_centered(14.0, 2.5, 1.60, 4.4, 4.2, 0.08, Mat::MetalSilver);
    m.add_box_centered(14.0, -3.5, 1.60, 4.4, 4.2, 0.08, Mat::MetalSilver);
    for ix in [-1.0, 1.0] {
        for iy in [-1.0, 1.0] {
            m.add_box_centered(-6.0 + ix * 5.2, -2.5 + iy * 4.2, 1.60, 6.6, 6.1, 2.30, Mat::IcDark);
        }
    }
    // 2× балансировочных резистора 430 (43 Ом, 2512) сверху
    m.add_box_centered(-13.5, 7.2, 1.60, 6.3, 3.2, 0.95, Mat::PcbBlack);
    m.add_box_centered(13.5, 7.2, 1.60, 6.3, 3.2, 0.95, Mat::PcbBlack);
    m
}

pub(crate) fn build_lx_usc_v2() -> Mesh {
    let mut m = Mesh::new();
    let holes = [
        Hole2D { x: -13.0, y: -6.0, d: 1.6 }, // B+
        Hole2D { x: -13.0, y: 0.0, d: 1.6 },  // BM
        Hole2D { x: -13.0, y: 6.0, d: 1.6 },  // B-
        Hole2D { x: 12.5, y: -6.8, d: 1.8 },
        Hole2D { x: 12.5, y: 6.8, d: 1.8 },
    ];
    m.add_pcb_with_holes(31.00, 18.00, 0.0, 1.60, &holes, Mat::PcbBlack);
    m.add_usb_c(12.8, 0.0, 1.60, true);
    // Экранированный дроссель 2R2 (7×7×4.2 мм) и чип IP2326 (4×4 мм)
    m.add_box_centered(2.2, -0.8, 1.60, 7.0, 7.0, 4.2, Mat::MetalSteel);
    m.add_box_centered(-6.5, -1.0, 1.60, 4.0, 4.0, 0.9, Mat::IcDark);
    // Выступ высоты до 6.9 мм (USB-C + пайка снизу/детали)
    m.add_box_centered(2.2, -0.8, 5.80, 5.0, 5.0, 1.1, Mat::MetalSteel);
    m
}

pub(crate) fn build_ina226() -> Mesh {
    let mut m = Mesh::new();
    let holes = [Hole2D { x: -10.2, y: 6.8, d: 3.2 }];
    m.add_pcb_with_holes(27.00, 20.00, 0.0, 1.60, &holes, Mat::PcbPurple);
    // Измерительный шунт R010/R020 2512 (6.3 × 3.2 мм) и микросхема INA226 MSOP-10
    m.add_box_centered(-4.5, -1.0, 1.60, 6.3, 3.2, 1.0, Mat::PcbBlack);
    m.add_box_centered(3.2, -1.0, 1.60, 3.2, 4.9, 1.1, Mat::IcDark);
    // Площадки VBUS/IN+/IN- и ряд логических пинов
    m.add_box_centered(-10.5, -4.5, 1.60, 3.5, 7.5, 0.1, Mat::Gold);
    for i in 0..8 {
        let px = -8.89 + (i as f32) * 2.54;
        m.add_box_centered(px, -8.2, 1.60, 1.4, 1.4, 2.9, Mat::Gold);
    }
    m
}

pub(crate) fn build_mt3608() -> Mesh {
    let mut m = Mesh::new();
    let holes = [
        Hole2D { x: -15.8, y: -6.2, d: 1.8 },
        Hole2D { x: -15.8, y: 6.2, d: 1.8 },
        Hole2D { x: 15.8, y: -6.2, d: 1.8 },
        Hole2D { x: 15.8, y: 6.2, d: 1.8 },
    ];
    m.add_pcb_with_holes(36.50, 17.00, 0.0, 1.60, &holes, Mat::PcbBlue);
    // Синий многооборотный потенциометр 3296W (высота корпуса 10.0 мм + латунный винт 2.4 мм -> 14.0 мм)
    m.add_box_centered(-3.5, -0.5, 1.60, 9.5, 4.8, 10.0, Mat::BluePot);
    m.add_cylinder(-6.4, -0.5, 11.60, 2.40, 2.3, 18, Mat::Gold);
    // Дроссель 220 (Ø7.5 × 4.5 мм), диод Шоттки SS34 и чип MT3608 SOT-23-6
    m.add_cylinder(7.8, -1.2, 1.60, 4.5, 7.5, 28, Mat::IcDark);
    m.add_box_centered(-3.5, 5.4, 1.60, 5.2, 2.7, 2.2, Mat::PcbBlack);
    m.add_box_centered(3.0, 4.2, 1.60, 2.9, 2.8, 1.1, Mat::IcDark);
    m
}

pub(crate) fn build_weact_tps5450() -> Mesh {
    let mut m = Mesh::new();
    let holes = [
        Hole2D { x: -7.5, y: -6.5, d: 2.0 },
        Hole2D { x: 7.5, y: 6.5, d: 2.0 },
    ];
    m.add_pcb_with_holes(33.80, 18.00, 0.0, 1.60, &holes, Mat::PcbBlack);
    // Крупный дроссель 150 (10 × 10 × 4.6 мм -> общая высота 6.2 мм)
    m.add_box_centered(-5.2, 1.2, 1.60, 10.0, 10.0, 4.6, Mat::MetalSteel);
    // Микросхема TPS5450 SOIC-8 + два диода Шоттки SB1045L
    m.add_box_centered(5.0, 0.5, 1.60, 5.0, 6.0, 1.7, Mat::IcDark);
    m.add_box_centered(5.0, 6.0, 1.60, 6.5, 4.2, 2.2, Mat::IcDark);
    m.add_box_centered(11.5, -2.5, 1.60, 4.2, 6.5, 2.2, Mat::IcDark);
    m
}

pub(crate) fn build_weact_dcm1() -> Mesh {
    let mut m = Mesh::new();
    m.add_pcb_with_holes(18.00, 11.22, 0.0, 1.60, &[], Mat::PcbBlack);
    m.add_box_centered(2.0, 0.0, 1.60, 4.5, 4.5, 2.6, Mat::MetalSteel);
    m.add_box_centered(-3.4, 0.2, 1.60, 3.0, 3.0, 1.2, Mat::IcDark);
    for i in 0..4 {
        let py = -3.81 + (i as f32) * 2.54;
        m.add_box_centered(-8.2, py, 1.60, 1.5, 1.4, 0.08, Mat::Gold);
        m.add_box_centered(8.2, py, 1.60, 1.5, 1.4, 0.08, Mat::Gold);
    }
    m
}

pub(crate) fn build_cd74hc4067() -> Mesh {
    let mut m = Mesh::new();
    let mut holes = Vec::new();
    for i in 0..12 {
        let px = -13.97 + (i as f32) * 2.54;
        holes.push(Hole2D { x: px, y: -7.62, d: 1.0 });
        holes.push(Hole2D { x: px, y: 7.62, d: 1.0 });
    }
    m.add_pcb_with_holes(40.60, 17.80, 0.0, 1.60, &holes, Mat::PcbBlue);
    for h in &holes {
        m.add_tube(h.x, h.y, 1.60, 0.08, 1.8, 1.0, 12, Mat::Gold);
    }
    m.add_box_centered(0.0, 0.0, 1.60, 8.2, 5.3, 2.4, Mat::IcDark);
    m
}

pub(crate) fn build_toggle_mts102() -> Mesh {
    let mut m = Mesh::new();
    // 3 паяльных вывода снизу (z = 0..4.2)
    for sx in [-4.7, 0.0, 4.7] {
        m.add_box_centered(sx, 0.0, 0.0, 0.8, 2.0, 4.2, Mat::MetalSilver);
    }
    // Красный корпус 13.2 × 8.0 × 10.0 мм (z = 4.2..14.2) + стальная крышка (14.2..15.4)
    m.add_box_centered(0.0, 0.0, 4.2, 13.20, 8.00, 10.0, Mat::RedPlastic);
    m.add_box_centered(0.0, 0.0, 14.2, 13.20, 8.00, 1.2, Mat::MetalSilver);
    // Резьбовая втулка M6 (Ø6.0 × 8.8 мм, z = 15.4..24.2) + шестигранная гайка
    m.add_cylinder(0.0, 0.0, 15.4, 8.8, 6.0, 32, Mat::MetalSteel);
    m.add_frustum(0.0, 0.0, 18.0, 20.0, 5.0, 5.0, 6, Mat::MetalSilver);
    // Наклонённый плоский рычаг 12.0 мм (общая высота ~29.5 мм)
    let mut lever = Mesh::new();
    lever.add_frustum(0.0, 0.0, 23.0, 29.8, 1.5, 2.1, 20, Mat::MetalSilver);
    lever.rotate_y_deg(14.0, [0.0, 0.0, 23.0]);
    m.merge_translated(&lever, 0.0, 0.0, 0.0);
    m
}

pub(crate) fn build_rocker_kcd1() -> Mesh {
    let mut m = Mesh::new();
    // 2 ножевых контакта 4.8 мм (z = 0..6.5)
    for sx in [-5.2, 5.2] {
        m.add_box_centered(sx, 0.0, 0.0, 0.8, 4.8, 6.5, Mat::MetalSilver);
    }
    // Посадочный корпус 20.8 × 14.6 × 14.5 мм под вырез 21.2 × 15.0 мм
    m.add_box_centered(0.0, 0.0, 6.5, 20.8, 14.6, 14.5, Mat::PcbBlack);
    // Лицевая рамка 23.0 × 17.0 × 2.0 мм
    m.add_box_centered(0.0, 0.0, 21.0, 23.0, 17.0, 2.0, Mat::IcDark);
    // Клавиша
    let mut btn = Mesh::new();
    btn.add_box_centered(0.0, 0.0, 22.4, 16.5, 11.0, 3.4, Mat::RedPlastic);
    btn.rotate_y_deg(8.0, [0.0, 0.0, 22.4]);
    m.merge_translated(&btn, 0.0, 0.0, 0.0);
    m
}

pub(crate) fn build_bearing_608zz() -> Mesh {
    let mut m = Mesh::new();
    // Наружное кольцо Ø22..19, внутреннее кольцо Ø11..8, защитные шайбы ZZ
    m.add_tube(0.0, 0.0, 0.0, 7.0, 22.0, 18.8, 56, Mat::MetalSteel);
    m.add_tube(0.0, 0.0, 0.0, 7.0, 11.2, 8.0, 48, Mat::MetalSteel);
    m.add_tube(0.0, 0.0, 0.4, 6.2, 18.8, 11.2, 48, Mat::MetalSilver);
    m
}

pub(crate) fn build_protection_passives() -> Mesh {
    let mut m = Mesh::new();
    // 1) Электролит Low ESR 1000 мкФ × 25 В (Ø10.0 × 16.0 мм)
    m.add_cylinder(-9.0, 0.0, 0.0, 16.0, 10.0, 36, Mat::IcDark);
    m.add_cylinder(-9.0, 0.0, 16.0, 0.15, 8.6, 32, Mat::Aluminum);
    // 2) Двунаправленный TVS SMBJ15CA (корпус DO-214AA / SMB: 5.4 × 3.6 × 2.15 мм с выводами)
    m.add_box_centered(2.5, 0.0, 0.15, 4.4, 3.6, 2.0, Mat::PcbBlack);
    m.add_box_centered(0.1, 0.0, 0.0, 0.8, 2.0, 1.2, Mat::MetalSilver);
    m.add_box_centered(4.9, 0.0, 0.0, 0.8, 2.0, 1.2, Mat::MetalSilver);
    // 3) Самовосстанавливающийся предохранитель PTC 1A (радиальный диск Ø7.5 × 2.6 мм, стоя)
    let mut ptc = Mesh::new();
    ptc.add_cylinder(0.0, 0.0, -1.3, 2.6, 7.5, 32, Mat::AmberPtc);
    ptc.rotate_x_deg(90.0, [0.0, 0.0, 0.0]);
    m.merge_translated(&ptc, 11.5, 0.0, 4.5);
    m
}

fn build_catalog() -> Vec<PartSpec> {
    vec![
        PartSpec {
            id: "01_m5dial",
            title: "M5Stack M5Dial (K130)",
            qty_in_kit: "1 шт.",
            nominal_dims: "Ø51.0 × 32.3 мм (стакан Ø44.6 мм)",
            mount_spec: "Вырез панели Ø45.0 ± 0.2 мм (стенка ≤ 8 мм), сзади USB-C + 2× Grove HY2.0-4P",
            expected_bbox: [51.0, 51.0, 32.3],
            mesh: build_m5dial(),
        },
        PartSpec {
            id: "02_esp32_s3_supermini",
            title: "ESP32-S3 SuperMini",
            qty_in_kit: "2 шт. (Руль #1 + Курок #2)",
            nominal_dims: "23.50 × 18.00 мм (25.0 мм с выступом USB-C) × 4.8 мм",
            mount_spec: "2×9 пинов 2.54 мм, между рядами 15.24 мм (0.6\"), длина ряда 20.32 мм",
            expected_bbox: [25.0, 18.0, 4.8],
            mesh: build_esp32_s3_supermini(),
        },
        PartSpec {
            id: "03_drv8316ct_supermini",
            title: "SuperMini DRV8316CT FOC Driver",
            qty_in_kit: "2 шт.",
            nominal_dims: "27.00 × 27.00 × 11.7 мм (с клеммниками и радиатором)",
            mount_spec: "4× отв. Ø2.2 мм (М2), шаг 22.0 × 22.0 мм; гребёнка 2×5 (2.54 мм)",
            expected_bbox: [27.0, 27.0, 11.7],
            mesh: build_drv8316ct(),
        },
        PartSpec {
            id: "04_mt6835_encoder",
            title: "LIZAO MT6835 Encoder + магнит",
            qty_in_kit: "2 компл.",
            nominal_dims: "22.50 × 22.50 × 6.2 мм (вкл. магнит Ø6×2.5 на зазоре 1 мм)",
            mount_spec: "4× отв. Ø2.2 мм (немагн. М2!), точный шаг 17.50 × 17.50 мм",
            expected_bbox: [22.5, 22.5, 6.2],
            mesh: build_mt6835(),
        },
        PartSpec {
            id: "05_motor_2805_140kv",
            title: "BLDC Гимбал 2805 140KV (Руль)",
            qty_in_kit: "1 шт.",
            nominal_dims: "Ø34.50 × 14.20 мм (полый вал Ø5.40 мм)",
            mount_spec: "Статор 4× М2.5 (Ø16 / Ø19 мм), ротор 4× М2 (Ø16 мм)",
            expected_bbox: [34.5, 34.5, 14.3],
            mesh: build_motor_2805(),
        },
        PartSpec {
            id: "06_motor_2204_260kv",
            title: "BLDC Гимбал 2204 260KV (Курок)",
            qty_in_kit: "1 шт.",
            nominal_dims: "Ø28.00 × 13.30 мм (полый вал Ø3.40 мм)",
            mount_spec: "Статор 4× М2 (Ø12 / Ø16 мм), ротор 4× М2 (Ø12 мм)",
            expected_bbox: [28.0, 28.0, 13.4],
            mesh: build_motor_2204(),
        },
        PartSpec {
            id: "07_cell_26650",
            title: "Аккумулятор 26650 Li-Ion",
            qty_in_kit: "2 шт.",
            nominal_dims: "Ø26.40 × 65.20 мм",
            mount_spec: "Цилиндрическая ячейка 3.7 В (~4000–5000 мА·ч)",
            expected_bbox: [26.4, 26.4, 65.2],
            mesh: build_cell_26650(),
        },
        PartSpec {
            id: "08_pack_2s_26650",
            title: "Сборка 2S (2× 26650) в обоймах",
            qty_in_kit: "1 сборка",
            nominal_dims: "56.50 × 29.00 × 67.50 мм",
            mount_spec: mount_dims_note(),
            expected_bbox: [56.5, 29.0, 67.5],
            mesh: build_pack_2s_26650(),
        },
        PartSpec {
            id: "09_bms_2s_20a_blue",
            title: "2S BMS 20A с балансиром (Плата №1, синяя)",
            qty_in_kit: "1 шт. (основная)",
            nominal_dims: "48.00 × 20.00 × 3.9 мм",
            mount_spec: "Сквозные отв. пайки B−/BM/B+ слева и P−/P+ справа (R005 + 101)",
            expected_bbox: [48.0, 20.0, 3.9],
            mesh: build_bms_2s_blue(),
        },
        PartSpec {
            id: "10_bms_2s_20a_green",
            title: "2S BMS 20A с балансиром (Плата №2, зелёная HW-391)",
            qty_in_kit: "1 шт. (резервная)",
            nominal_dims: "48.00 × 20.00 × 3.9 мм",
            mount_spec: "SMD-площадки 0V/8.4V/4.2V и +/−; зазор ≥ 2 мм над резисторами 430",
            expected_bbox: [48.0, 20.0, 3.9],
            mesh: build_bms_2s_green(),
        },
        PartSpec {
            id: "11_lx_usc_v2_ip2326",
            title: "Зарядный модуль LX-USC-V2 (IP2326)",
            qty_in_kit: "1 шт.",
            nominal_dims: "31.00 × 18.00 × 6.9 мм (32.0 мм с выступом USB-C)",
            mount_spec: "Окно USB-C в корпусе 9.5 × 3.8 мм (или панельный удлинитель USB-C)",
            expected_bbox: [32.0, 18.0, 6.9],
            mesh: build_lx_usc_v2(),
        },
        PartSpec {
            id: "12_ina226_module",
            title: "Модуль мониторинга INA226 (CJMCU-226)",
            qty_in_kit: "1 шт.",
            nominal_dims: "27.00 × 20.00 × 4.5 мм",
            mount_spec: "Крепёжное отв. Ø3.2 мм (М3), шунт 2512 R010/R020, 8 пинов 2.54 мм",
            expected_bbox: [27.0, 20.0, 4.5],
            mesh: build_ina226(),
        },
        PartSpec {
            id: "13_mt3608_boost",
            title: "Повышающий DC-DC MT3608",
            qty_in_kit: "2 шт. (+1 запас)",
            nominal_dims: "36.50 × 17.00 × 14.0 мм (по винту потенциометра 3296W)",
            mount_spec: "Пазы 17.4 мм + доступ отвёрткой сверху к винту 3296W при настройке",
            expected_bbox: [36.5, 17.0, 14.0],
            mesh: build_mt3608(),
        },
        PartSpec {
            id: "14_weact_tps5450_buck",
            title: "WeAct Buck TPS5450 (5.0 В, 5 А)",
            qty_in_kit: "1 шт.",
            nominal_dims: "33.80 × 18.00 × 6.2 мм",
            mount_spec: "2 диагональных отв. Ø2.0 мм (М2) или пазы 18.4 мм",
            expected_bbox: [33.8, 18.0, 6.2],
            mesh: build_weact_tps5450(),
        },
        PartSpec {
            id: "15_weact_dcm1_buck",
            title: "WeAct Buck DCM1 (LGS5148, 3.3 В, 0.6 А)",
            qty_in_kit: "1 шт.",
            nominal_dims: "18.00 × 11.22 × 4.2 мм",
            mount_spec: "Торцевые площадки 2.54 мм, перемычка снизу запаяна на 3.3V",
            expected_bbox: [18.0, 11.22, 4.2],
            mesh: build_weact_dcm1(),
        },
        PartSpec {
            id: "16_cd74hc4067_mux",
            title: "Мультиплексор CD74HC4067 (16 каналов)",
            qty_in_kit: "1 шт.",
            nominal_dims: "40.60 × 17.80 × 4.0 мм",
            mount_spec: "2×12 пинов 2.54 мм, между рядами 15.24 мм (крепёжных отверстий нет)",
            expected_bbox: [40.6, 17.8, 4.0],
            mesh: build_cd74hc4067(),
        },
        PartSpec {
            id: "17_toggle_mts102_103",
            title: "Мини-тумблер MTS-102 / MTS-103 (все 4 вида)",
            qty_in_kit: "По числу каналов",
            nominal_dims: "Корпус 13.2 × 8.0 × 10.0 мм, полная высота ~29.8 мм",
            mount_spec: "Отверстие панели Ø6.2 мм (резьба M6×0.75), шаг между тумблерами ≥ 16 мм",
            expected_bbox: [13.2, 8.66, 29.8],
            mesh: build_toggle_mts102(),
        },
        PartSpec {
            id: "18_rocker_switch_kcd1",
            title: "Выключатель питания KCD1 (5–10 А)",
            qty_in_kit: "1 шт.",
            nominal_dims: "Рамка 23.0 × 17.0 мм, глубина с контактами 26.8 мм",
            mount_spec: "Прямоугольное окно в стенке корпуса 21.2 × 15.0 мм",
            expected_bbox: [23.0, 17.0, 26.9],
            mesh: build_rocker_kcd1(),
        },
        PartSpec {
            id: "19_bearing_608zz",
            title: "Опорный подшипник вала руля 608ZZ",
            qty_in_kit: "1 шт.",
            nominal_dims: "Ø22.00 × Ø8.00 × 7.00 мм",
            mount_spec: "Посадочное гнездо в 3D-печати Ø22.15..22.20 мм, вал руля Ø8.0 мм",
            expected_bbox: [22.0, 22.0, 7.0],
            mesh: build_bearing_608zz(),
        },
        PartSpec {
            id: "20_protection_passives",
            title: "Защитная группа (1000 мкФ 25В + SMBJ15CA + PTC 1A)",
            qty_in_kit: "2× (Конд.+TVS) + 1× PTC",
            nominal_dims: "Конд. Ø10×16 мм, TVS SMB 5.3×3.6×2.2 мм, PTC диск Ø7.5×2.6 мм",
            mount_spec: "Конденсатор шаг выводов 5.0 мм; ставить вплотную к Power +/− DRV8316CT",
            expected_bbox: [29.3, 10.0, 16.2],
            mesh: build_protection_passives(),
        },
    ]
}

const fn mount_dims_note() -> &'static str {
    "Межцентровое банок 27.5 мм, 2 секции-обоймы 56.5 × 29.0 × 9.0 мм + шины 0.2 мм"
}

fn build_full_kit_layout(parts: &[PartSpec]) -> Mesh {
    let mut all = Mesh::new();
    let find = |id: &str| -> &Mesh { &parts.iter().find(|p| p.id == id).unwrap().mesh };

    // Ряд 1 (верх): Хост M5Dial + моторы 2805 / 2204 + подшипник 608ZZ + органы панели
    all.merge_translated(find("01_m5dial"), -95.0, 62.0, 0.0);
    all.merge_translated(find("05_motor_2805_140kv"), -35.0, 62.0, 0.0);
    all.merge_translated(find("06_motor_2204_260kv"), 12.0, 62.0, 0.0);
    all.merge_translated(find("19_bearing_608zz"), 52.0, 62.0, 0.0);
    all.merge_translated(find("18_rocker_switch_kcd1"), 88.0, 62.0, 0.0);
    all.merge_translated(find("17_toggle_mts102_103"), 120.0, 62.0, 0.0);

    // Ряд 2: Оба FOC-узла (2× ESP32-S3 SuperMini + 2× DRV8316CT + 2× MT6835)
    all.merge_translated(find("02_esp32_s3_supermini"), -100.0, 12.0, 0.0);
    all.merge_translated(find("02_esp32_s3_supermini"), -62.0, 12.0, 0.0);
    all.merge_translated(find("03_drv8316ct_supermini"), -20.0, 12.0, 0.0);
    all.merge_translated(find("03_drv8316ct_supermini"), 20.0, 12.0, 0.0);
    all.merge_translated(find("04_mt6835_encoder"), 60.0, 12.0, 0.0);
    all.merge_translated(find("04_mt6835_encoder"), 96.0, 12.0, 0.0);

    // Слева отдельно высокий блок АКБ 2S 26650 (67.5 мм), чтобы не перекрывать платы в изометрии
    all.merge_translated(find("08_pack_2s_26650"), -162.0, -15.0, 0.0);

    // Ряд 3: Обе платы BMS + LX-USC-V2 + INA226 + защитная группа
    all.merge_translated(find("09_bms_2s_20a_blue"), -82.0, -34.0, 0.0);
    all.merge_translated(find("10_bms_2s_20a_green"), -82.0, -62.0, 0.0);
    all.merge_translated(find("11_lx_usc_v2_ip2326"), -18.0, -34.0, 0.0);
    all.merge_translated(find("12_ina226_module"), -18.0, -62.0, 0.0);
    all.merge_translated(find("20_protection_passives"), 42.0, -48.0, 0.0);
    all.merge_translated(find("07_cell_26650"), 96.0, -48.0, 0.0);

    // Ряд 4 (низ): 2× MT3608 + WeAct TPS5450 + WeAct DCM1 + CD74HC4067
    all.merge_translated(find("13_mt3608_boost"), -96.0, -102.0, 0.0);
    all.merge_translated(find("13_mt3608_boost"), -48.0, -102.0, 0.0);
    all.merge_translated(find("14_weact_tps5450_buck"), 0.0, -102.0, 0.0);
    all.merge_translated(find("15_weact_dcm1_buck"), 38.0, -102.0, 0.0);
    all.merge_translated(find("16_cd74hc4067_mux"), 82.0, -102.0, 0.0);

    all
}

// ======================= ЭКСПОРТ STL / OBJ / WEBGL HTML =======================

fn write_binary_stl(path: &Path, header_label: &str, mesh: &Mesh) -> std::io::Result<()> {
    let mut w = BufWriter::new(File::create(path)?);
    let mut hdr = [b' '; 80];
    let bytes = header_label.as_bytes();
    let n = bytes.len().min(80);
    hdr[..n].copy_from_slice(&bytes[..n]);
    w.write_all(&hdr)?;
    w.write_all(&(mesh.tris.len() as u32).to_le_bytes())?;

    for t in &mesh.tris {
        let nrm = t.normal();
        for c in nrm {
            w.write_all(&c.to_le_bytes())?;
        }
        for p in &t.v {
            for c in p {
                w.write_all(&c.to_le_bytes())?;
            }
        }
        w.write_all(&0u16.to_le_bytes())?;
    }
    w.flush()
}

fn write_mtl(path: &Path) -> std::io::Result<()> {
    let mut w = BufWriter::new(File::create(path)?);
    writeln!(w, "# WheelDongle Rev 2.0 Materials")?;
    for m in Mat::ALL {
        let [r, g, b] = m.rgb();
        writeln!(w, "newmtl {}", m.name())?;
        writeln!(w, "Kd {:.4} {:.4} {:.4}", r, g, b)?;
        writeln!(w, "Ka {:.4} {:.4} {:.4}", r * 0.25, g * 0.25, b * 0.25)?;
        writeln!(w, "Ks 0.25 0.25 0.25")?;
        writeln!(w, "Ns 40.0\n")?;
    }
    w.flush()
}

fn write_obj(path: &Path, obj_name: &str, mesh: &Mesh) -> std::io::Result<()> {
    let mut w = BufWriter::new(File::create(path)?);
    writeln!(w, "# WheelDongle Rev 2.0 — {} (1 unit = 1 mm)", obj_name)?;
    writeln!(w, "mtllib materials.mtl")?;
    writeln!(w, "o {}", obj_name)?;

    for t in &mesh.tris {
        for p in &t.v {
            writeln!(w, "v {:.4} {:.4} {:.4}", p[0], p[1], p[2])?;
        }
    }
    let mut cur_mat: Option<Mat> = None;
    for (idx, t) in mesh.tris.iter().enumerate() {
        if cur_mat != Some(t.mat) {
            writeln!(w, "usemtl {}", t.mat.name())?;
            cur_mat = Some(t.mat);
        }
        let b = idx * 3 + 1;
        writeln!(w, "f {} {} {}", b, b + 1, b + 2)?;
    }
    w.flush()
}

fn write_interactive_viewer(
    path: &Path,
    parts: &[PartSpec],
    layout: &Mesh,
    cutaway: &Mesh,
    full_assy: &Mesh,
    internals: &Mesh,
) -> std::io::Result<()> {
    let mut w = BufWriter::new(File::create(path)?);
    write!(
        w,
        r#"<!DOCTYPE html>
<html lang="ru">
<head>
<meta charset="utf-8" />
<title>WheelDongle Rev 2.0 — Интерактивный 3D-просмотрщик моделей оборудования (1:1 мм)</title>
<style>
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0;
    height: 100vh;
    display: grid;
    grid-template-columns: 340px 1fr;
    background: #0b1120;
    color: #e2e8f0;
    font-family: "Segoe UI", system-ui, sans-serif;
    overflow: hidden;
  }}
  aside {{
    background: #0f172a;
    border-right: 1px solid #1e293b;
    display: flex;
    flex-direction: column;
    overflow: hidden;
  }}
  .brand {{
    padding: 12px 14px;
    border-bottom: 1px solid #1e293b;
    background: #020617;
  }}
  .brand h1 {{ margin: 0 0 4px 0; font-size: 14.5px; color: #f8fafc; }}
  .brand p {{ margin: 0; font-size: 11.5px; color: #94a3b8; }}
  .part-list {{
    flex: 1;
    overflow-y: auto;
    padding: 8px;
  }}
  .part-btn {{
    width: 100%;
    text-align: left;
    background: #1e293b;
    color: #e2e8f0;
    border: 1px solid #334155;
    border-radius: 6px;
    padding: 7px 9px;
    margin-bottom: 5px;
    cursor: pointer;
    font-size: 12px;
    transition: background 0.12s;
  }}
  .part-btn:hover {{ background: #283548; }}
  .part-btn.active {{
    background: #1d4ed8;
    border-color: #60a5fa;
    color: #ffffff;
  }}
  .part-btn small {{
    display: block;
    color: #94a3b8;
    font-size: 10.5px;
    margin-top: 2px;
    font-family: Consolas, monospace;
  }}
  .part-btn.active small {{ color: #dbeafe; }}
  main {{
    position: relative;
    display: flex;
    flex-direction: column;
    height: 100vh;
  }}
  .hud-top {{
    position: absolute;
    top: 12px;
    left: 12px;
    right: 12px;
    display: flex;
    justify-content: space-between;
    align-items: flex-start;
    pointer-events: none;
    gap: 12px;
  }}
  .spec-card {{
    background: rgba(15, 23, 42, 0.90);
    border: 1px solid #334155;
    border-radius: 8px;
    padding: 10px 14px;
    max-width: 540px;
    pointer-events: auto;
    box-shadow: 0 6px 20px rgba(0, 0, 0, 0.35);
  }}
  .spec-card h2 {{ margin: 0 0 5px 0; font-size: 15px; color: #f8fafc; }}
  .spec-row {{ font-size: 12px; color: #cbd5e1; margin: 3px 0; }}
  .spec-row span {{ color: #38bdf8; font-family: Consolas, monospace; font-weight: 700; }}
  .cam-bar {{
    display: flex;
    flex-wrap: wrap;
    gap: 6px;
    pointer-events: auto;
  }}
  .cam-bar button {{
    background: rgba(15, 23, 42, 0.9);
    color: #e2e8f0;
    border: 1px solid #475569;
    border-radius: 6px;
    padding: 6px 10px;
    font-size: 11.5px;
    font-weight: 600;
    cursor: pointer;
  }}
  .cam-bar button:hover {{ background: #1e293b; border-color: #94a3b8; }}
  .hud-bottom {{
    position: absolute;
    bottom: 10px;
    left: 14px;
    background: rgba(15, 23, 42, 0.82);
    border: 1px solid #334155;
    border-radius: 6px;
    padding: 5px 10px;
    font-size: 11px;
    color: #94a3b8;
    pointer-events: none;
  }}
  canvas {{
    width: 100%;
    height: 100%;
    display: block;
    cursor: grab;
  }}
  canvas:active {{ cursor: grabbing; }}
</style>
</head>
<body>
<aside>
  <div class="brand">
    <h1>WheelDongle Rev 2.5 — 8-угольные адаптеры MT6835 &amp; Модульные кассеты FOC</h1>
    <p>Полная 3D-компоновка + 33 детали и подсборки (1:1 мм) · Офлайн WebGL</p>
  </div>
  <div class="part-list" id="partList"></div>
</aside>
<main>
  <canvas id="glCanvas"></canvas>
  <div class="hud-top">
    <div class="spec-card">
      <h2 id="spTitle">—</h2>
      <div class="spec-row">Комплект: <span id="spQty">—</span> · Файл: <span id="spFile">—</span></div>
      <div class="spec-row">Паспортные габариты: <span id="spNom">—</span></div>
      <div class="spec-row">Расчётный BBox сетки: <span id="spBbox">—</span></div>
      <div class="spec-row">Посадка / крепёж: <span id="spMount">—</span></div>
    </div>
    <div class="cam-bar">
      <button onclick="setView('iso')">Изометрия</button>
      <button onclick="setView('top')">Сверху (XY)</button>
      <button onclick="setView('front')">Спереди (XZ)</button>
      <button onclick="setView('side')">Сбоку (YZ)</button>
      <button onclick="toggleBbox()" id="btnBbox">Габарит: ВКЛ</button>
      <button onclick="toggleGrid()" id="btnGrid">Сетка 10мм: ВКЛ</button>
    </div>
  </div>
  <div class="hud-bottom">ЛКМ — вращение · ПКМ / Shift+ЛКМ — панорама · Колесо — масштаб (шаг сетки = 10 мм)</div>
</main>
<script>
const MODELS = [
"#
    )?;

    // Сборки корпуса Colt 2011 × FlySky NB4+ первыми пунктами
    let (sub_2805, sub_2204_exp, sub_foc_mod) = enclosure::build_subassembly_showcase_meshes();
    let (sub_trig_assy, sub_trig_exp) = enclosure::build_trigger_bow_showcase_meshes();
    write_js_model_entry(
        &mut w,
        "00_colt2011_cutaway_assembly",
        "★ Корпус Rev 2.6 — РАЗРЕЗ (скоба газа/тормоза + 8-угольники + кассеты FOC)",
        "Полная сборка в разрезе",
        "Двухопорная скоба газа/тормоза (2204 + 608ZZ, рег. паз 13.5..19.5 мм, упоры ±15.8 мм)",
        "8-угольные площадки MT6835, валы 6×2 мм, 2 кассеты DRV8316+S3, M5Dial на оси рукоятки",
        cutaway,
    )?;
    write_js_model_entry(
        &mut w,
        "00_colt2011_full_assembly",
        "★ Корпус Rev 2.6 — ВНЕШНИЙ ВИД (скошенная защитная скоба и грани)",
        "Готовый пульт в сборе",
        "Анатомический курок Colt 2011 + регулируемая скоба тормоза NB4+, руль Ø56 мм",
        "Устойчивая широкая скошенная база 142 × 82 × 34→17 мм со сменной площадкой",
        full_assy,
    )?;
    write_js_model_entry(
        &mut w,
        "00_subassy_trigger_bow",
        "★ УЗЕЛ: Двухопорная скоба газа/тормоза в сборе (608ZZ + курок + скоба NB4+ + 2204)",
        "Курковый FFB-узел в сборе",
        "Рычаг Colt 2011 (7 рифлей, П-паз) + рег. скоба тормоза NB4+ (М2.5, проём 13.5..19.5 мм)",
        "Две соосные опоры (ротор 2204 + подшипник 608ZZ на цапфе Ø8 мм) полностью убирают перекос",
        &sub_trig_assy,
    )?;
    write_js_model_entry(
        &mut w,
        "00_subassy_trigger_exploded",
        "★ УЗЕЛ (ВЗРЫВ-СХЕМА): Скоба газа/тормоза + цапфа 608ZZ + вал 6×2 + 2204 + MT6835",
        "Полная взрыв-схема привода курка",
        "Стяжка 4×М2 (Ø12 мм): цапфа 35 -> рычаг 24 -> магнитный вал 32 -> ротор 2204",
        "Сверху П-салазки со сквозным пазом 2.7×6.8 мм под винт М2.5 регулировки скобы тормоза",
        &sub_trig_exp,
    )?;
    write_js_model_entry(
        &mut w,
        "00_subassy_foc_cassette",
        "★ УЗЕЛ: Модульная кассета DRV8316CT + ESP32-S3 SuperMini в сборе",
        "Готовый съёмный FOC-модуль (2 шт. в пульте)",
        "Низ: DRV8316CT на 4×М2 (22×22 мм) + обдув радиатора; Верх: S3 в салазках с защёлкой",
        "Устанавливается в корпус целиком на 2 винта М3, полный доступ к USB-C и клеммникам",
        &sub_foc_mod,
    )?;
    write_js_model_entry(
        &mut w,
        "00_subassy_2805_encoder",
        "★ УЗЕЛ: Гимбал 2805 + 8-угольная площадка + печатный вал 6×2 + MT6835",
        "Рулевой узел энкодера в сборе",
        "4×М2.5 в статор 2805 (0°/90°) + 4×М2 стойки с выносом 5.4 мм под MT6835 (45°, 17.5×17.5)",
        "Печатный вал Ø5.20 мм сквозь гимбал держит магнит 6×2 мм на зазоре 1.1 мм от чипа",
        &sub_2805,
    )?;
    write_js_model_entry(
        &mut w,
        "00_subassy_2204_exploded",
        "★ УЗЕЛ (РАЗНЕСЁННЫЙ): Гимбал 2204 + 8-угольник + вал 6×2 + MT6835",
        "Курковый узел энкодера (взрыв-схема)",
        "4×М2 в статор 2204 (Ø12/16 мм) + 4×М2 выносные стойки 4.6 мм под MT6835 (17.5×17.5)",
        "Печатный вал Ø3.20 мм (с каналом армирования Ø1.55 мм) + чашка магнита Ø6×2 мм",
        &sub_2204_exp,
    )?;
    write_js_model_entry(
        &mut w,
        "00_colt2011_internals_layout",
        "★ Корпус Rev 2.5 — РЕНТГЕН (все 29 узлов в 3D)",
        "29 узлов без пластика корпуса",
        "2 модульные кассеты FOC, оба 8-угольника MT6835, печатные валы 6×2, АКБ и DC-DC",
        "Проверка всех воздушных зазоров и соосности магнитов 6×2 мм",
        internals,
    )?;
    write_js_model_entry(
        &mut w,
        "00_full_kit_layout",
        "00. Витрина всех компонентов на плите",
        "Полный набор Rev 2.0",
        "Сетка 1:1 в миллиметрах",
        "Все 20 моделей оборудования на одной плоскости",
        layout,
    )?;

    for p in parts {
        write_js_model_entry(
            &mut w,
            p.id,
            p.title,
            p.qty_in_kit,
            p.nominal_dims,
            p.mount_spec,
            &p.mesh,
        )?;
    }

    write!(
        w,
        r#"];

const canvas = document.getElementById('glCanvas');
const gl = canvas.getContext('webgl', {{ antialias: true }});

const VS = `
attribute vec3 aPos;
attribute vec3 aNrm;
attribute vec3 aCol;
uniform mat4 uMVP;
varying vec3 vNrm;
varying vec3 vCol;
void main() {{
  vNrm = aNrm;
  vCol = aCol;
  gl_Position = uMVP * vec4(aPos, 1.0);
}}`;

const FS = `
precision mediump float;
varying vec3 vNrm;
varying vec3 vCol;
uniform float uUnlit;
void main() {{
  if (uUnlit > 0.5) {{
    gl_FragColor = vec4(vCol, 1.0);
    return;
  }}
  vec3 n = normalize(vNrm);
  vec3 l1 = normalize(vec3(0.55, -0.45, 0.70));
  vec3 l2 = normalize(vec3(-0.50, 0.60, 0.35));
  float d = max(dot(n, l1), 0.0) * 0.68 + max(dot(n, l2), 0.0) * 0.28 + 0.26;
  gl_FragColor = vec4(min(vCol * d, vec3(1.0)), 1.0);
}}`;

function compile(type, src) {{
  const s = gl.createShader(type);
  gl.shaderSource(s, src);
  gl.compileShader(s);
  return s;
}}
const prog = gl.createProgram();
gl.attachShader(prog, compile(gl.VERTEX_SHADER, VS));
gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, FS));
gl.linkProgram(prog);
gl.useProgram(prog);

const locPos = gl.getAttribLocation(prog, 'aPos');
const locNrm = gl.getAttribLocation(prog, 'aNrm');
const locCol = gl.getAttribLocation(prog, 'aCol');
const locMVP = gl.getUniformLocation(prog, 'uMVP');
const locUnlit = gl.getUniformLocation(prog, 'uUnlit');

const triBuf = gl.createBuffer();
const lineBuf = gl.createBuffer();
let triCount = 0;
let lineCount = 0;
let showBbox = true;
let showGrid = true;
let activeIdx = 0;

let yaw = -0.65, pitch = 0.62, dist = 160;
let panX = 0, panY = 0, panZ = 0;

function buildLineBuffer(m) {{
  const lines = [];
  const pushL = (x0,y0,z0, x1,y1,z1, r,g,b) => {{
    lines.push(x0,y0,z0, 0,0,1, r,g,b, x1,y1,z1, 0,0,1, r,g,b);
  }};
  if (showGrid) {{
    const span = Math.max(80, Math.ceil(Math.max(m.size[0], m.size[1]) * 0.7 / 10) * 10 + 20);
    for (let g = -span; g <= span; g += 10) {{
      const major = (g === 0);
      const c = major ? 0.36 : 0.17;
      pushL(g, -span, 0, g, span, 0, c, c + (major?0.08:0), c + (major?0.15:0.03));
      pushL(-span, g, 0, span, g, 0, c, c + (major?0.08:0), c + (major?0.15:0.03));
    }}
  }}
  if (showBbox) {{
    const [x0,y0,z0] = m.min, [x1,y1,z1] = m.max;
    const pts = [
      [x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0],
      [x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]
    ];
    const edges = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
    for (const [a,b] of edges) {{
      pushL(pts[a][0],pts[a][1],pts[a][2], pts[b][0],pts[b][1],pts[b][2], 0.22, 0.74, 0.97);
    }}
  }}
  lineCount = lines.length / 9;
  gl.bindBuffer(gl.ARRAY_BUFFER, lineBuf);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(lines), gl.STATIC_DRAW);
}}

function selectModel(idx) {{
  activeIdx = idx;
  const m = MODELS[idx];
  document.querySelectorAll('.part-btn').forEach((b, i) => b.classList.toggle('active', i === idx));
  document.getElementById('spTitle').textContent = m.title;
  document.getElementById('spQty').textContent = m.qty;
  document.getElementById('spFile').textContent = 'cad/stl/' + m.id + '.stl';
  document.getElementById('spNom').textContent = m.nominal;
  document.getElementById('spBbox').textContent =
    m.size[0].toFixed(2) + ' × ' + m.size[1].toFixed(2) + ' × ' + m.size[2].toFixed(2) + ' мм';
  document.getElementById('spMount').textContent = m.mount;

  // Распаковка компактного буфера треугольников
  const raw = m.data;
  const nTri = raw.length / 12;
  const arr = new Float32Array(nTri * 3 * 9);
  let o = 0;
  for (let i = 0; i < raw.length; i += 12) {{
    const ax=raw[i], ay=raw[i+1], az=raw[i+2];
    const bx=raw[i+3], by=raw[i+4], bz=raw[i+5];
    const cx=raw[i+6], cy=raw[i+7], cz=raw[i+8];
    const cr=raw[i+9], cg=raw[i+10], cb=raw[i+11];
    const ux=bx-ax, uy=by-ay, uz=bz-az;
    const wx=cx-ax, wy=cy-ay, wz=cz-az;
    let nx = uy*wz - uz*wy, ny = uz*wx - ux*wz, nz = ux*wy - uy*wx;
    const l = Math.hypot(nx, ny, nz) || 1;
    nx/=l; ny/=l; nz/=l;
    const vs = [[ax,ay,az],[bx,by,bz],[cx,cy,cz]];
    for (const v of vs) {{
      arr[o++]=v[0]; arr[o++]=v[1]; arr[o++]=v[2];
      arr[o++]=nx;   arr[o++]=ny;   arr[o++]=nz;
      arr[o++]=cr;   arr[o++]=cg;   arr[o++]=cb;
    }}
  }}
  triCount = nTri * 3;
  gl.bindBuffer(gl.ARRAY_BUFFER, triBuf);
  gl.bufferData(gl.ARRAY_BUFFER, arr, gl.STATIC_DRAW);

  panX = 0.5 * (m.min[0] + m.max[0]);
  panY = 0.5 * (m.min[1] + m.max[1]);
  panZ = 0.5 * (m.min[2] + m.max[2]);
  dist = Math.max(38, Math.hypot(m.size[0], m.size[1], m.size[2]) * 1.65);
  buildLineBuffer(m);
  draw();
}}

function setView(kind) {{
  if (kind === 'iso')   {{ yaw = -0.65; pitch = 0.62; }}
  if (kind === 'top')   {{ yaw = 0.0;   pitch = 1.565; }}
  if (kind === 'front') {{ yaw = 0.0;   pitch = 0.02; }}
  if (kind === 'side')  {{ yaw = 1.5708; pitch = 0.02; }}
  draw();
}}
function toggleBbox() {{
  showBbox = !showBbox;
  document.getElementById('btnBbox').textContent = 'Габарит: ' + (showBbox ? 'ВКЛ' : 'ВЫКЛ');
  buildLineBuffer(MODELS[activeIdx]);
  draw();
}}
function toggleGrid() {{
  showGrid = !showGrid;
  document.getElementById('btnGrid').textContent = 'Сетка 10мм: ' + (showGrid ? 'ВКЛ' : 'ВЫКЛ');
  buildLineBuffer(MODELS[activeIdx]);
  draw();
}}

function matMul(a, b) {{
  const r = new Float32Array(16);
  for (let i = 0; i < 4; i++)
    for (let j = 0; j < 4; j++)
      r[j*4+i] = a[0*4+i]*b[j*4+0] + a[1*4+i]*b[j*4+1] + a[2*4+i]*b[j*4+2] + a[3*4+i]*b[j*4+3];
  return r;
}}
function perspective(fov, asp, near, far) {{
  const f = 1 / Math.tan(fov / 2), nf = 1 / (near - far);
  return new Float32Array([f/asp,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
}}
function lookAt(eye, ctr, up) {{
  let zx = eye[0]-ctr[0], zy = eye[1]-ctr[1], zz = eye[2]-ctr[2];
  let zl = Math.hypot(zx,zy,zz)||1; zx/=zl; zy/=zl; zz/=zl;
  let xx = up[1]*zz - up[2]*zy, xy = up[2]*zx - up[0]*zz, xz = up[0]*zy - up[1]*zx;
  let xl = Math.hypot(xx,xy,xz)||1; xx/=xl; xy/=xl; xz/=xl;
  let yx = zy*xz - zz*xy, yy = zz*xx - zx*xz, yz = zx*xy - zy*xx;
  return new Float32Array([
    xx, yx, zx, 0,
    xy, yy, zy, 0,
    xz, yz, zz, 0,
    -(xx*eye[0]+xy*eye[1]+xz*eye[2]),
    -(yx*eye[0]+yy*eye[1]+yz*eye[2]),
    -(zx*eye[0]+zy*eye[1]+zz*eye[2]), 1
  ]);
}}

function bindAttribs(buf) {{
  gl.bindBuffer(gl.ARRAY_BUFFER, buf);
  gl.enableVertexAttribArray(locPos);
  gl.vertexAttribPointer(locPos, 3, gl.FLOAT, false, 36, 0);
  gl.enableVertexAttribArray(locNrm);
  gl.vertexAttribPointer(locNrm, 3, gl.FLOAT, false, 36, 12);
  gl.enableVertexAttribArray(locCol);
  gl.vertexAttribPointer(locCol, 3, gl.FLOAT, false, 36, 24);
}}

function draw() {{
  const dpr = window.devicePixelRatio || 1;
  const w = Math.floor(canvas.clientWidth * dpr);
  const h = Math.floor(canvas.clientHeight * dpr);
  if (canvas.width !== w || canvas.height !== h) {{ canvas.width = w; canvas.height = h; }}
  gl.viewport(0, 0, w, h);
  gl.clearColor(0.043, 0.067, 0.125, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);

  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const eye = [
    panX + dist * cp * Math.sin(yaw),
    panY - dist * cp * Math.cos(yaw),
    panZ + dist * sp
  ];
  const mvp = matMul(perspective(0.72, w / Math.max(1, h), 1.0, 2500.0), lookAt(eye, [panX, panY, panZ], [0, 0, 1]));
  gl.uniformMatrix4fv(locMVP, false, mvp);

  gl.uniform1f(locUnlit, 0.0);
  bindAttribs(triBuf);
  gl.drawArrays(gl.TRIANGLES, 0, triCount);

  if (lineCount > 0) {{
    gl.uniform1f(locUnlit, 1.0);
    bindAttribs(lineBuf);
    gl.drawArrays(gl.LINES, 0, lineCount);
  }}
}}

let drag = 0, lx = 0, ly = 0;
canvas.addEventListener('contextmenu', e => e.preventDefault());
canvas.addEventListener('mousedown', e => {{
  drag = (e.button === 2 || e.shiftKey) ? 2 : 1;
  lx = e.clientX; ly = e.clientY;
}});
window.addEventListener('mouseup', () => drag = 0);
window.addEventListener('mousemove', e => {{
  if (!drag) return;
  const dx = e.clientX - lx, dy = e.clientY - ly;
  lx = e.clientX; ly = e.clientY;
  if (drag === 1) {{
    yaw += dx * 0.008;
    pitch = Math.max(-1.55, Math.min(1.565, pitch + dy * 0.008));
  }} else {{
    const s = dist * 0.0016;
    panX -= dx * Math.cos(yaw) * s;
    panY -= dx * Math.sin(yaw) * s;
    panZ += dy * s;
  }}
  draw();
}});
canvas.addEventListener('wheel', e => {{
  e.preventDefault();
  dist = Math.max(12, Math.min(900, dist * (e.deltaY > 0 ? 1.11 : 0.90)));
  draw();
}}, {{ passive: false }});
window.addEventListener('resize', draw);

const listEl = document.getElementById('partList');
MODELS.forEach((m, i) => {{
  const b = document.createElement('button');
  b.className = 'part-btn';
  b.innerHTML = `<strong>${{m.title}}</strong><small>${{m.size[0].toFixed(1)}} × ${{m.size[1].toFixed(1)}} × ${{m.size[2].toFixed(1)}} мм · ${{m.qty}}</small>`;
  b.onclick = () => selectModel(i);
  listEl.appendChild(b);
}});
selectModel(0);
</script>
</body>
</html>
"#
    )?;
    w.flush()
}

fn write_js_model_entry(
    w: &mut BufWriter<File>,
    id: &str,
    title: &str,
    qty: &str,
    nominal: &str,
    mount: &str,
    mesh: &Mesh,
) -> std::io::Result<()> {
    let (mn, mx) = mesh.bbox();
    let sz = mesh.size();
    write!(
        w,
        "{{id:{:?},title:{:?},qty:{:?},nominal:{:?},mount:{:?},min:[{:.2},{:.2},{:.2}],max:[{:.2},{:.2},{:.2}],size:[{:.2},{:.2},{:.2}],data:[",
        id, title, qty, nominal, mount, mn[0], mn[1], mn[2], mx[0], mx[1], mx[2], sz[0], sz[1], sz[2]
    )?;
    for (idx, t) in mesh.tris.iter().enumerate() {
        if idx > 0 {
            write!(w, ",")?;
        }
        let c = t.mat.rgb();
        write!(
            w,
            "{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2}",
            t.v[0][0],
            t.v[0][1],
            t.v[0][2],
            t.v[1][0],
            t.v[1][1],
            t.v[1][2],
            t.v[2][0],
            t.v[2][1],
            t.v[2][2],
            c[0],
            c[1],
            c[2]
        )?;
    }
    writeln!(w, "]}},")
}

fn repo_root() -> PathBuf {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    manifest_dir
        .parent()
        .and_then(|p| p.parent())
        .expect("repo root")
        .to_path_buf()
}

fn main() -> std::io::Result<()> {
    let root = repo_root();
    let stl_dir = root.join("cad").join("stl");
    let obj_dir = root.join("cad").join("obj");
    let docs_dir = root.join("docs");
    fs::create_dir_all(&stl_dir)?;
    fs::create_dir_all(&obj_dir)?;
    fs::create_dir_all(&docs_dir)?;

    let mut parts = build_catalog();
    let layout = build_full_kit_layout(&parts);
    enclosure::verify_packaging_clearances().expect("3D packaging collision check failed");
    let (cutaway, full_assy, internals, enclosure_parts) = enclosure::build_enclosure_specs();
    parts.extend(enclosure_parts);

    write_mtl(&obj_dir.join("materials.mtl"))?;
    for (id, label, mesh) in [
        ("00_full_kit_layout", "WheelDongle Rev 2.0 Full Kit Layout (mm)", &layout),
        ("00_colt2011_cutaway_assembly", "WheelDongle Colt 2011 Cutaway Assembly (mm)", &cutaway),
        ("00_colt2011_full_assembly", "WheelDongle Colt 2011 Full Assembly (mm)", &full_assy),
        ("00_colt2011_internals_layout", "WheelDongle Colt 2011 Internals 3D (mm)", &internals),
    ] {
        write_binary_stl(&stl_dir.join(format!("{}.stl", id)), label, mesh)?;
        write_obj(&obj_dir.join(format!("{}.obj", id)), id, mesh)?;
    }

    for p in &parts {
        let stl_path = stl_dir.join(format!("{}.stl", p.id));
        let obj_path = obj_dir.join(format!("{}.obj", p.id));
        write_binary_stl(&stl_path, p.title, &p.mesh)?;
        write_obj(&obj_path, p.id, &p.mesh)?;
        let sz = p.mesh.size();
        for axis in 0..3 {
            let diff = (sz[axis] - p.expected_bbox[axis]).abs();
            assert!(
                diff <= 0.6,
                "bbox mismatch on {} axis {}: got {:.2} mm, expected {:.2} mm",
                p.id,
                axis,
                sz[axis],
                p.expected_bbox[axis]
            );
        }
        println!(
            "[OK] {:<25} | {:>5} tris | {:>6.2} x {:>6.2} x {:>6.2} mm",
            p.id,
            p.mesh.tris.len(),
            sz[0],
            sz[1],
            sz[2]
        );
    }

    let viewer_path = docs_dir.join("equipment_3d_viewer.html");
    write_interactive_viewer(&viewer_path, &parts, &layout, &cutaway, &full_assy, &internals)?;
    println!(
        "[OK] Exported {} part models + Colt 2011 assemblies + offline 3D viewer ({} full assy tris)",
        parts.len(),
        full_assy.tris.len()
    );

    let args: Vec<String> = std::env::args().collect();
    if let Some(pos) = args.iter().position(|a| a == "--render-png") {
        if let Some(out_png) = args.get(pos + 1) {
            render_mesh_iso_png(&layout, Path::new(out_png), 1400, 920)?;
            println!("[OK] Rendered Z-buffer verification preview -> {}", out_png);
        }
    }
    if let Some(pos) = args.iter().position(|a| a == "--render-4view") {
        if let Some(out_png) = args.get(pos + 1) {
            if let Some(parent) = Path::new(out_png).parent() {
                fs::create_dir_all(parent)?;
            }
            enclosure::render_colt2011_4view_png(Path::new(out_png), &cutaway, &full_assy, &internals)?;
            println!("[OK] Rendered 4-view Colt 2011 cross-section & assembly sheet -> {}", out_png);
        }
    }
    if let Some(pos) = args.iter().position(|a| a == "--render-subassy") {
        if let Some(out_png) = args.get(pos + 1) {
            if let Some(parent) = Path::new(out_png).parent() {
                fs::create_dir_all(parent)?;
            }
            enclosure::render_subassemblies_4view_png(Path::new(out_png))?;
            println!("[OK] Rendered 4-view gimbal encoder & modular FOC subassemblies -> {}", out_png);
        }
    }
    if let Some(pos) = args.iter().position(|a| a == "--render-trigger") {
        if let Some(out_png) = args.get(pos + 1) {
            if let Some(parent) = Path::new(out_png).parent() {
                fs::create_dir_all(parent)?;
            }
            enclosure::render_trigger_bow_4view_png(Path::new(out_png))?;
            println!("[OK] Rendered 4-view throttle/brake bow subassembly sheet -> {}", out_png);
        }
    }
    Ok(())
}

/// Программный Z-буфер рендерер в PNG (без сжатия DEFLATE store-блоки) для визуальной верификации геометрии.
fn render_mesh_iso_png(mesh: &Mesh, path: &Path, w: usize, h: usize) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let mut rgb = vec![[13u8, 19, 33]; w * h];
    let mut zbuf = vec![f32::NEG_INFINITY; w * h];

    let (mn, mx) = mesh.bbox();
    let cx = 0.5 * (mn[0] + mx[0]);
    let cy = 0.5 * (mn[1] + mx[1]);
    let cz = 0.5 * (mn[2] + mx[2]);

    let yaw: f32 = -0.58;
    let pitch: f32 = 0.72;
    let (sy, cyw) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();

    let project = |p: [f32; 3]| -> [f32; 3] {
        let dx = p[0] - cx;
        let dy = p[1] - cy;
        let dz = p[2] - cz;
        let rx = dx * cyw + dy * sy;
        let ry = -dx * sy + dy * cyw;
        let vy = ry * sp + dz * cp;
        let vz = -ry * cp + dz * sp;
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
    let scale = ((w as f32 * 0.90) / (pmax[0] - pmin[0]).max(1.0))
        .min((h as f32 * 0.88) / (pmax[1] - pmin[1]).max(1.0));
    let midx = 0.5 * (pmin[0] + pmax[0]);
    let midy = 0.5 * (pmin[1] + pmax[1]);

    let light1 = [0.48f32, -0.42, 0.77];
    let light2 = [-0.55f32, 0.55, 0.62];

    for t in &mesh.tris {
        let n = t.normal();
        let d1 = (n[0] * light1[0] + n[1] * light1[1] + n[2] * light1[2]).max(0.0);
        let d2 = (n[0] * light2[0] + n[1] * light2[1] + n[2] * light2[2]).max(0.0);
        let shade = (0.26 + 0.68 * d1 + 0.25 * d2).min(1.15);
        let base = t.mat.rgb();
        let col = [
            ((base[0] * shade).clamp(0.0, 1.0) * 255.0) as u8,
            ((base[1] * shade).clamp(0.0, 1.0) * 255.0) as u8,
            ((base[2] * shade).clamp(0.0, 1.0) * 255.0) as u8,
        ];

        let mut sc = [[0.0f32; 3]; 3];
        for i in 0..3 {
            let pv = project(t.v[i]);
            sc[i][0] = (w as f32) * 0.5 + (pv[0] - midx) * scale;
            sc[i][1] = (h as f32) * 0.5 - (pv[1] - midy) * scale;
            sc[i][2] = pv[2];
        }

        let min_x = sc[0][0].min(sc[1][0]).min(sc[2][0]).floor().max(0.0) as i32;
        let max_x = sc[0][0]
            .max(sc[1][0])
            .max(sc[2][0])
            .ceil()
            .min((w - 1) as f32) as i32;
        let min_y = sc[0][1].min(sc[1][1]).min(sc[2][1]).floor().max(0.0) as i32;
        let max_y = sc[0][1]
            .max(sc[1][1])
            .max(sc[2][1])
            .ceil()
            .min((h - 1) as f32) as i32;

        let edge = |a: [f32; 3], b: [f32; 3], px: f32, py: f32| -> f32 {
            (px - a[0]) * (b[1] - a[1]) - (py - a[1]) * (b[0] - a[0])
        };
        let area = edge(sc[0], sc[1], sc[2][0], sc[2][1]);
        if area.abs() < 1e-4 {
            continue;
        }
        let inv_area = 1.0 / area;

        for py in min_y..=max_y {
            for px in min_x..=max_x {
                let fx = px as f32 + 0.5;
                let fy = py as f32 + 0.5;
                let w0 = edge(sc[1], sc[2], fx, fy) * inv_area;
                let w1 = edge(sc[2], sc[0], fx, fy) * inv_area;
                let w2 = edge(sc[0], sc[1], fx, fy) * inv_area;
                if w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0 {
                    let z = w0 * sc[0][2] + w1 * sc[1][2] + w2 * sc[2][2];
                    let idx = (py as usize) * w + (px as usize);
                    if z > zbuf[idx] {
                        zbuf[idx] = z;
                        rgb[idx] = col;
                    }
                }
            }
        }
    }

    write_stored_png(path, w as u32, h as u32, &rgb)
}

fn crc32_png(chunks: &[&[u8]]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for slice in chunks {
        for &b in *slice {
            crc ^= b as u32;
            for _ in 0..8 {
                crc = if (crc & 1) != 0 {
                    (crc >> 1) ^ 0xEDB8_8320
                } else {
                    crc >> 1
                };
            }
        }
    }
    !crc
}

fn write_png_chunk(w: &mut BufWriter<File>, kind: &[u8; 4], data: &[u8]) -> std::io::Result<()> {
    w.write_all(&(data.len() as u32).to_be_bytes())?;
    w.write_all(kind)?;
    w.write_all(data)?;
    let crc = crc32_png(&[kind, data]);
    w.write_all(&crc.to_be_bytes())
}

pub(crate) fn write_stored_png(path: &Path, width: u32, height: u32, pixels: &[[u8; 3]]) -> std::io::Result<()> {
    let mut w = BufWriter::new(File::create(path)?);
    w.write_all(&[137, 80, 78, 71, 13, 10, 26, 10])?;

    let mut ihdr = [0u8; 13];
    ihdr[0..4].copy_from_slice(&width.to_be_bytes());
    ihdr[4..8].copy_from_slice(&height.to_be_bytes());
    ihdr[8] = 8; // bit depth
    ihdr[9] = 2; // RGB truecolor
    write_png_chunk(&mut w, b"IHDR", &ihdr)?;

    let row_len = 1 + (width as usize) * 3;
    let mut raw = Vec::with_capacity(row_len * (height as usize));
    for y in 0..(height as usize) {
        raw.push(0); // filter: None
        let base = y * (width as usize);
        for x in 0..(width as usize) {
            raw.extend_from_slice(&pixels[base + x]);
        }
    }

    // Zlib stream with uncompressed DEFLATE blocks (max 65535 bytes each) + Adler32
    let mut zdata = Vec::with_capacity(raw.len() + (raw.len() / 65535 + 2) * 5 + 6);
    zdata.extend_from_slice(&[0x78, 0x01]);
    let chunks: Vec<&[u8]> = raw.chunks(65_535).collect();
    for (i, ch) in chunks.iter().enumerate() {
        let last = if i + 1 == chunks.len() { 1u8 } else { 0u8 };
        zdata.push(last);
        let len = ch.len() as u16;
        zdata.extend_from_slice(&len.to_le_bytes());
        zdata.extend_from_slice(&(!len).to_le_bytes());
        zdata.extend_from_slice(ch);
    }
    let mut s1: u32 = 1;
    let mut s2: u32 = 0;
    for &b in &raw {
        s1 = (s1 + b as u32) % 65_521;
        s2 = (s2 + s1) % 65_521;
    }
    let adler = (s2 << 16) | s1;
    zdata.extend_from_slice(&adler.to_be_bytes());

    write_png_chunk(&mut w, b"IDAT", &zdata)?;
    write_png_chunk(&mut w, b"IEND", &[])?;
    w.flush()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn colt2011_packaging_has_zero_collisions_across_pm15mm_trigger_stroke() {
        enclosure::verify_packaging_clearances()
            .expect("Colt 2011 3D packaging collision or trigger guard interference");
    }

    #[test]
    fn all_equipment_models_match_verified_dimensions() {
        let parts = build_catalog();
        assert_eq!(parts.len(), 20);
        for p in &parts {
            assert!(
                !p.mesh.tris.is_empty(),
                "model {} has no triangles",
                p.id
            );
            for t in &p.mesh.tris {
                for v in &t.v {
                    for c in v {
                        assert!(c.is_finite(), "non-finite vertex in {}", p.id);
                    }
                }
                assert!(t.area2() > 1e-9, "degenerate triangle in {}", p.id);
            }
            let sz = p.mesh.size();
            for axis in 0..3 {
                let diff = (sz[axis] - p.expected_bbox[axis]).abs();
                assert!(
                    diff <= 0.6,
                    "bbox mismatch on {} axis {}: got {:.2} mm, expected {:.2} mm",
                    p.id,
                    axis,
                    sz[axis],
                    p.expected_bbox[axis]
                );
            }
        }
    }
}
