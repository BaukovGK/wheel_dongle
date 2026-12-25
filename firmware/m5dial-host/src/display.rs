#![cfg(feature = "board-m5dial")]

use core::fmt::Write as _;

use embassy_time::Timer;
use embedded_graphics::mono_font::ascii::{FONT_10X20, FONT_6X10};
use embedded_graphics::mono_font::MonoTextStyle;
use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::{Arc, PrimitiveStyle, Rectangle};
use embedded_graphics::text::{Alignment, Text};
use esp_hal::gpio::Output;
use esp_hal::spi::master::Spi;
use esp_hal::Blocking;
use heapless::String;
use static_cell::StaticCell;
use wheel_host_core::{
    BleLinkState, CalibMenuItem, DialDashMode, DialUi, MainMenuItem, OutputMode, Screen,
    TuningParam,
};
use wheel_protocol::{AxisId, StatusFlags};

use crate::config::ui::{DISPLAY_HEIGHT as HEIGHT, DISPLAY_WIDTH as WIDTH};

const FB_BYTES: usize = (WIDTH as usize) * (HEIGHT as usize) * 2;
static FRAMEBUFFER: StaticCell<[u8; FB_BYTES]> = StaticCell::new();

/// Драйвер круглого TFT-экрана GC9A01 (240×240, RGB565) на M5Dial (`SPI2`) с полным буфером кадра в RAM.
///
/// Использование встроенного метода `esp_hal::spi::master::Spi::write` гарантирует вызов
/// `setup_full_duplex()` и `flush()` до переключения линий `DC` и `CS`, а кадровый буфер
/// полностью устраняет мерцание при перерисовке интерфейса.
///
/// Распиновка M5Dial: `MOSI=GPIO5, SCK=GPIO6, CS=GPIO7, DC=GPIO4, RST=GPIO8, BL=GPIO9`.
pub struct Gc9a01Display<'d> {
    spi: Spi<'d, Blocking>,
    cs: Output<'d>,
    dc: Output<'d>,
    rst: Output<'d>,
    bl: Output<'d>,
    fb: &'static mut [u8; FB_BYTES],
}

impl<'d> Gc9a01Display<'d> {
    pub fn new(
        spi: Spi<'d, Blocking>,
        cs: Output<'d>,
        dc: Output<'d>,
        rst: Output<'d>,
        bl: Output<'d>,
    ) -> Self {
        let fb = FRAMEBUFFER.init([0u8; FB_BYTES]);
        Self {
            spi,
            cs,
            dc,
            rst,
            bl,
            fb,
        }
    }

    /// Аппаратный сброс и стандартная инициализация GC9A01 (RGB565, 240×240, инверсия ON).
    pub async fn init(&mut self) {
        self.bl.set_low();
        self.cs.set_high();
        self.dc.set_high();
        self.rst.set_high();
        Timer::after_millis(10).await;
        self.rst.set_low();
        Timer::after_millis(20).await;
        self.rst.set_high();
        Timer::after_millis(120).await;

        self.cmd(0xEF, &[]);
        self.cmd(0xEB, &[0x14]);
        self.cmd(0xFE, &[]);
        self.cmd(0xEF, &[]);
        self.cmd(0xEB, &[0x14]);
        self.cmd(0x84, &[0x40]);
        self.cmd(0x85, &[0xFF]);
        self.cmd(0x86, &[0xFF]);
        self.cmd(0x87, &[0xFF]);
        self.cmd(0x88, &[0x0A]);
        self.cmd(0x89, &[0x21]);
        self.cmd(0x8A, &[0x00]);
        self.cmd(0x8B, &[0x80]);
        self.cmd(0x8C, &[0x01]);
        self.cmd(0x8D, &[0x01]);
        self.cmd(0x8E, &[0xFF]);
        self.cmd(0x8F, &[0xFF]);
        self.cmd(0xB6, &[0x00, 0x20]);
        self.cmd(0x36, &[0x08]); // MADCTL: BGR
        self.cmd(0x3A, &[0x05]); // COLMOD: 16-bit RGB565
        self.cmd(0x90, &[0x08, 0x08, 0x08, 0x08]);
        self.cmd(0xBD, &[0x06]);
        self.cmd(0xBC, &[0x00]);
        self.cmd(0xFF, &[0x60, 0x01, 0x04]);
        self.cmd(0xC3, &[0x13]);
        self.cmd(0xC4, &[0x13]);
        self.cmd(0xC9, &[0x22]);
        self.cmd(0xBE, &[0x11]);
        self.cmd(0xE1, &[0x10, 0x0E]);
        self.cmd(0xDF, &[0x21, 0x0C, 0x02]);
        self.cmd(0xF0, &[0x45, 0x09, 0x08, 0x08, 0x26, 0x2A]);
        self.cmd(0xF1, &[0x43, 0x70, 0x72, 0x36, 0x37, 0x6F]);
        self.cmd(0xF2, &[0x45, 0x09, 0x08, 0x08, 0x26, 0x2A]);
        self.cmd(0xF3, &[0x43, 0x70, 0x72, 0x36, 0x37, 0x6F]);
        self.cmd(0xED, &[0x1B, 0x0B]);
        self.cmd(0xAE, &[0x77]);
        self.cmd(0xCD, &[0x63]);
        self.cmd(0xE8, &[0x34]);
        self.cmd(0x62, &[0x18, 0x0D, 0x71, 0xED, 0x70, 0x70, 0x18, 0x0F, 0x71, 0xEF, 0x70, 0x70]);
        self.cmd(0x63, &[0x18, 0x11, 0x71, 0xF1, 0x70, 0x70, 0x18, 0x13, 0x71, 0xF3, 0x70, 0x70]);
        self.cmd(0x64, &[0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07]);
        self.cmd(0x66, &[0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00, 0x00, 0x00]);
        self.cmd(0x67, &[0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10, 0x32, 0x98]);
        self.cmd(0x74, &[0x10, 0x85, 0x80, 0x00, 0x00, 0x4E, 0x00]);
        self.cmd(0x98, &[0x3E, 0x07]);
        self.cmd(0x35, &[]);
        self.cmd(0x21, &[]); // Display Inversion ON
        self.cmd(0x11, &[]); // Sleep Out
        Timer::after_millis(120).await;
        self.cmd(0x29, &[]); // Display ON
        Timer::after_millis(20).await;

        self.fb.fill(0);
        self.flush_frame();
        self.bl.set_high();
    }

    /// Отправляет весь кадровый буфер `240×240` в контроллер GC9A01 одной непрерывной транзакцией SPI.
    pub fn flush_frame(&mut self) {
        self.set_window(0, 0, WIDTH - 1, HEIGHT - 1);
        self.cs.set_low();
        self.dc.set_low();
        let _ = self.spi.write(&[0x2C]);
        self.dc.set_high();
        for chunk in self.fb.chunks(4096) {
            let _ = self.spi.write(chunk);
        }
        self.cs.set_high();
    }

    fn cmd(&mut self, reg: u8, data: &[u8]) {
        self.cs.set_low();
        self.dc.set_low();
        let _ = self.spi.write(&[reg]);
        if !data.is_empty() {
            self.dc.set_high();
            let _ = self.spi.write(data);
        }
        self.cs.set_high();
    }

    fn set_window(&mut self, x0: u16, y0: u16, x1: u16, y1: u16) {
        self.cmd(
            0x2A,
            &[(x0 >> 8) as u8, x0 as u8, (x1 >> 8) as u8, x1 as u8],
        );
        self.cmd(
            0x2B,
            &[(y0 >> 8) as u8, y0 as u8, (y1 >> 8) as u8, y1 as u8],
        );
    }
}

impl OriginDimensions for Gc9a01Display<'_> {
    fn size(&self) -> Size {
        Size::new(WIDTH as u32, HEIGHT as u32)
    }
}

impl DrawTarget for Gc9a01Display<'_> {
    type Color = Rgb565;
    type Error = core::convert::Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        let w = WIDTH as usize;
        let h = HEIGHT as usize;
        for Pixel(pt, color) in pixels {
            if pt.x >= 0 && (pt.x as usize) < w && pt.y >= 0 && (pt.y as usize) < h {
                let idx = ((pt.y as usize) * w + (pt.x as usize)) * 2;
                let raw = color.into_storage().to_be_bytes();
                self.fb[idx] = raw[0];
                self.fb[idx + 1] = raw[1];
            }
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Self::Color) -> Result<(), Self::Error> {
        let clipped = area.intersection(&self.bounding_box());
        if clipped.size.width == 0 || clipped.size.height == 0 {
            return Ok(());
        }
        let raw = color.into_storage().to_be_bytes();
        if clipped.top_left.x == 0
            && clipped.top_left.y == 0
            && clipped.size.width == WIDTH as u32
            && clipped.size.height == HEIGHT as u32
            && raw[0] == raw[1]
        {
            self.fb.fill(raw[0]);
            return Ok(());
        }

        let w = WIDTH as usize;
        let x0 = clipped.top_left.x as usize;
        let y0 = clipped.top_left.y as usize;
        let cw = clipped.size.width as usize;
        let ch = clipped.size.height as usize;

        for y in y0..(y0 + ch) {
            let row_base = (y * w + x0) * 2;
            for px in self.fb[row_base..row_base + cw * 2].chunks_exact_mut(2) {
                px[0] = raw[0];
                px[1] = raw[1];
            }
        }
        Ok(())
    }
}

/// Отрисовывает текущий экран `DialUi` на круглом дисплее M5Dial (240×240).
pub fn render_ui(disp: &mut Gc9a01Display<'_>, ui: &DialUi) {
    let _ = disp.clear(Rgb565::BLACK);

    let title_style = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let sub_style = MonoTextStyle::new(&FONT_6X10, Rgb565::CSS_LIGHT_GRAY);
    let dim_style = MonoTextStyle::new(&FONT_6X10, Rgb565::new(12, 24, 12));
    let accent_style = MonoTextStyle::new(&FONT_10X20, Rgb565::CYAN);
    let edit_style = MonoTextStyle::new(&FONT_10X20, Rgb565::CSS_ORANGE);
    let warn_style = MonoTextStyle::new(&FONT_6X10, Rgb565::RED);

    if ui.estop_active {
        let _ = Arc::new(Point::new(4, 4), 232, 0.0.deg(), 360.0.deg())
            .into_styled(PrimitiveStyle::with_stroke(Rgb565::RED, 4))
            .draw(disp);
    }

    match ui.screen {
        Screen::Dashboard => {
            let bg_arc = PrimitiveStyle::with_stroke(Rgb565::new(6, 12, 6), 8);
            let _ = Arc::new(Point::new(12, 12), 216, 200.0.deg(), 140.0.deg())
                .into_styled(bg_arc)
                .draw(disp);
            let _ = Arc::new(Point::new(12, 12), 216, 20.0.deg(), 140.0.deg())
                .into_styled(bg_arc)
                .draw(disp);

            // Активная дуга руля от 270° (12 часов)
            let steer_sweep = (ui.latest_telem.steer_norm as f32 / 32767.0) * 65.0;
            let steer_color = if steer_sweep >= 0.0 {
                Rgb565::GREEN
            } else {
                Rgb565::CYAN
            };
            let _ = Arc::new(Point::new(12, 12), 216, 270.0.deg(), steer_sweep.deg())
                .into_styled(PrimitiveStyle::with_stroke(steer_color, 8))
                .draw(disp);

            // Активная дуга газа/тормоза от 90° (6 часов)
            let thr_sweep = -(ui.latest_telem.throttle_norm as f32 / 32767.0) * 65.0;
            let thr_color = if ui.latest_telem.throttle_norm >= 0 {
                Rgb565::CSS_ORANGE
            } else {
                Rgb565::RED
            };
            let _ = Arc::new(Point::new(12, 12), 216, 90.0.deg(), thr_sweep.deg())
                .into_styled(PrimitiveStyle::with_stroke(thr_color, 8))
                .draw(disp);

            // Режим вывода (USB / BLE ADV|OK|OFF / RC / HYB) и статус STM32
            let mut mode_line = String::<32>::new();
            let _ = if ui.estop_active {
                write!(mode_line, "E-STOP (CLICK)")
            } else if ui.mode == OutputMode::BleHid {
                write!(
                    mode_line,
                    "[BLE {}] {}",
                    ui.ble_state.short_label(),
                    if ui.stm_connected { "STM OK" } else { "NO STM" }
                )
            } else {
                write!(
                    mode_line,
                    "[{}] {}",
                    ui.mode.short_label(),
                    if ui.stm_connected { "STM OK" } else { "NO STM" }
                )
            };
            let mode_style = if ui.estop_active || !ui.stm_connected {
                warn_style
            } else if ui.mode == OutputMode::BleHid && ui.ble_state == BleLinkState::Connected {
                MonoTextStyle::new(&FONT_6X10, Rgb565::CYAN)
            } else {
                sub_style
            };
            let _ = Text::with_alignment(
                mode_line.as_str(),
                Point::new(120, 62),
                mode_style,
                Alignment::Center,
            )
            .draw(disp);

            let _ = Text::with_alignment(
                ui.profiles.active().name,
                Point::new(120, 96),
                title_style,
                Alignment::Center,
            )
            .draw(disp);

            // Телеметрия АКБ (INA219) или силовой шины V_BUS
            let mut bat_line = String::<40>::new();
            if ui.battery.sensor_ok {
                let _ = write!(
                    bat_line,
                    "BAT {}.{}V {}%",
                    ui.battery.voltage_mv / 1000,
                    (ui.battery.voltage_mv % 1000) / 100,
                    ui.battery.soc_pct
                );
            } else {
                let _ = write!(
                    bat_line,
                    "VBUS {}.{}V",
                    ui.latest_telem.v_bus_mv / 1000,
                    (ui.latest_telem.v_bus_mv % 1000) / 100
                );
            }
            let _ = Text::with_alignment(
                bat_line.as_str(),
                Point::new(120, 128),
                accent_style,
                Alignment::Center,
            )
            .draw(disp);

            // Нагрев 2805/2204 и режим крутилки (Trim / Aux)
            let mut therm_line = String::<40>::new();
            let _ = write!(
                therm_line,
                "T 2805:{}% 2204:{}%",
                ui.latest_telem.thermal_pct[0], ui.latest_telem.thermal_pct[1]
            );
            let _ = Text::with_alignment(
                therm_line.as_str(),
                Point::new(120, 156),
                if ui.has_fault() { warn_style } else { sub_style },
                Alignment::Center,
            )
            .draw(disp);

            let mut dial_line = String::<32>::new();
            let _ = match ui.dial_mode {
                DialDashMode::QuickRangeTrim => write!(
                    dial_line,
                    "DIAL +/-{} deg",
                    ui.profiles.active().steering.haptic.endstop.max_deg as i32
                ),
                DialDashMode::AuxDialChannel => {
                    write!(dial_line, "DIAL AUX {}", (ui.dial_aux_value as i32 * 100) / 32767)
                }
            };
            let _ = Text::with_alignment(
                dial_line.as_str(),
                Point::new(120, 178),
                dim_style,
                Alignment::Center,
            )
            .draw(disp);
        }

        Screen::MainMenu { idx } => {
            let len = MainMenuItem::ALL.len();
            let prev = MainMenuItem::ALL[(idx + len - 1) % len];
            let curr = MainMenuItem::ALL[idx % len];
            let next = MainMenuItem::ALL[(idx + 1) % len];

            let _ = Text::with_alignment("MAIN MENU", Point::new(120, 52), sub_style, Alignment::Center)
                .draw(disp);
            let _ = Text::with_alignment(prev.label(), Point::new(120, 88), dim_style, Alignment::Center)
                .draw(disp);

            let curr_label = if curr == MainMenuItem::ToggleDialMode {
                ui.dial_mode.label()
            } else {
                curr.label()
            };
            let _ = Text::with_alignment(curr_label, Point::new(120, 122), accent_style, Alignment::Center)
                .draw(disp);
            let _ = Text::with_alignment(next.label(), Point::new(120, 156), dim_style, Alignment::Center)
                .draw(disp);
            let _ = Text::with_alignment("HOLD=DASH", Point::new(120, 192), dim_style, Alignment::Center)
                .draw(disp);
        }

        Screen::Profiles => {
            let _ = Text::with_alignment("PROFILE", Point::new(120, 72), sub_style, Alignment::Center)
                .draw(disp);
            let active = ui.profiles.active();
            let _ = Text::with_alignment(active.name, Point::new(120, 118), accent_style, Alignment::Center)
                .draw(disp);
            let mut info = String::<40>::new();
            let _ = write!(
                info,
                "+/-{} deg  K={}.{}",
                active.steering.haptic.endstop.max_deg as i32,
                active.steering.haptic.spring.pos_k1 as i32,
                ((active.steering.haptic.spring.pos_k1 * 10.0) as i32) % 10
            );
            let _ = Text::with_alignment(info.as_str(), Point::new(120, 154), sub_style, Alignment::Center)
                .draw(disp);
            let _ = Text::with_alignment("CLICK=MENU", Point::new(120, 188), dim_style, Alignment::Center)
                .draw(disp);
        }

        Screen::LiveTuning {
            axis,
            param_idx,
            editing,
        } => {
            let axis_name = match axis {
                AxisId::Steering => "STEERING 2805",
                AxisId::Throttle => "THROTTLE 2204",
            };
            let _ = Text::with_alignment(axis_name, Point::new(120, 76), sub_style, Alignment::Center)
                .draw(disp);

            if param_idx >= TuningParam::ALL.len() {
                let _ = Text::with_alignment("<- BACK", Point::new(120, 122), accent_style, Alignment::Center)
                    .draw(disp);
                let _ = Text::with_alignment("CLICK TO EXIT", Point::new(120, 160), dim_style, Alignment::Center)
                    .draw(disp);
            } else {
                let param = TuningParam::ALL[param_idx];
                let cfg = ui.profiles.axis_config(axis);
                let (val, ratio) = param.read_value(cfg);

                let arc_color = if editing {
                    Rgb565::CSS_ORANGE
                } else {
                    Rgb565::CYAN
                };
                let _ = Arc::new(Point::new(12, 12), 216, 135.0.deg(), 270.0.deg())
                    .into_styled(PrimitiveStyle::with_stroke(Rgb565::new(6, 12, 6), 10))
                    .draw(disp);
                let _ = Arc::new(Point::new(12, 12), 216, 135.0.deg(), (ratio * 270.0).deg())
                    .into_styled(PrimitiveStyle::with_stroke(arc_color, 10))
                    .draw(disp);

                let _ = Text::with_alignment(param.label(), Point::new(120, 108), title_style, Alignment::Center)
                    .draw(disp);

                let mut val_str = String::<24>::new();
                let scaled = (val * 100.0) as i32;
                let _ = write!(val_str, "{}.{:02}", scaled / 100, (scaled % 100).abs());
                let _ = Text::with_alignment(
                    val_str.as_str(),
                    Point::new(120, 146),
                    if editing { edit_style } else { accent_style },
                    Alignment::Center,
                )
                .draw(disp);

                let hint = if editing { "EDIT (CLICK=OK)" } else { "BROWSE (CLICK=EDIT)" };
                let _ = Text::with_alignment(hint, Point::new(120, 182), dim_style, Alignment::Center)
                    .draw(disp);
            }
        }

        Screen::AuxPower { page } => {
            let _ = Text::with_alignment("AUX & POWER", Point::new(120, 48), sub_style, Alignment::Center)
                .draw(disp);

            if page == 0 {
                let mut row1 = String::<40>::new();
                let mut row2 = String::<40>::new();
                let sw_ch = |v: i16| if v < -10000 { 'L' } else if v > 10000 { 'H' } else { 'M' };
                let _ = write!(
                    row1,
                    "SW1:{} SW2:{} SW3:{} SW4:{}",
                    sw_ch(ui.latest_telem.aux[0]),
                    sw_ch(ui.latest_telem.aux[1]),
                    sw_ch(ui.latest_telem.aux[2]),
                    sw_ch(ui.latest_telem.aux[3])
                );
                let _ = write!(row2, "BTNS: 0x{:04X}", ui.latest_telem.buttons_mask);
                let _ = Text::with_alignment(row1.as_str(), Point::new(120, 108), accent_style, Alignment::Center)
                    .draw(disp);
                let _ = Text::with_alignment(row2.as_str(), Point::new(120, 144), sub_style, Alignment::Center)
                    .draw(disp);
            } else {
                let mut pwr1 = String::<40>::new();
                let mut pwr2 = String::<40>::new();
                let _ = write!(
                    pwr1,
                    "INA {}.{}V {}mA",
                    ui.battery.voltage_mv / 1000,
                    (ui.battery.voltage_mv % 1000) / 100,
                    ui.battery.current_ma
                );
                let _ = write!(
                    pwr2,
                    "VBUS {}.{}V  {}%",
                    ui.latest_telem.v_bus_mv / 1000,
                    (ui.latest_telem.v_bus_mv % 1000) / 100,
                    ui.battery.soc_pct
                );
                let _ = Text::with_alignment(pwr1.as_str(), Point::new(120, 108), accent_style, Alignment::Center)
                    .draw(disp);
                let _ = Text::with_alignment(pwr2.as_str(), Point::new(120, 144), sub_style, Alignment::Center)
                    .draw(disp);
            }
            let _ = Text::with_alignment("TURN=PAGE CLICK=BACK", Point::new(120, 188), dim_style, Alignment::Center)
                .draw(disp);
        }

        Screen::Calibration { item_idx } => {
            let len = CalibMenuItem::ALL.len();
            let prev = CalibMenuItem::ALL[(item_idx + len - 1) % len];
            let curr = CalibMenuItem::ALL[item_idx % len];
            let next = CalibMenuItem::ALL[(item_idx + 1) % len];

            let _ = Text::with_alignment("CALIBRATION", Point::new(120, 52), sub_style, Alignment::Center)
                .draw(disp);
            let _ = Text::with_alignment(prev.label(), Point::new(120, 88), dim_style, Alignment::Center)
                .draw(disp);
            let _ = Text::with_alignment(curr.label(), Point::new(120, 122), accent_style, Alignment::Center)
                .draw(disp);
            let _ = Text::with_alignment(next.label(), Point::new(120, 156), dim_style, Alignment::Center)
                .draw(disp);

            let mut st_str = String::<36>::new();
            let _ = write!(
                st_str,
                "S:{}  T:{}",
                if ui.latest_telem.status.contains(StatusFlags::STEER_CALIBRATED) {
                    "OK"
                } else {
                    "--"
                },
                if ui.latest_telem.status.contains(StatusFlags::THROTTLE_CALIBRATED) {
                    "OK"
                } else {
                    "--"
                }
            );
            let _ = Text::with_alignment(st_str.as_str(), Point::new(120, 190), sub_style, Alignment::Center)
                .draw(disp);
        }
    }

    disp.flush_frame();
}
