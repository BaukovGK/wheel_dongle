use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_usb::class::hid::{Config as HidConfig, HidWriter, State as HidState};
use embassy_usb::{Builder, Config as UsbConfig, UsbDevice};
use esp_hal::otg_fs::asynch::{Config as OtgConfig, Driver as OtgDriver};
use esp_hal::otg_fs::Usb;
use esp_hal::peripherals::{GPIO19, GPIO20, USB0};
use log::info;
use static_cell::StaticCell;
use wheel_host_core::{
    WheelHidReport, WHEEL_HID_REPORT_DESCRIPTOR, WHEEL_HID_REPORT_LEN,
};

use crate::config::usb_hid::{
    HID_POLL_MS, USB_MANUFACTURER, USB_MAX_POWER_MA, USB_PID, USB_PRODUCT, USB_SERIAL, USB_VID,
};

pub type EspUsbDriver = OtgDriver<'static>;

/// Последний сформированный 18-байтовый отчёт USB HID (публикуется главным циклом до 250 Гц).
static HID_REPORT_SIGNAL: Signal<CriticalSectionRawMutex, WheelHidReport> = Signal::new();

/// Статические буферы стека `embassy-usb` (без динамической памяти).
struct UsbStaticBuffers {
    ep_out: [u8; 256],
    config_desc: [u8; 256],
    bos_desc: [u8; 256],
    control_buf: [u8; 64],
    hid_state: HidState<'static>,
}

static USB_BUFS: StaticCell<UsbStaticBuffers> = StaticCell::new();

/// Удобный интерфейс публикации очередного HID-отчёта в задачу USB-C.
pub struct UsbHidBridge;

impl UsbHidBridge {
    #[inline]
    pub fn publish(report: WheelHidReport) {
        HID_REPORT_SIGNAL.signal(report);
    }
}

/// Собирает нативный USB-C OTG HID-джойстик ESP32-S3 (`GPIO 20` DP / `GPIO 19` DM).
pub fn init_usb_hid(
    usb0: USB0<'static>,
    dp: GPIO20<'static>,
    dm: GPIO19<'static>,
) -> (
    UsbDevice<'static, EspUsbDriver>,
    HidWriter<'static, EspUsbDriver, WHEEL_HID_REPORT_LEN>,
) {
    let bufs = USB_BUFS.init(UsbStaticBuffers {
        ep_out: [0u8; 256],
        config_desc: [0u8; 256],
        bos_desc: [0u8; 256],
        control_buf: [0u8; 64],
        hid_state: HidState::new(),
    });

    let usb_periph = Usb::new(usb0, dp, dm);
    let driver = OtgDriver::new(usb_periph, &mut bufs.ep_out, OtgConfig::default());

    let mut dev_cfg = UsbConfig::new(USB_VID, USB_PID);
    dev_cfg.manufacturer = Some(USB_MANUFACTURER);
    dev_cfg.product = Some(USB_PRODUCT);
    dev_cfg.serial_number = Some(USB_SERIAL);
    dev_cfg.max_power = USB_MAX_POWER_MA;
    dev_cfg.max_packet_size_0 = 64;

    let mut builder = Builder::new(
        driver,
        dev_cfg,
        &mut bufs.config_desc,
        &mut bufs.bos_desc,
        &mut [],
        &mut bufs.control_buf,
    );

    let hid_cfg = HidConfig {
        report_descriptor: WHEEL_HID_REPORT_DESCRIPTOR,
        request_handler: None,
        poll_ms: HID_POLL_MS,
        max_packet_size: 64,
    };

    let writer = HidWriter::<_, WHEEL_HID_REPORT_LEN>::new(&mut builder, &mut bufs.hid_state, hid_cfg);
    let usb = builder.build();
    info!("USB-C OTG HID Joystick initialized (18-byte report, 250 Hz)");
    (usb, writer)
}

/// Фоновая задача протокола USB OTG.
#[embassy_executor::task]
pub async fn usb_device_task(mut usb: UsbDevice<'static, EspUsbDriver>) {
    usb.run().await;
}

/// Фоновая задача отправки 18-байтовых HID-отчётов на ПК.
#[embassy_executor::task]
pub async fn usb_hid_tx_task(mut writer: HidWriter<'static, EspUsbDriver, WHEEL_HID_REPORT_LEN>) {
    loop {
        let report = HID_REPORT_SIGNAL.wait().await;
        let bytes = report.to_bytes();
        let _ = writer.write(&bytes).await;
    }
}
