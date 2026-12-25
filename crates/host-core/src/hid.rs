use wheel_protocol::TelemetryFast;

/// Размер одного HID отчёта (USB-C и BLE HOGP) в байтах.
/// 18 байт помещаются в один минимальный пакет BLE ATT MTU (23 - 3 = 20 байт) без фрагментации.
pub const WHEEL_HID_REPORT_LEN: usize = 18;
const _: () = assert!(WHEEL_HID_REPORT_LEN <= 20);

/// Report ID для BLE HID over GATT (HOGP) Input Report (соответствует дескриптору `0x2908 = [0x01, 0x01]`).
pub const WHEEL_BLE_HID_REPORT_ID: u8 = 0x01;

/// USB HID Report Descriptor для игрового руля/джойстика WheelDongle (18 байт):
/// - 16 кнопок (2 байта): тумблеры/кнопки с CD74HC4067 + кнопка M5Dial
/// - Ось X (i16, -32767..+32767): Рулевое колесо (Steering)
/// - Ось Y (i16, -32767..+32767): Совмещённый газ/тормоз (для RC-симуляторов и аркад)
/// - Ось Z (u16, 0..65535): Раздельный Газ (Assetto Corsa, BeamNG, Dirt Rally)
/// - Ось Rz (u16, 0..65535): Раздельный Тормоз
/// - Оси Rx, Ry, Slider, Dial (4 × i16, -32767..+32767): 4 доп. канала `aux[0..4]` от CD74HC4067
///   (3-позиционные тумблеры КПП/дифференциала/режимов или крутилки триммеров)
pub const WHEEL_HID_REPORT_DESCRIPTOR: &[u8] = &[
    0x05, 0x01, // Usage Page (Generic Desktop)
    0x09, 0x04, // Usage (Joystick)
    0xA1, 0x01, // Collection (Application)
    // --- 16 кнопок (2 байта) ---
    0x05, 0x09, //   Usage Page (Button)
    0x19, 0x01, //   Usage Minimum (Button 1)
    0x29, 0x10, //   Usage Maximum (Button 16)
    0x15, 0x00, //   Logical Minimum (0)
    0x25, 0x01, //   Logical Maximum (1)
    0x75, 0x01, //   Report Size (1 bit)
    0x95, 0x10, //   Report Count (16)
    0x81, 0x02, //   Input (Data, Var, Abs)
    // --- Оси X (руль) и Y (совмещённый газ/тормоз): signed 16-bit (4 байта) ---
    0x05, 0x01, //   Usage Page (Generic Desktop)
    0x09, 0x30, //   Usage (X)
    0x09, 0x31, //   Usage (Y)
    0x16, 0x01, 0x80, // Logical Minimum (-32767)
    0x26, 0xFF, 0x7F, // Logical Maximum (32767)
    0x75, 0x10, //   Report Size (16 bits)
    0x95, 0x02, //   Report Count (2)
    0x81, 0x02, //   Input (Data, Var, Abs)
    // --- Оси Z (газ) и Rz (тормоз): unsigned 16-bit (4 байта) ---
    0x09, 0x32, //   Usage (Z)
    0x09, 0x35, //   Usage (Rz)
    0x15, 0x00, //   Logical Minimum (0)
    0x27, 0xFF, 0xFF, 0x00, 0x00, // Logical Maximum (65535)
    0x75, 0x10, //   Report Size (16 bits)
    0x95, 0x02, //   Report Count (2)
    0x81, 0x02, //   Input (Data, Var, Abs)
    // --- 4 доп. канала AUX от CD74HC4067 (Rx, Ry, Slider, Dial): signed 16-bit (8 байт) ---
    0x09, 0x33, //   Usage (Rx)     -> aux[0]
    0x09, 0x34, //   Usage (Ry)     -> aux[1]
    0x09, 0x36, //   Usage (Slider) -> aux[2]
    0x09, 0x37, //   Usage (Dial)   -> aux[3]
    0x16, 0x01, 0x80, // Logical Minimum (-32767)
    0x26, 0xFF, 0x7F, // Logical Maximum (32767)
    0x75, 0x10, //   Report Size (16 bits)
    0x95, 0x04, //   Report Count (4)
    0x81, 0x02, //   Input (Data, Var, Abs)
    0xC0, // End Collection
];

/// BLE HID over GATT (HOGP) Report Map Descriptor для WheelDongle (Windows/Linux/macOS/Android/iOS):
/// использует тот же 18-байтовый формат `WheelHidReport::to_bytes()`, но с `Usage (Gamepad)` (`0x05`)
/// для максимальной совместимости с мобильными ОС и `Report ID (1)` (`0x85, 0x01`),
/// на который ссылается GATT-дескриптор `Report Reference` (`0x2908 = [0x01, 0x01]`).
pub const WHEEL_BLE_HID_REPORT_DESCRIPTOR: &[u8] = &[
    0x05, 0x01, // Usage Page (Generic Desktop)
    0x09, 0x05, // Usage (Gamepad)
    0xA1, 0x01, // Collection (Application)
    0x85, WHEEL_BLE_HID_REPORT_ID, // Report ID (1)
    // --- 16 кнопок (2 байта) ---
    0x05, 0x09, //   Usage Page (Button)
    0x19, 0x01, //   Usage Minimum (Button 1)
    0x29, 0x10, //   Usage Maximum (Button 16)
    0x15, 0x00, //   Logical Minimum (0)
    0x25, 0x01, //   Logical Maximum (1)
    0x75, 0x01, //   Report Size (1 bit)
    0x95, 0x10, //   Report Count (16)
    0x81, 0x02, //   Input (Data, Var, Abs)
    // --- Оси X (руль) и Y (совмещённый газ/тормоз): signed 16-bit (4 байта) ---
    0x05, 0x01, //   Usage Page (Generic Desktop)
    0x09, 0x30, //   Usage (X)
    0x09, 0x31, //   Usage (Y)
    0x16, 0x01, 0x80, // Logical Minimum (-32767)
    0x26, 0xFF, 0x7F, // Logical Maximum (32767)
    0x75, 0x10, //   Report Size (16 bits)
    0x95, 0x02, //   Report Count (2)
    0x81, 0x02, //   Input (Data, Var, Abs)
    // --- Оси Z (газ) и Rz (тормоз): unsigned 16-bit (4 байта) ---
    0x09, 0x32, //   Usage (Z)
    0x09, 0x35, //   Usage (Rz)
    0x15, 0x00, //   Logical Minimum (0)
    0x27, 0xFF, 0xFF, 0x00, 0x00, // Logical Maximum (65535)
    0x75, 0x10, //   Report Size (16 bits)
    0x95, 0x02, //   Report Count (2)
    0x81, 0x02, //   Input (Data, Var, Abs)
    // --- 4 доп. канала AUX от CD74HC4067 (Rx, Ry, Slider, Dial): signed 16-bit (8 байт) ---
    0x09, 0x33, //   Usage (Rx)     -> aux[0]
    0x09, 0x34, //   Usage (Ry)     -> aux[1]
    0x09, 0x36, //   Usage (Slider) -> aux[2]
    0x09, 0x37, //   Usage (Dial)   -> aux[3]
    0x16, 0x01, 0x80, // Logical Minimum (-32767)
    0x26, 0xFF, 0x7F, // Logical Maximum (32767)
    0x75, 0x10, //   Report Size (16 bits)
    0x95, 0x04, //   Report Count (4)
    0x81, 0x02, //   Input (Data, Var, Abs)
    0xC0, // End Collection
];

/// Формирует стандартную 7-байтовую характеристику `PnP ID` (`0x2A50`, Device Information Service)
/// для BLE HOGP (Vendor ID Source = `0x02` USB-IF, VID/PID/Product Version в little-endian).
pub const fn ble_pnp_id(vid: u16, pid: u16, version: u16) -> [u8; 7] {
    let v = vid.to_le_bytes();
    let p = pid.to_le_bytes();
    let r = version.to_le_bytes();
    [0x02, v[0], v[1], p[0], p[1], r[0], r[1]]
}

/// Упакованный 18-байтовый USB HID отчёт (little-endian).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct WheelHidReport {
    pub buttons: u16,
    pub steer_x: i16,
    pub combined_y: i16,
    pub gas_z: u16,
    pub brake_rz: u16,
    pub aux_rx: i16,
    pub aux_ry: i16,
    pub aux_slider: i16,
    pub aux_dial: i16,
}

impl WheelHidReport {
    /// Преобразует быструю телеметрию STM32 + локальные кнопки хоста в 18-байтовый HID-отчёт.
    pub fn from_telemetry(t: &TelemetryFast, host_buttons: u16) -> Self {
        let gas_z = if t.throttle_norm > 0 {
            ((t.throttle_norm as u32) * 2).min(65535) as u16
        } else {
            0
        };
        let brake_rz = if t.throttle_norm < 0 {
            ((-(t.throttle_norm as i32)) as u32 * 2).min(65535) as u16
        } else {
            0
        };

        Self {
            buttons: t.buttons_mask | (host_buttons << 12),
            steer_x: t.steer_norm,
            combined_y: t.throttle_norm,
            gas_z,
            brake_rz,
            aux_rx: t.aux[0],
            aux_ry: t.aux[1],
            aux_slider: t.aux[2],
            aux_dial: t.aux[3],
        }
    }

    pub fn to_bytes(self) -> [u8; WHEEL_HID_REPORT_LEN] {
        let mut out = [0u8; WHEEL_HID_REPORT_LEN];
        out[0..2].copy_from_slice(&self.buttons.to_le_bytes());
        out[2..4].copy_from_slice(&self.steer_x.to_le_bytes());
        out[4..6].copy_from_slice(&self.combined_y.to_le_bytes());
        out[6..8].copy_from_slice(&self.gas_z.to_le_bytes());
        out[8..10].copy_from_slice(&self.brake_rz.to_le_bytes());
        out[10..12].copy_from_slice(&self.aux_rx.to_le_bytes());
        out[12..14].copy_from_slice(&self.aux_ry.to_le_bytes());
        out[14..16].copy_from_slice(&self.aux_slider.to_le_bytes());
        out[16..18].copy_from_slice(&self.aux_dial.to_le_bytes());
        out
    }
}
