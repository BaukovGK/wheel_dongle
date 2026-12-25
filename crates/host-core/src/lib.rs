#![cfg_attr(not(test), no_std)]

pub mod demo;
pub mod hid;
pub mod profiles;
pub mod radio;
pub mod ui;

pub use demo::DemoAxisGenerator;
pub use hid::{
    ble_pnp_id, WheelHidReport, WHEEL_BLE_HID_REPORT_DESCRIPTOR, WHEEL_BLE_HID_REPORT_ID,
    WHEEL_HID_REPORT_DESCRIPTOR, WHEEL_HID_REPORT_LEN,
};
pub use profiles::{DeviceProfile, ProfileBank, TuningParam};
pub use radio::{build_radio_control, telemetry_to_ffb, BleLinkState, OutputMode};
pub use ui::{
    CalibMenuItem, DialDashMode, DialUi, GestureRecognizer, MainMenuItem, Screen, TouchGesture,
    UiAction,
};

#[cfg(test)]
mod tests {
    use wheel_protocol::{AxisId, RadioTelemetryPacket, TelemetryFast};

    use super::*;

    #[test]
    fn hid_report_splits_throttle_and_packs_aux_18_bytes() {
        let t_gas = TelemetryFast {
            steer_norm: -16000,
            throttle_norm: 20000,
            buttons_mask: 0x0005,
            aux: [-32767, 0, 32767, 12345, 0, 0, 0, 0],
            ..TelemetryFast::default()
        };
        let r_gas = WheelHidReport::from_telemetry(&t_gas, 0x0001);
        assert_eq!(r_gas.buttons, 0x1005);
        assert_eq!(r_gas.steer_x, -16000);
        assert_eq!(r_gas.combined_y, 20000);
        assert_eq!(r_gas.gas_z, 40000);
        assert_eq!(r_gas.brake_rz, 0);
        assert_eq!(r_gas.aux_rx, -32767);
        assert_eq!(r_gas.aux_slider, 32767);
        assert_eq!(r_gas.aux_dial, 12345);

        let bytes = r_gas.to_bytes();
        assert_eq!(bytes.len(), WHEEL_HID_REPORT_LEN);
        assert_eq!(i16::from_le_bytes([bytes[2], bytes[3]]), -16000);
        assert_eq!(u16::from_le_bytes([bytes[6], bytes[7]]), 40000);
        assert_eq!(i16::from_le_bytes([bytes[16], bytes[17]]), 12345);

        let t_brake = TelemetryFast {
            throttle_norm: -32767,
            ..TelemetryFast::default()
        };
        let r_brake = WheelHidReport::from_telemetry(&t_brake, 0);
        assert_eq!(r_brake.gas_z, 0);
        assert_eq!(r_brake.brake_rz, 65534);
    }

    #[test]
    fn profile_bank_respects_motor_voltage_limits() {
        let mut bank = ProfileBank::new();
        // 2805 140KV на руле ограничивается до 7.5 В
        let s = bank.adjust_param(AxisId::Steering, TuningParam::VoltageLimit, 100);
        assert!((s.haptic.voltage_limit_v - 7.5).abs() < 1e-5);
        // 2204 260KV на курке ограничивается строже — до 4.5 В
        let t = bank.adjust_param(AxisId::Throttle, TuningParam::VoltageLimit, 100);
        assert!((t.haptic.voltage_limit_v - 4.5).abs() < 1e-5);
    }

    #[test]
    fn dial_ui_rotary_browse_edit_navigation() {
        let mut ui = DialUi::new();
        assert_eq!(ui.screen, Screen::Dashboard);

        // Вращение на дашборде меняет диапазон руля на +5°
        let act = ui.on_encoder_turn(1);
        assert!(matches!(act, Some(UiAction::ApplyAxisConfig(_))));
        assert!((ui.profiles.active().steering.haptic.endstop.max_deg - 95.0).abs() < 1e-4);

        // Клик -> MainMenu(0 = Profiles) -> клик входит в Profiles -> 4 тика меняют пресет
        assert_eq!(ui.on_button_click(), None);
        assert_eq!(ui.screen, Screen::MainMenu { idx: 0 });
        assert_eq!(ui.on_button_click(), None);
        assert_eq!(ui.screen, Screen::Profiles);
        // Первые 3 тика в меню накапливаются без перескока, 4-й переключает профиль
        assert_eq!(ui.on_encoder_turn(1), None);
        assert_eq!(ui.on_encoder_turn(2), None);
        assert_eq!(ui.profiles.active().name, "RC Pistol 180");
        let act2 = ui.on_encoder_turn(1);
        assert!(matches!(act2, Some(UiAction::ApplyProfile { .. })));
        assert_eq!(ui.profiles.active().name, "PC Sim 540");

        // Клик -> обратно в MainMenu -> 4 тика к TuneSteering (1) -> клик входит в Browse
        assert_eq!(ui.on_button_click(), None);
        assert_eq!(ui.on_encoder_turn(3), None);
        assert_eq!(ui.screen, Screen::MainMenu { idx: 0 });
        assert_eq!(ui.on_encoder_turn(1), None);
        assert_eq!(ui.screen, Screen::MainMenu { idx: 1 });
        assert_eq!(ui.on_button_click(), None);
        assert_eq!(
            ui.screen,
            Screen::LiveTuning {
                axis: AxisId::Steering,
                param_idx: 0,
                editing: false,
            }
        );

        // В Browse 4 тика выбирают Spring (param_idx=1), клик включает Edit, а в Edit работает шаг 1 тик!
        assert_eq!(ui.on_encoder_turn(4), None);
        assert_eq!(ui.on_button_click(), None);
        assert_eq!(
            ui.screen,
            Screen::LiveTuning {
                axis: AxisId::Steering,
                param_idx: 1,
                editing: true,
            }
        );
        let before_k1 = ui.profiles.active().steering.haptic.spring.pos_k1;
        let act3 = ui.on_encoder_turn(2);
        assert!(matches!(act3, Some(UiAction::ApplyAxisConfig(_))));
        assert!((ui.profiles.active().steering.haptic.spring.pos_k1 - (before_k1 + 0.2)).abs() < 1e-4);

        // Длинный клик с вложенного экрана мгновенно возвращает на Dashboard
        assert_eq!(ui.on_button_long_press(), None);
        assert_eq!(ui.screen, Screen::Dashboard);

        // Длинный клик на самом Dashboard переключает режим вывода USB -> BLE -> RC -> HYB -> USB
        assert_eq!(
            ui.on_button_long_press(),
            Some(UiAction::ToggleOutputMode(OutputMode::BleHid))
        );
        assert_eq!(
            ui.on_button_long_press(),
            Some(UiAction::ToggleOutputMode(OutputMode::EspNow))
        );

        // Двойной клик -> E-Stop, следующий клик снимает E-Stop и включает моторы
        assert_eq!(ui.on_button_double_click(), Some(UiAction::EmergencyStop));
        assert!(ui.estop_active);
        assert_eq!(ui.on_button_click(), Some(UiAction::SetMotorsEnabled(true)));
        assert!(!ui.estop_active);
    }

    #[test]
    fn dial_as_aux_channel_adjusts_value() {
        let mut ui = DialUi::new();
        ui.dial_mode = DialDashMode::AuxDialChannel;
        assert_eq!(ui.on_encoder_turn(3), None);
        assert_eq!(ui.dial_aux_value, 3072);
        assert_eq!(ui.on_encoder_turn(-40), None);
        assert_eq!(ui.dial_aux_value, -32767);
    }

    #[test]
    fn gesture_recognizer_detects_tap_and_all_four_swipes() {
        let mut gr = GestureRecognizer::new();

        // Tap
        assert_eq!(gr.update(Some((120, 120))), None);
        assert_eq!(gr.update(Some((125, 118))), None);
        assert_eq!(gr.update(None), Some(TouchGesture::Tap { x: 120, y: 120 }));

        // SwipeLeft
        assert_eq!(gr.update(Some((180, 120))), None);
        assert_eq!(gr.update(Some((100, 125))), None);
        assert_eq!(gr.update(None), Some(TouchGesture::SwipeLeft));

        // SwipeRight
        assert_eq!(gr.update(Some((60, 120))), None);
        assert_eq!(gr.update(Some((150, 115))), None);
        assert_eq!(gr.update(None), Some(TouchGesture::SwipeRight));

        // SwipeUp
        assert_eq!(gr.update(Some((120, 180))), None);
        assert_eq!(gr.update(Some((118, 90))), None);
        assert_eq!(gr.update(None), Some(TouchGesture::SwipeUp));

        // SwipeDown
        assert_eq!(gr.update(Some((120, 60))), None);
        assert_eq!(gr.update(Some((125, 160))), None);
        assert_eq!(gr.update(None), Some(TouchGesture::SwipeDown));
    }

    #[test]
    fn dial_ui_touch_swipes_and_zone_taps() {
        let mut ui = DialUi::new();

        // SwipeLeft листает экраны: Dashboard -> Profiles -> Tune Steer -> Tune Throt
        assert_eq!(ui.on_touch(TouchGesture::SwipeLeft), None);
        assert_eq!(ui.screen, Screen::Profiles);
        assert_eq!(ui.on_touch(TouchGesture::SwipeLeft), None);
        assert!(matches!(
            ui.screen,
            Screen::LiveTuning {
                axis: AxisId::Steering,
                ..
            }
        ));

        // Тап по верхнему заголовку в LiveTuning переключает ось на Throttle
        assert_eq!(ui.on_touch(TouchGesture::Tap { x: 120, y: 50 }), None);
        assert!(matches!(
            ui.screen,
            Screen::LiveTuning {
                axis: AxisId::Throttle,
                ..
            }
        ));

        // SwipeDown с любого экрана возвращает на Dashboard
        assert_eq!(ui.on_touch(TouchGesture::SwipeDown), None);
        assert_eq!(ui.screen, Screen::Dashboard);

        // SwipeDown на Dashboard переключает режим вывода USB -> BLE
        assert_eq!(
            ui.on_touch(TouchGesture::SwipeDown),
            Some(UiAction::ToggleOutputMode(OutputMode::BleHid))
        );

        // Тап по верхней зоне Dashboard открывает Tune Steering
        assert_eq!(ui.on_touch(TouchGesture::Tap { x: 120, y: 40 }), None);
        assert!(matches!(
            ui.screen,
            Screen::LiveTuning {
                axis: AxisId::Steering,
                editing: false,
                ..
            }
        ));

        // Вход в редактирование параметра и проверка свайпа слева-направо (SwipeRight = Назад):
        // editing: true -> editing: false -> MainMenu { idx: 1 } -> Dashboard
        assert_eq!(ui.on_button_click(), None);
        assert!(matches!(
            ui.screen,
            Screen::LiveTuning {
                axis: AxisId::Steering,
                editing: true,
                ..
            }
        ));
        assert_eq!(ui.on_touch(TouchGesture::SwipeRight), None);
        assert!(matches!(
            ui.screen,
            Screen::LiveTuning {
                axis: AxisId::Steering,
                editing: false,
                ..
            }
        ));
        assert_eq!(ui.on_touch(TouchGesture::SwipeRight), None);
        assert_eq!(ui.screen, Screen::MainMenu { idx: 1 });
        assert_eq!(ui.on_touch(TouchGesture::SwipeRight), None);
        assert_eq!(ui.screen, Screen::Dashboard);

        // На корневом экране Dashboard свайп слева-направо оставляет на Dashboard
        assert_eq!(ui.on_touch(TouchGesture::SwipeRight), None);
        assert_eq!(ui.screen, Screen::Dashboard);

        // SwipeUp с Dashboard открывает MainMenu
        assert_eq!(ui.on_touch(TouchGesture::SwipeUp), None);
        assert_eq!(ui.screen, Screen::MainMenu { idx: 0 });
    }

    #[test]
    fn espnow_telemetry_maps_to_ffb_effects() {
        let rt = RadioTelemetryPacket {
            seq: 10,
            speed_cm_s: 500, // 5 м/с -> +40% к жёсткости пружины руля
            vehicle_vbat_mv: 7400,
            motor_current_ma: 4500,
            wheel_slip_pct: 60, // пробуксовка -> вибрация на курке
            steering_load: -500,
            impact_mg: 2400, // удар -> импульс на руле
        };
        let ffb = telemetry_to_ffb(&rt, 10);
        assert_eq!(ffb.steer_gain_pct, 140);
        assert_eq!(ffb.steer_const_mv, -750);
        assert!(ffb.rumble[AxisId::Throttle.index()].amplitude_mv > 0);
        assert!(ffb.impulse[AxisId::Steering.index()].force_mv > 0);
    }

    #[test]
    fn demo_generator_produces_valid_bounds() {
        let mut gen = DemoAxisGenerator::new();
        for _ in 0..800 {
            let t = gen.next_sample();
            assert!(t.steer_norm >= -32767);
            assert!(t.throttle_norm >= -32767);
        }
    }

    #[test]
    fn ble_hid_descriptor_and_mode_cycle() {
        assert_eq!(
            WHEEL_BLE_HID_REPORT_DESCRIPTOR.len(),
            WHEEL_HID_REPORT_DESCRIPTOR.len() + 2
        );
        assert_eq!(WHEEL_BLE_HID_REPORT_DESCRIPTOR[3], 0x05); // Gamepad
        assert_eq!(WHEEL_BLE_HID_REPORT_DESCRIPTOR[6], 0x85); // Report ID tag
        assert_eq!(WHEEL_BLE_HID_REPORT_DESCRIPTOR[7], WHEEL_BLE_HID_REPORT_ID);

        let pnp = ble_pnp_id(0x1209, 0xF0C2, 0x0100);
        assert_eq!(pnp, [0x02, 0x09, 0x12, 0xC2, 0xF0, 0x00, 0x01]);

        assert_eq!(OutputMode::UsbHid.next(), OutputMode::BleHid);
        assert_eq!(OutputMode::BleHid.next(), OutputMode::EspNow);
        assert_eq!(OutputMode::EspNow.next(), OutputMode::Hybrid);
        assert_eq!(OutputMode::Hybrid.next(), OutputMode::UsbHid);
        assert!(OutputMode::BleHid.uses_ble());
        assert!(!OutputMode::BleHid.uses_esp_now());
        assert!(!OutputMode::EspNow.uses_ble());
    }
}
