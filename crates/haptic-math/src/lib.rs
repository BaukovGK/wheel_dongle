#![cfg_attr(not(test), no_std)]

pub mod foc;
pub mod haptics;
pub mod sensor;
pub mod thermal;
pub mod trig;

pub use foc::{electrical_angle, svpwm_voltage_mode, wrap_angle_tau, FocCalibration, PhaseDuty};
pub use haptics::{map_axis_output, ActiveFfb, HapticEngine, HapticOutput};
pub use sensor::{AngleUnwrapper, VelocityEstimator, AS5600_COUNTS_PER_REV};
pub use thermal::ThermalModel;
pub use trig::{fast_sin_cos, fast_tanh};

#[cfg(test)]
mod tests {
    use core::f32::consts::TAU;
    use wheel_protocol::{AxisConfig, ImpulseEffect, RumbleEffect};

    use super::*;

    #[test]
    fn svpwm_zero_voltage_is_centered_and_vbus_invariant() {
        let d0 = svpwm_voltage_mode(0.0, 0.0, 1.23, 12.0);
        assert!((d0.a - 0.5).abs() < 1e-6);
        assert!((d0.b - 0.5).abs() < 1e-6);
        assert!((d0.c - 0.5).abs() < 1e-6);

        // При падении V_bus с 12 В до 10 В линейное напряжение (d_a - d_b) * V_bus должно сохраниться.
        let d_12 = svpwm_voltage_mode(0.0, 3.0, 0.7, 12.0);
        let d_10 = svpwm_voltage_mode(0.0, 3.0, 0.7, 10.0);
        let v_ab_12 = (d_12.a - d_12.b) * 12.0;
        let v_ab_10 = (d_10.a - d_10.b) * 10.0;
        assert!((v_ab_12 - v_ab_10).abs() < 1e-4);

        // Защита при просадке питания ниже порога
        assert_eq!(svpwm_voltage_mode(0.0, 3.0, 0.5, 3.3), PhaseDuty::NEUTRAL);
    }

    #[test]
    fn angle_unwrapper_tracks_multiturn_both_directions() {
        let mut u = AngleUnwrapper::new();
        u.update(4000);
        u.set_current_as_center();
        assert!(u.angle_rad().abs() < 1e-5);

        // Переход вперёд через границу 4095 -> 0 (+196 отсчётов)
        let a1 = u.update(100);
        assert!(a1 > 0.0 && (a1 - (196.0 / 4096.0) * TAU).abs() < 1e-4);

        // Возврат назад через границу 0 -> 4095
        let a2 = u.update(4000);
        assert!(a2.abs() < 1e-4);

        // Ещё на оборот назад (три шага по ~1/3 оборота)
        u.update(2600);
        u.update(1200);
        let a_minus_turn = u.update(4000);
        assert!((a_minus_turn + TAU).abs() < 1e-3);
    }

    #[test]
    fn velocity_estimator_tracks_constant_speed() {
        let mut vel = VelocityEstimator::new(60.0);
        let dt = 0.0005; // 2 кГц
        let target_w = 5.0; // 5 рад/с
        let mut angle = 0.0;
        for _ in 0..200 {
            angle += target_w * dt;
            vel.update(angle, dt);
        }
        assert!((vel.velocity() - target_w).abs() < 0.05);
    }

    #[test]
    fn endstop_pushes_back_and_damps_only_inward() {
        let cfg = AxisConfig::default_steering();
        let mut eng = HapticEngine::new(cfg);
        let over_rad = 95.0_f32.to_radians();

        // Движение внутрь упора (+omega): стена должна сильнее тормозить
        let hit_in = eng.update(over_rad, 3.0, 0.0005);
        // Отпускание из упора (-omega): стена возвращает назад, но не "прилипает"
        let mut eng2 = HapticEngine::new(cfg);
        let release_out = eng2.update(over_rad, -3.0, 0.0005);

        assert!(hit_in.u_q_unclamped_volts < 0.0);
        assert!(release_out.u_q_unclamped_volts < 0.0);
        assert!(
            hit_in.u_q_unclamped_volts.abs() > release_out.u_q_unclamped_volts.abs(),
            "inward velocity must increase endstop resistance"
        );
    }

    #[test]
    fn throttle_brake_is_stiffer_than_gas() {
        let mut eng = HapticEngine::new(AxisConfig::default_throttle());
        let deg15 = 15.0_f32.to_radians();
        let gas = eng.update(deg15, 0.0, 0.0005);
        let brake = eng.update(-deg15, 0.0, 0.0005);

        assert!(gas.u_q_volts < 0.0, "positive deflection must return toward 0");
        assert!(brake.u_q_volts > 0.0, "negative deflection must return toward 0");
        assert!(
            brake.u_q_volts.abs() > gas.u_q_volts.abs(),
            "brake zone should feel stiffer than throttle zone"
        );
    }

    #[test]
    fn thermal_model_derates_on_prolonged_stall_and_recovers() {
        let mut eng = HapticEngine::new(AxisConfig::default_steering());
        let dt = 0.01;
        // Удерживаем руль в жёстком упоре 25 секунд
        let mut last = eng.update(100.0_f32.to_radians(), 0.0, dt);
        for _ in 0..2500 {
            last = eng.update(100.0_f32.to_radians(), 0.0, dt);
        }
        assert!(last.thermal_derating, "sustained stall must trigger thermal derating");
        assert!(last.u_q_volts.abs() < eng.config.haptic.voltage_limit_v);

        // Отпускаем руль в центр на 90 секунд — должен остыть
        for _ in 0..9000 {
            last = eng.update(0.0, 0.0, dt);
        }
        assert!(!last.thermal_derating);
    }

    #[test]
    fn ffb_rumble_and_impulse_decay() {
        let mut ffb = ActiveFfb::new();
        ffb.apply_effects(
            500,
            100,
            RumbleEffect {
                freq_hz_x10: 500, // 50 Гц
                amplitude_mv: 400,
                duration_ms: 100,
            },
            ImpulseEffect {
                force_mv: 1000,
                decay_ms: 20,
            },
        );

        let u0 = ffb.step(0.001);
        assert!(u0 > 1.2, "initial force should include constant + impulse");

        for _ in 0..200 {
            ffb.step(0.001);
        }
        let u_after = ffb.step(0.001);
        assert!(
            (u_after - 0.5).abs() < 0.02,
            "after duration/decay only 0.5V constant force should remain, got {u_after}"
        );
    }

    #[test]
    fn axis_mapping_asymmetric_expo_and_deadzone() {
        let cfg = AxisConfig::default_throttle();
        // Внутри мёртвой зоны — ровно 0
        assert_eq!(map_axis_output(0.2_f32.to_radians(), &cfg), 0.0);
        // Полный газ (+45°) -> +1.0, полный тормоз (-22°) -> -1.0
        assert!((map_axis_output(45.0_f32.to_radians(), &cfg) - 1.0).abs() < 1e-5);
        assert!((map_axis_output(-22.0_f32.to_radians(), &cfg) + 1.0).abs() < 1e-5);
        // На половине хода при expo > 0 выход меньше 0.5
        let half = map_axis_output(22.5_f32.to_radians(), &cfg);
        assert!(half > 0.0 && half < 0.5);
    }

    #[test]
    fn fast_sin_cos_matches_libm_within_1e4() {
        for i in -2000..=2000 {
            let angle = (i as f32) * 0.0137;
            let (fs, fc) = fast_sin_cos(angle);
            let rs = libm::sinf(angle);
            let rc = libm::cosf(angle);
            assert!(
                (fs - rs).abs() < 1e-4,
                "sin mismatch at {angle}: fast={fs}, ref={rs}"
            );
            assert!(
                (fc - rc).abs() < 1e-4,
                "cos mismatch at {angle}: fast={fc}, ref={rc}"
            );
        }
    }

    #[test]
    fn fast_tanh_is_odd_monotonic_and_accurate() {
        assert_eq!(fast_tanh(0.0), 0.0);
        assert_eq!(fast_tanh(5.0), 1.0);
        assert_eq!(fast_tanh(-5.0), -1.0);
        let mut prev = -1.0f32;
        for i in -300..=300 {
            let x = (i as f32) * 0.01;
            let y = fast_tanh(x);
            assert!(y >= prev - 1e-6);
            assert!((y + fast_tanh(-x)).abs() < 1e-6);
            assert!((y - libm::tanhf(x)).abs() < 0.01);
            prev = y;
        }
    }
}
