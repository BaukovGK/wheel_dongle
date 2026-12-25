use core::f32::consts::PI;

use embassy_stm32::timer::GeneralInstance4Channel;
use haptic_math::{
    electrical_angle, AngleUnwrapper, FocCalibration, HapticEngine, ThermalModel, VelocityEstimator,
};
use wheel_protocol::{AxisConfig, CalibState, ImpulseEffect, RumbleEffect};

use crate::calib::{CalibStepResult, FocCalibrator};
use crate::config::motors::VELOCITY_CUTOFF_HZ;
use crate::motor_driver::BldcDriver3Pwm;
use crate::storage::PersistedAxisCalib;

/// Сводка состояния одной оси по итогам шага RT-цикла (2 кГц).
#[derive(Debug, Clone, Copy)]
pub struct AxisStepReport {
    pub raw_angle: u16,
    pub norm_i16: i16,
    pub angle_deg_x10: i16,
    pub u_q_mv: i16,
    pub thermal_pct: u8,
    pub thermal_derating: bool,
    pub driver_fault: bool,
    pub encoder_error: bool,
    pub calibrated: bool,
    pub calib_event: Option<CalibState>,
}

/// Самодостаточный конструктор одной тактильной оси (руль или курок):
/// объединяет драйвер MS8313, трекер угла AS5600, фильтр скорости, автокалибратор FOC и HapticEngine.
pub struct HapticAxis<'d, T: GeneralInstance4Channel> {
    driver: BldcDriver3Pwm<'d, T>,
    unwrapper: AngleUnwrapper,
    velocity: VelocityEstimator,
    calib: FocCalibration,
    calibrated: bool,
    calibrator: FocCalibrator,
    haptic: HapticEngine,
}

impl<'d, T: GeneralInstance4Channel> HapticAxis<'d, T> {
    pub fn new(
        driver: BldcDriver3Pwm<'d, T>,
        config: AxisConfig,
        thermal: ThermalModel,
        pole_pairs: u8,
        align_volts: f32,
    ) -> Self {
        Self {
            driver,
            unwrapper: AngleUnwrapper::new(),
            velocity: VelocityEstimator::new(VELOCITY_CUTOFF_HZ),
            calib: FocCalibration {
                pole_pairs,
                zero_elec_rad: 0.0,
                sensor_dir: 1,
            },
            calibrated: false,
            calibrator: FocCalibrator::new(align_volts, pole_pairs),
            haptic: HapticEngine::new_with_thermal(config, thermal),
        }
    }

    #[inline]
    pub fn is_calibrating(&self) -> bool {
        self.calibrator.is_active()
    }

    /// Восстанавливает сохранённую калибровку и механический ноль из W25Q64 Flash.
    pub fn apply_persisted_calib(&mut self, saved: PersistedAxisCalib) {
        self.calib = saved.to_foc_calib();
        self.calibrated = saved.calibrated;
        self.unwrapper.set_center_offset_rad(saved.center_offset_rad);
    }

    /// Экспортирует текущую калибровку и механический центр для сохранения во Flash.
    pub fn export_persisted_calib(&self) -> PersistedAxisCalib {
        PersistedAxisCalib {
            calibrated: self.calibrated,
            pole_pairs: self.calib.pole_pairs,
            zero_elec_rad: self.calib.zero_elec_rad,
            sensor_dir: self.calib.sensor_dir,
            center_offset_rad: self.unwrapper.center_offset_rad(),
        }
    }

    #[inline]
    pub fn is_calibrated(&self) -> bool {
        self.calibrated
    }

    #[inline]
    pub fn config(&self) -> AxisConfig {
        self.haptic.config
    }

    /// Первичная инициализация центра по стартовому отсчёту AS5600 (если во Flash ещё пусто).
    pub fn init_zero_from_raw(&mut self, raw_angle: u16) {
        self.unwrapper.update(raw_angle);
        if !self.calibrated {
            self.unwrapper.set_current_as_center();
        }
        self.velocity.reset();
    }

    /// Фиксирует текущее механическое положение как 0°.
    pub fn set_current_as_center(&mut self) {
        self.unwrapper.set_current_as_center();
        self.velocity.reset();
    }

    /// Обновляет гаптический профиль и выходные кривые оси «на лету».
    pub fn set_config(&mut self, cfg: AxisConfig) {
        self.haptic.config = cfg;
    }

    /// Применяет внешние FFB-эффекты (от телеметрии ESP-NOW или ПК).
    pub fn apply_ffb(
        &mut self,
        const_mv: i16,
        spring_gain_pct: u8,
        rumble: RumbleEffect,
        impulse: ImpulseEffect,
    ) {
        self.haptic
            .ffb
            .apply_effects(const_mv, spring_gain_pct, rumble, impulse);
    }

    /// Сбрасывает внешние FFB-эффекты (например, при Watchdog связи).
    pub fn clear_ffb(&mut self) {
        self.haptic.ffb.clear();
    }

    /// Запускает неблокирующую процедуру автокалибровки FOC.
    pub fn start_calibration(&mut self) -> CalibState {
        self.calibrator.start()
    }

    /// Немедленно отменяет калибровку, сбрасывает FFB и отключает драйвер.
    pub fn emergency_stop(&mut self) {
        self.calibrator.abort();
        self.haptic.ffb.clear();
        self.driver.disable();
    }

    /// Выполняет один детерминированный шаг оси: обновление угла/скорости, расчёт гаптики
    /// и подача SVPWM (либо шаг автокалибровки, либо безопасное выключение).
    pub fn step(
        &mut self,
        raw_angle_res: Result<u16, ()>,
        allow_drive: bool,
        v_bus_v: f32,
        dt_s: f32,
    ) -> AxisStepReport {
        let (theta, raw_angle, encoder_error) = match raw_angle_res {
            Ok(raw) => (self.unwrapper.update(raw), raw, false),
            Err(()) => (self.unwrapper.angle_rad(), 0, true),
        };
        let omega = self.velocity.update(theta, dt_s);
        let out = self.haptic.update(theta, omega, dt_s);
        let driver_fault = self.driver.is_faulted();

        let mut calib_event = None;
        if allow_drive && !driver_fault && !encoder_error {
            let (cal_step, ev) = self.calibrator.step(self.unwrapper.raw_mech_rad());
            calib_event = ev;
            match cal_step {
                CalibStepResult::DriveOpenLoop { u_d, elec_angle } => {
                    self.driver.drive_open_loop(u_d, elec_angle, v_bus_v);
                }
                CalibStepResult::Finished(c) => {
                    self.calib = c;
                    self.calibrated = true;
                    self.driver.disable();
                }
                CalibStepResult::Failed => {
                    self.driver.disable();
                }
                CalibStepResult::Inactive => {
                    let elec = electrical_angle(self.unwrapper.raw_mech_rad(), &self.calib);
                    self.driver.apply_torque(out.u_q_volts, elec, v_bus_v);
                }
            }
        } else {
            self.driver.disable();
        }

        AxisStepReport {
            raw_angle,
            norm_i16: out.norm_i16,
            angle_deg_x10: (theta * (1800.0 / PI)) as i16,
            u_q_mv: (out.u_q_volts * 1000.0) as i16,
            thermal_pct: out.thermal_pct,
            thermal_derating: out.thermal_derating,
            driver_fault,
            encoder_error,
            calibrated: self.calibrated,
            calib_event,
        }
    }
}
