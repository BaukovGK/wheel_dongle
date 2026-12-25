use core::f32::consts::TAU;

use haptic_math::{wrap_angle_tau, FocCalibration};
use wheel_protocol::CalibState;

use crate::config::motors::{
    CALIB_ALIGN_TICKS, CALIB_POLE_TOL_MAX, CALIB_POLE_TOL_MIN, CALIB_RETURN_TICKS,
    CALIB_STALL_MIN_RATIO, CALIB_SWEEP_TICKS,
};

/// Шаг машины состояний автокалибровки FOC (исполняется внутри 2 кГц цикла без блокировок).
#[derive(Debug, Clone, Copy)]
pub enum CalibStepResult {
    /// Калибровка не запущена — ось работает в обычном гаптическом режиме.
    Inactive,
    /// Калибровка активна: подать заданный вектор (u_d, u_q=0) под углом `elec_angle`.
    DriveOpenLoop { u_d: f32, elec_angle: f32 },
    /// Калибровка успешно завершена.
    Finished(FocCalibration),
    /// Ошибка калибровки (подробный код уже отправлен через `CalibState::Failed(code)`).
    Failed,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Idle,
    AlignStart,
    SweepForward,
    AlignReturn,
}

/// Неблокирующая машина состояний автокалибровки FOC для 12N14P (7 пар полюсов).
pub struct FocCalibrator {
    phase: Phase,
    align_volts: f32,
    expected_pole_pairs: u8,
    tick: u32,
    start_mech_rad: f32,
    detected_dir: i8,
}

impl FocCalibrator {
    pub const fn new(align_volts: f32, expected_pole_pairs: u8) -> Self {
        Self {
            phase: Phase::Idle,
            align_volts,
            expected_pole_pairs,
            tick: 0,
            start_mech_rad: 0.0,
            detected_dir: 1,
        }
    }

    pub fn start(&mut self) -> CalibState {
        self.phase = Phase::AlignStart;
        self.tick = 0;
        self.detected_dir = 1;
        CalibState::Aligning
    }

    pub fn abort(&mut self) {
        self.phase = Phase::Idle;
        self.tick = 0;
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.phase != Phase::Idle
    }

    /// Выполняет один шаг калибровки по абсолютному углу датчика `raw_mech_rad`.
    pub fn step(&mut self, raw_mech_rad: f32) -> (CalibStepResult, Option<CalibState>) {
        match self.phase {
            Phase::Idle => (CalibStepResult::Inactive, None),

            Phase::AlignStart => {
                self.tick += 1;
                if self.tick >= CALIB_ALIGN_TICKS {
                    self.start_mech_rad = raw_mech_rad;
                    self.phase = Phase::SweepForward;
                    self.tick = 0;
                    return (
                        CalibStepResult::DriveOpenLoop {
                            u_d: self.align_volts,
                            elec_angle: 0.0,
                        },
                        Some(CalibState::Sweeping),
                    );
                }
                (
                    CalibStepResult::DriveOpenLoop {
                        u_d: self.align_volts,
                        elec_angle: 0.0,
                    },
                    None,
                )
            }

            Phase::SweepForward => {
                self.tick += 1;
                let progress = (self.tick as f32) / (CALIB_SWEEP_TICKS as f32);
                let elec = progress * TAU;

                if self.tick >= CALIB_SWEEP_TICKS {
                    let delta = raw_mech_rad - self.start_mech_rad;
                    let abs_delta = delta.abs();
                    let expected_delta = TAU / (self.expected_pole_pairs as f32);

                    if abs_delta < expected_delta * CALIB_STALL_MIN_RATIO {
                        self.phase = Phase::Idle;
                        return (CalibStepResult::Failed, Some(CalibState::Failed(1)));
                    }
                    if abs_delta < expected_delta * CALIB_POLE_TOL_MIN
                        || abs_delta > expected_delta * CALIB_POLE_TOL_MAX
                    {
                        self.phase = Phase::Idle;
                        return (CalibStepResult::Failed, Some(CalibState::Failed(2)));
                    }

                    self.detected_dir = if delta >= 0.0 { 1 } else { -1 };
                    self.phase = Phase::AlignReturn;
                    self.tick = 0;
                }

                (
                    CalibStepResult::DriveOpenLoop {
                        u_d: self.align_volts,
                        elec_angle: elec,
                    },
                    None,
                )
            }

            Phase::AlignReturn => {
                self.tick += 1;
                if self.tick >= CALIB_RETURN_TICKS {
                    let zero_elec = wrap_angle_tau(
                        (self.detected_dir as f32)
                            * (self.expected_pole_pairs as f32)
                            * raw_mech_rad,
                    );
                    let calib = FocCalibration {
                        pole_pairs: self.expected_pole_pairs,
                        zero_elec_rad: zero_elec,
                        sensor_dir: self.detected_dir,
                    };
                    self.phase = Phase::Idle;
                    return (
                        CalibStepResult::Finished(calib),
                        Some(CalibState::Done {
                            pole_pairs: calib.pole_pairs,
                            zero_elec_rad: calib.zero_elec_rad,
                            sensor_dir: calib.sensor_dir,
                        }),
                    );
                }
                (
                    CalibStepResult::DriveOpenLoop {
                        u_d: self.align_volts,
                        elec_angle: 0.0,
                    },
                    None,
                )
            }
        }
    }
}
