use wheel_protocol::config::{
    MIN_VOLT_LIMIT, STEER_MAX_VOLT_LIMIT, THROTTLE_MAX_VOLT_LIMIT, TUNING_DAMP_MAX,
    TUNING_EXPO_MAX, TUNING_EXPO_MIN, TUNING_FRICTION_MAX, TUNING_RANGE_MAX_DEG,
    TUNING_RANGE_MIN_DEG, TUNING_SPRING_MAX, TUNING_WALL_MAX, TUNING_WALL_MIN,
};
use wheel_protocol::{AxisConfig, AxisId};

/// Параметр гаптики/кривой, настраиваемый «на лету» кольцом энкодера M5Dial.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TuningParam {
    RangeDeg,
    SpringStiffness,
    WallStiffness,
    ViscousDamping,
    CoulombFriction,
    Expo,
    VoltageLimit,
}

impl TuningParam {
    pub const ALL: [Self; 7] = [
        Self::RangeDeg,
        Self::SpringStiffness,
        Self::WallStiffness,
        Self::ViscousDamping,
        Self::CoulombFriction,
        Self::Expo,
        Self::VoltageLimit,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            Self::RangeDeg => "RANGE DEG",
            Self::SpringStiffness => "SPRING",
            Self::WallStiffness => "ENDSTOP",
            Self::ViscousDamping => "DAMPING",
            Self::CoulombFriction => "FRICTION",
            Self::Expo => "EXPO",
            Self::VoltageLimit => "MAX VOLT",
        }
    }

    /// Возвращает текущее значение параметра и нормированную долю `0.0..=1.0` для круговой дуги UI.
    pub fn read_value(self, cfg: &AxisConfig) -> (f32, f32) {
        match self {
            Self::RangeDeg => {
                let v = cfg.haptic.endstop.max_deg;
                (
                    v,
                    ((v - TUNING_RANGE_MIN_DEG) / (TUNING_RANGE_MAX_DEG - TUNING_RANGE_MIN_DEG))
                        .clamp(0.0, 1.0),
                )
            }
            Self::SpringStiffness => {
                let v = cfg.haptic.spring.pos_k1;
                (v, (v / TUNING_SPRING_MAX).clamp(0.0, 1.0))
            }
            Self::WallStiffness => {
                let v = cfg.haptic.endstop.wall_stiffness;
                (
                    v,
                    ((v - TUNING_WALL_MIN) / (TUNING_WALL_MAX - TUNING_WALL_MIN)).clamp(0.0, 1.0),
                )
            }
            Self::ViscousDamping => {
                let v = cfg.haptic.friction.viscous_damping;
                (v, (v / TUNING_DAMP_MAX).clamp(0.0, 1.0))
            }
            Self::CoulombFriction => {
                let v = cfg.haptic.friction.coulomb_friction;
                (v, (v / TUNING_FRICTION_MAX).clamp(0.0, 1.0))
            }
            Self::Expo => {
                let v = cfg.mapping.expo;
                (
                    v,
                    ((v - TUNING_EXPO_MIN) / (TUNING_EXPO_MAX - TUNING_EXPO_MIN)).clamp(0.0, 1.0),
                )
            }
            Self::VoltageLimit => {
                let v = cfg.haptic.voltage_limit_v;
                // Раздельные ветки избегают генерации 2-элементной float-таблицы в пуле констант
                // (обход известного бага codegen в Xtensa LLVM при opt-level = "s").
                match cfg.axis {
                    AxisId::Steering => (
                        v,
                        ((v - MIN_VOLT_LIMIT) / (STEER_MAX_VOLT_LIMIT - MIN_VOLT_LIMIT))
                            .clamp(0.0, 1.0),
                    ),
                    AxisId::Throttle => (
                        v,
                        ((v - MIN_VOLT_LIMIT) / (THROTTLE_MAX_VOLT_LIMIT - MIN_VOLT_LIMIT))
                            .clamp(0.0, 1.0),
                    ),
                }
            }
        }
    }
}

/// Именованный профиль аппаратуры (пара конфигураций для руля 2805 и курка 2204).
#[derive(Debug, Clone, Copy)]
pub struct DeviceProfile {
    pub name: &'static str,
    pub steering: AxisConfig,
    pub throttle: AxisConfig,
}

/// Банк профилей (собран наглядно через fluent-билдер `AxisConfig::builder`).
pub struct ProfileBank {
    pub profiles: [DeviceProfile; 4],
    pub active_idx: usize,
}

impl ProfileBank {
    pub fn new() -> Self {
        let drift_steer = AxisConfig::builder(AxisId::Steering)
            .range_symmetric_deg(120.0)
            .endstop(18.0, 0.45)
            .spring_symmetric(0.75, 0.15, 1.0)
            .friction(0.03, 0.08)
            .voltage_limit(6.0)
            .expo(0.15)
            .build();

        let crawler_steer = AxisConfig::builder(AxisId::Steering)
            .range_symmetric_deg(135.0)
            .endstop(22.0, 0.60)
            .spring_symmetric(0.9, 0.25, 0.5)
            .friction(0.14, 0.28)
            .voltage_limit(6.0)
            .expo(0.45)
            .build();

        let crawler_throttle = AxisConfig::builder(AxisId::Throttle)
            .range_deg(-30.0, 40.0)
            .endstop(22.0, 0.55)
            .spring_asymmetric(1.6, 0.3, 1.6, 0.3, 1.5)
            .friction(0.08, 0.14)
            .voltage_limit(3.8)
            .expo(0.45)
            .build();

        Self {
            profiles: [
                DeviceProfile {
                    name: "RC Pistol 180",
                    steering: AxisConfig::default_steering(),
                    throttle: AxisConfig::default_throttle(),
                },
                DeviceProfile {
                    name: "PC Sim 540",
                    steering: AxisConfig::sim_steering_540(),
                    throttle: AxisConfig::default_throttle(),
                },
                DeviceProfile {
                    name: "RC Drift 240",
                    steering: drift_steer,
                    throttle: AxisConfig::default_throttle(),
                },
                DeviceProfile {
                    name: "Crawler Heavy",
                    steering: crawler_steer,
                    throttle: crawler_throttle,
                },
            ],
            active_idx: 0,
        }
    }

    pub fn active(&self) -> &DeviceProfile {
        &self.profiles[self.active_idx]
    }

    pub fn active_mut(&mut self) -> &mut DeviceProfile {
        &mut self.profiles[self.active_idx]
    }

    pub fn axis_config(&self, axis: AxisId) -> &AxisConfig {
        match axis {
            AxisId::Steering => &self.active().steering,
            AxisId::Throttle => &self.active().throttle,
        }
    }

    pub fn step_profile(&mut self, delta: i32) -> &DeviceProfile {
        let len = self.profiles.len() as i32;
        self.active_idx = (self.active_idx as i32 + delta).rem_euclid(len) as usize;
        self.active()
    }

    /// Корректирует выбранный параметр оси на `steps` щелчков энкодера M5Dial
    /// и возвращает обновлённую конфигурацию для немедленной отправки на STM32.
    pub fn adjust_param(&mut self, axis: AxisId, param: TuningParam, steps: i32) -> AxisConfig {
        let s = steps as f32;
        let cfg = match axis {
            AxisId::Steering => &mut self.active_mut().steering,
            AxisId::Throttle => &mut self.active_mut().throttle,
        };

        match param {
            TuningParam::RangeDeg => {
                let new_max = (cfg.haptic.endstop.max_deg + s * 5.0)
                    .clamp(TUNING_RANGE_MIN_DEG, TUNING_RANGE_MAX_DEG);
                cfg.haptic.endstop.max_deg = new_max;
                if axis == AxisId::Steering {
                    cfg.haptic.endstop.min_deg = -new_max;
                }
            }
            TuningParam::SpringStiffness => {
                cfg.haptic.spring.pos_k1 =
                    (cfg.haptic.spring.pos_k1 + s * 0.1).clamp(0.0, TUNING_SPRING_MAX);
                if axis == AxisId::Steering {
                    cfg.haptic.spring.neg_k1 = cfg.haptic.spring.pos_k1;
                }
            }
            TuningParam::WallStiffness => {
                cfg.haptic.endstop.wall_stiffness = (cfg.haptic.endstop.wall_stiffness + s * 1.0)
                    .clamp(TUNING_WALL_MIN, TUNING_WALL_MAX);
            }
            TuningParam::ViscousDamping => {
                cfg.haptic.friction.viscous_damping =
                    (cfg.haptic.friction.viscous_damping + s * 0.01).clamp(0.0, TUNING_DAMP_MAX);
            }
            TuningParam::CoulombFriction => {
                cfg.haptic.friction.coulomb_friction = (cfg.haptic.friction.coulomb_friction
                    + s * 0.02)
                    .clamp(0.0, TUNING_FRICTION_MAX);
            }
            TuningParam::Expo => {
                cfg.mapping.expo =
                    (cfg.mapping.expo + s * 0.05).clamp(TUNING_EXPO_MIN, TUNING_EXPO_MAX);
            }
            TuningParam::VoltageLimit => {
                let max_v = if axis == AxisId::Steering {
                    STEER_MAX_VOLT_LIMIT
                } else {
                    THROTTLE_MAX_VOLT_LIMIT
                };
                cfg.haptic.voltage_limit_v =
                    (cfg.haptic.voltage_limit_v + s * 0.2).clamp(MIN_VOLT_LIMIT, max_v);
            }
        }

        *cfg
    }
}

impl Default for ProfileBank {
    fn default() -> Self {
        Self::new()
    }
}
