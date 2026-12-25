use wheel_protocol::{StatusFlags, TelemetryFast};

/// Генератор тестовых осей и тумблеров для автономной проверки USB-C HID и экрана M5Dial
/// без подключённого STM32F411 (активируется фичей `demo-sim`).
#[derive(Debug, Clone, Copy, Default)]
pub struct DemoAxisGenerator {
    phase: u32,
    seq: u16,
}

impl DemoAxisGenerator {
    pub const fn new() -> Self {
        Self { phase: 0, seq: 0 }
    }

    /// Делает один шаг генерации (вызывается на 50–250 Гц).
    pub fn next_sample(&mut self) -> TelemetryFast {
        self.phase = self.phase.wrapping_add(1);
        self.seq = self.seq.wrapping_add(1);

        // Треугольная волна для руля (-32767..+32767) с периодом 400 тиков
        let s_p = (self.phase % 400) as i32;
        let steer = if s_p < 200 {
            -32767 + (s_p * 65534) / 200
        } else {
            32767 - ((s_p - 200) * 65534) / 200
        } as i16;

        // Медленная треугольная волна для газа/тормоза с периодом 600 тиков
        let t_p = (self.phase % 600) as i32;
        let throttle = if t_p < 300 {
            -32767 + (t_p * 65534) / 300
        } else {
            32767 - ((t_p - 300) * 65534) / 300
        } as i16;

        // Симуляция 3-позиционного тумблера на aux[0]
        let sw3: i16 = match (self.phase / 150) % 3 {
            0 => -32767,
            1 => 0,
            _ => 32767,
        };

        TelemetryFast {
            seq: self.seq,
            steer_norm: steer,
            throttle_norm: throttle,
            steer_deg_x10: ((steer as i32 * 900) / 32767) as i16,
            throttle_deg_x10: ((throttle as i32 * 450) / 32767) as i16,
            buttons_mask: if ((self.phase / 100) & 1) == 0 { 0x0001 } else { 0x0002 },
            aux: [sw3, -sw3, 0, steer / 2, 0, 0, 0, 0],
            v_bus_mv: 11_950,
            thermal_pct: [18, 24],
            status: StatusFlags(
                StatusFlags::MOTORS_ENABLED
                    | StatusFlags::STEER_CALIBRATED
                    | StatusFlags::THROTTLE_CALIBRATED,
            ),
        }
    }
}
