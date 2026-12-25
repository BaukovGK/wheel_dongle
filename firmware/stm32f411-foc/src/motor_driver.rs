use embassy_stm32::gpio::{Input, Output};
use embassy_stm32::timer::simple_pwm::SimplePwm;
use embassy_stm32::timer::GeneralInstance4Channel;
use haptic_math::{svpwm_voltage_mode, PhaseDuty};

/// Аппаратный блок 3-фазного BLDC-драйвера Mini FOC (MS8313).
///
/// Скрывает работу с каналами таймера STM32, пинами `EN`/`nFT` и расчётом SVPWM
/// за понятным интерфейсом управления моментом и безопасным отключением фаз.
pub struct BldcDriver3Pwm<'d, T: GeneralInstance4Channel> {
    pwm: SimplePwm<'d, T>,
    en: Output<'d>,
    nft: Input<'d>,
    max_duty: u16,
}

impl<'d, T: GeneralInstance4Channel> BldcDriver3Pwm<'d, T> {
    pub fn new(pwm: SimplePwm<'d, T>, mut en: Output<'d>, nft: Input<'d>) -> Self {
        en.set_low();
        let max_duty = pwm.max_duty_cycle();
        let mut drv = Self {
            pwm,
            en,
            nft,
            max_duty,
        };
        drv.write_duty(PhaseDuty::NEUTRAL);
        drv.pwm.ch1().enable();
        drv.pwm.ch2().enable();
        drv.pwm.ch3().enable();
        drv
    }

    /// Возвращает `true`, если драйвер MS8313 выставил аппаратную аварию `nFT` (перегрев/КЗ).
    #[inline]
    pub fn is_faulted(&self) -> bool {
        self.nft.is_low()
    }

    /// Безопасно отключает силовые ключи драйвера и переводит ШИМ в нейтраль (50%).
    #[inline]
    pub fn disable(&mut self) {
        self.en.set_low();
        self.write_duty(PhaseDuty::NEUTRAL);
    }

    /// Прикладывает квадратурное напряжение `u_q` (крутящий момент) под углом `elec_angle`.
    #[inline]
    pub fn apply_torque(&mut self, u_q_volts: f32, elec_angle: f32, v_bus_v: f32) {
        self.en.set_high();
        let duty = svpwm_voltage_mode(0.0, u_q_volts, elec_angle, v_bus_v);
        self.write_duty(duty);
    }

    /// Подаёт открытый вектор удержания `u_d` (используется для автокалибровки FOC).
    #[inline]
    pub fn drive_open_loop(&mut self, u_d_volts: f32, elec_angle: f32, v_bus_v: f32) {
        self.en.set_high();
        let duty = svpwm_voltage_mode(u_d_volts, 0.0, elec_angle, v_bus_v);
        self.write_duty(duty);
    }

    #[inline]
    fn write_duty(&mut self, duty: PhaseDuty) {
        let (a, b, c) = duty.to_ccr(self.max_duty);
        self.pwm.ch1().set_duty_cycle(a);
        self.pwm.ch2().set_duty_cycle(b);
        self.pwm.ch3().set_duty_cycle(c);
    }
}
