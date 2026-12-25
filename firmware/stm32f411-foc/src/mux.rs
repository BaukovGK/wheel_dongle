use core::sync::atomic::{AtomicI16, AtomicU16, Ordering};

use embassy_stm32::adc::Adc;
use embassy_stm32::gpio::{Level, Output};
use embassy_stm32::peripherals::{ADC1, PA1};
use embassy_time::Timer;

use crate::config::mux::{
    ANALOG_EMA_ALPHA, DEBOUNCE_SAMPLES, SETTLE_US, SW2_HIGH_ADC, SW2_LOW_ADC, SW3_HIGH_ADC,
    SW3_LOW_ADC, SW3_MID_MAX_ADC, SW3_MID_MIN_ADC,
};

/// Тип органа управления, подключённого к одному из 16 входов `C0..C15` CD74HC4067.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MuxChannelKind {
    /// Канал не используется (пропускается при сканировании для экономии времени).
    Unused,
    /// Двухпозиционный тумблер или кнопка (0 В / 3.3 В).
    /// Пишет бит в `buttons_mask` и опционально ±32767 в один из 8 `aux`-каналов.
    Switch2Pos {
        button_bit: u8,
        aux_slot: Option<u8>,
        invert: bool,
    },
    /// Трёхпозиционный тумблер ON-OFF-ON на ОДНОМ канале CD74HC4067:
    /// COM -> Cx с делителем 10 кОм к 3.3 В и 10 кОм к GND; края -> GND и 3.3 В.
    /// Декодируется в `-32767` (Low) / `0` (Mid) / `+32767` (High) с гистерезисом и антидребезгом.
    Switch3Pos { aux_slot: u8, invert: bool },
    /// Потенциометр / крутилка триммера (0..3.3 В -> плавно -32767..+32767 с ФНЧ).
    AnalogPot { aux_slot: u8, invert: bool },
}

/// Lock-free снимок всех доп. органов управления для RT-контура FOC и USB-C отладки.
pub struct AuxBridge;

static BUTTONS_MASK: AtomicU16 = AtomicU16::new(0);
static AUX_CHANNELS: [AtomicI16; 8] = [
    AtomicI16::new(0),
    AtomicI16::new(0),
    AtomicI16::new(0),
    AtomicI16::new(0),
    AtomicI16::new(0),
    AtomicI16::new(0),
    AtomicI16::new(0),
    AtomicI16::new(0),
];
static RAW_MUX_ADC: [AtomicU16; 16] = [
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
    AtomicU16::new(0),
];

impl AuxBridge {
    #[inline]
    pub fn buttons_mask() -> u16 {
        BUTTONS_MASK.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn aux_channels() -> [i16; 8] {
        [
            AUX_CHANNELS[0].load(Ordering::Relaxed),
            AUX_CHANNELS[1].load(Ordering::Relaxed),
            AUX_CHANNELS[2].load(Ordering::Relaxed),
            AUX_CHANNELS[3].load(Ordering::Relaxed),
            AUX_CHANNELS[4].load(Ordering::Relaxed),
            AUX_CHANNELS[5].load(Ordering::Relaxed),
            AUX_CHANNELS[6].load(Ordering::Relaxed),
            AUX_CHANNELS[7].load(Ordering::Relaxed),
        ]
    }

    #[cfg(feature = "debug-usb")]
    pub fn raw_adc_snapshot() -> [u16; 16] {
        let mut out = [0u16; 16];
        for (i, slot) in RAW_MUX_ADC.iter().enumerate() {
            out[i] = slot.load(Ordering::Relaxed);
        }
        out
    }
}

/// Внутреннее состояние антидребезга и фильтрации одного канала мультиплексора.
#[derive(Clone, Copy)]
struct ChannelFilter {
    /// Устойчивое дискретное состояние (-1 = Low, 0 = Mid, +1 = High).
    stable_state: i8,
    /// Кандидат нового состояния для антидребезга.
    candidate_state: i8,
    /// Счётчик подряд идущих подтверждений кандидата.
    debounce_cnt: u8,
    /// Сглаженное значение АЦП (для AnalogPot).
    ema_adc: f32,
    initialized: bool,
}

impl ChannelFilter {
    const fn new() -> Self {
        Self {
            stable_state: 0,
            candidate_state: 0,
            debounce_cnt: 0,
            ema_adc: 2048.0,
            initialized: false,
        }
    }

    fn update_2pos(&mut self, raw: u16) -> i8 {
        let target = if raw < SW2_LOW_ADC {
            -1
        } else if raw > SW2_HIGH_ADC {
            1
        } else if self.initialized {
            self.stable_state
        } else if raw < 2048 {
            -1
        } else {
            1
        };
        self.apply_debounce(target)
    }

    fn update_3pos(&mut self, raw: u16) -> i8 {
        let target = if raw < SW3_LOW_ADC {
            -1
        } else if raw > SW3_HIGH_ADC {
            1
        } else if (SW3_MID_MIN_ADC..=SW3_MID_MAX_ADC).contains(&raw) {
            0
        } else if self.initialized {
            self.stable_state
        } else if raw < SW3_MID_MIN_ADC {
            -1
        } else {
            1
        };
        self.apply_debounce(target)
    }

    fn update_analog(&mut self, raw: u16) -> i16 {
        let r = raw as f32;
        if !self.initialized {
            self.ema_adc = r;
            self.initialized = true;
        } else {
            self.ema_adc += ANALOG_EMA_ALPHA * (r - self.ema_adc);
        }
        let norm = ((self.ema_adc - 2047.5) / 2047.5).clamp(-1.0, 1.0);
        (norm * 32767.0) as i16
    }

    fn apply_debounce(&mut self, target: i8) -> i8 {
        if !self.initialized {
            self.stable_state = target;
            self.candidate_state = target;
            self.debounce_cnt = 0;
            self.initialized = true;
            return self.stable_state;
        }
        if target == self.stable_state {
            self.candidate_state = target;
            self.debounce_cnt = 0;
        } else if target == self.candidate_state {
            self.debounce_cnt = self.debounce_cnt.saturating_add(1);
            if self.debounce_cnt >= DEBOUNCE_SAMPLES {
                self.stable_state = target;
                self.debounce_cnt = 0;
            }
        } else {
            self.candidate_state = target;
            self.debounce_cnt = 1;
        }
        self.stable_state
    }
}

/// Аппаратный сканер 16-канального мультиплексора CD74HC4067 (`S0..S3` + `PA1` ADC1_IN1).
pub struct Cd74hc4067<'d> {
    s0: Output<'d>,
    s1: Output<'d>,
    s2: Output<'d>,
    s3: Output<'d>,
    sig_pin: PA1,
    layout: [MuxChannelKind; 16],
    filters: [ChannelFilter; 16],
}

impl<'d> Cd74hc4067<'d> {
    pub fn new(
        s0: Output<'d>,
        s1: Output<'d>,
        s2: Output<'d>,
        s3: Output<'d>,
        sig_pin: PA1,
        layout: [MuxChannelKind; 16],
    ) -> Self {
        Self {
            s0,
            s1,
            s2,
            s3,
            sig_pin,
            layout,
            filters: [ChannelFilter::new(); 16],
        }
    }

    /// Выполняет один полный проход по всем активным каналам CD74HC4067 и обновляет `AuxBridge`.
    /// Работает в низкоприоритетном thread-mode (0 мкс влияния на RT-контур FOC).
    pub async fn scan_once(&mut self, adc: &mut Adc<'_, ADC1>) {
        let mut buttons: u16 = 0;
        let mut aux_vals = [0i16; 8];

        for ch in 0..16usize {
            let kind = self.layout[ch];
            // В режиме отладки можно опрашивать даже Unused, если нужно увидеть сигнал на любом входе,
            // но для экономии времени пропускаем пустые каналы (задаётся через DEFAULT_MUX_LAYOUT).
            if matches!(kind, MuxChannelKind::Unused) {
                continue;
            }

            self.select_channel(ch as u8);
            Timer::after_micros(SETTLE_US).await;

            // Двойное чтение: первое заряжает входную ёмкость АЦП после переключения канала
            let _ = adc.blocking_read(&mut self.sig_pin);
            let raw = adc.blocking_read(&mut self.sig_pin);
            RAW_MUX_ADC[ch].store(raw, Ordering::Relaxed);

            match kind {
                MuxChannelKind::Unused => {}
                MuxChannelKind::Switch2Pos {
                    button_bit,
                    aux_slot,
                    invert,
                } => {
                    let mut st = self.filters[ch].update_2pos(raw);
                    if invert {
                        st = -st;
                    }
                    if st > 0 && button_bit < 16 {
                        buttons |= 1u16 << button_bit;
                    }
                    if let Some(slot) = aux_slot {
                        if (slot as usize) < 8 {
                            aux_vals[slot as usize] = if st > 0 { 32767 } else { -32767 };
                        }
                    }
                }
                MuxChannelKind::Switch3Pos { aux_slot, invert } => {
                    let mut st = self.filters[ch].update_3pos(raw);
                    if invert {
                        st = -st;
                    }
                    if (aux_slot as usize) < 8 {
                        aux_vals[aux_slot as usize] = match st {
                            ..=-1 => -32767,
                            0 => 0,
                            1.. => 32767,
                        };
                    }
                }
                MuxChannelKind::AnalogPot { aux_slot, invert } => {
                    let mut val = self.filters[ch].update_analog(raw);
                    if invert {
                        val = val.saturating_neg();
                    }
                    if (aux_slot as usize) < 8 {
                        aux_vals[aux_slot as usize] = val;
                    }
                }
            }
        }

        BUTTONS_MASK.store(buttons, Ordering::Relaxed);
        for (i, &v) in aux_vals.iter().enumerate() {
            AUX_CHANNELS[i].store(v, Ordering::Relaxed);
        }
    }

    #[inline]
    fn select_channel(&mut self, ch: u8) {
        self.s0.set_level(bit_level(ch, 0));
        self.s1.set_level(bit_level(ch, 1));
        self.s2.set_level(bit_level(ch, 2));
        self.s3.set_level(bit_level(ch, 3));
    }
}

#[inline]
fn bit_level(val: u8, bit: u8) -> Level {
    if (val & (1 << bit)) != 0 {
        Level::High
    } else {
        Level::Low
    }
}
