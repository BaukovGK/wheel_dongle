use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Ticker};
use esp_hal::i2c::master::I2c;
use esp_hal::Blocking;
use log::{info, warn};
use wheel_protocol::{BatteryPack, BatteryTelemetry};

#[cfg(feature = "board-m5dial")]
use crate::buzzer::{BeepKind, BuzzerBridge};
use crate::config::battery::{
    CRITICAL_BATTERY_STREAK, INA219_ADDR, INA219_SHUNT_MOHM, POLL_HZ,
};
use crate::stm_link::StmLink;

static BATTERY_SIGNAL: Signal<CriticalSectionRawMutex, BatteryTelemetry> = Signal::new();

pub struct BatteryBridge;

impl BatteryBridge {
    #[inline]
    pub fn try_take() -> Option<BatteryTelemetry> {
        BATTERY_SIGNAL.try_take()
    }
}

const REG_CONFIG: u8 = 0x00;
const REG_SHUNT_VOLTAGE: u8 = 0x01;
const REG_BUS_VOLTAGE: u8 = 0x02;

/// Конфигурация INA219:
/// - BRNG = 0 (диапазон шины 16 В — оптимально для 1S/2S/3S Li-Ion)
/// - PG = 11 (/8, ±320 мВ на шунте -> до ±3.2 А на стандартном шунте 0.1 Ом)
/// - BADC = 0011 (12-бит, 532 мкс), SADC = 0011 (12-бит, 532 мкс)
/// - MODE = 111 (непрерывное измерение шины и шунта)
const CONFIG_16V_320MV_12BIT: u16 = 0x199F;

/// Драйвер датчика напряжения/тока батареи `INA219` (M5Dial Port A: `GPIO 13` SDA / `GPIO 15` SCL).
///
/// Устанавливается на выходе аккумулятора (1S или 2S Li-Ion) **до** разветвления на Boost (8–12 В)
/// и Buck (5 В). Питание логики самого модуля INA219 (`VCC`) подаётся строго от **3.3 В**!
pub struct Ina219Monitor<I2C> {
    i2c: I2C,
    addr: u8,
    /// Сопротивление измерительного шунта в мОм (на стандартных синих модулях R100 = 100 мОм).
    shunt_mohm: u16,
    pack: BatteryPack,
    initialized: bool,
}

impl<I2C, E> Ina219Monitor<I2C>
where
    I2C: embedded_hal::i2c::I2c<Error = E>,
{
    pub fn new(i2c: I2C, addr: u8, shunt_mohm: u16, pack: BatteryPack) -> Self {
        Self {
            i2c,
            addr,
            shunt_mohm: shunt_mohm.max(1),
            pack,
            initialized: false,
        }
    }

    /// Первичная настройка регистра `CONFIG (0x00)` датчика INA219.
    pub fn init(&mut self) -> Result<(), E> {
        let cfg = CONFIG_16V_320MV_12BIT.to_be_bytes();
        self.i2c.write(self.addr, &[REG_CONFIG, cfg[0], cfg[1]])?;
        self.initialized = true;
        Ok(())
    }

    #[allow(dead_code)]
    pub fn set_pack(&mut self, pack: BatteryPack) {
        self.pack = pack;
    }

    /// Считывает напряжение (мВ), ток (мА), мощность (мВт) и вычисляет остаток заряда (%).
    pub fn sample(&mut self) -> BatteryTelemetry {
        if !self.initialized && self.init().is_err() {
            return BatteryTelemetry::default();
        }

        let Ok(bus_raw) = self.read_reg(REG_BUS_VOLTAGE) else {
            return BatteryTelemetry::default();
        };
        let Ok(shunt_raw_u16) = self.read_reg(REG_SHUNT_VOLTAGE) else {
            return BatteryTelemetry::default();
        };

        // Bus Voltage: биты [15:3], шаг 4 мВ/LSB
        let voltage_mv = (bus_raw >> 3).saturating_mul(4);

        // Shunt Voltage: signed 16-bit, шаг 10 мкВ/LSB -> I(мА) = (raw * 10 мкВ) / R(мОм)
        let shunt_raw = shunt_raw_u16 as i16;
        let current_ma = ((shunt_raw as i32 * 10) / (self.shunt_mohm as i32))
            .clamp(i16::MIN as i32, i16::MAX as i32) as i16;

        let power_mw =
            ((voltage_mv as u32 * current_ma.unsigned_abs() as u32) / 1000).min(u16::MAX as u32)
                as u16;
        let soc_pct = self.pack.estimate_soc_pct(voltage_mv);

        BatteryTelemetry {
            voltage_mv,
            current_ma,
            power_mw,
            soc_pct,
            sensor_ok: true,
        }
    }

    #[allow(dead_code)]
    pub fn is_low_battery(&self, t: &BatteryTelemetry) -> bool {
        t.sensor_ok && t.voltage_mv <= self.pack.low_warn_mv()
    }

    pub fn is_critical_battery(&self, t: &BatteryTelemetry) -> bool {
        t.sensor_ok && t.voltage_mv <= self.pack.critical_mv()
    }

    fn read_reg(&mut self, reg: u8) -> Result<u16, E> {
        let mut buf = [0u8; 2];
        self.i2c.write_read(self.addr, &[reg], &mut buf)?;
        Ok(u16::from_be_bytes(buf))
    }
}

/// Фоновая задача опроса датчика батареи `INA219` (M5Dial Port A: `GPIO 13` SDA / `GPIO 15` SCL).
/// При критическом разряде батареи (< 3.1 В/банку) автоматически отключает моторы STM32!
#[embassy_executor::task]
pub async fn battery_monitor_task(i2c: I2c<'static, Blocking>, pack: BatteryPack) {
    let mut mon = Ina219Monitor::new(i2c, INA219_ADDR, INA219_SHUNT_MOHM, pack);
    let mut ticker = Ticker::every(Duration::from_hz(POLL_HZ));
    let mut critical_streak: u8 = 0;

    if mon.init().is_ok() {
        info!("INA219 battery monitor ready at 0x{:02X} ({:?})", INA219_ADDR, pack);
    } else {
        warn!("INA219 not detected on Port A (GPIO13/15), retrying in background...");
    }

    loop {
        ticker.next().await;
        let sample = mon.sample();
        BATTERY_SIGNAL.signal(sample);

        if mon.is_critical_battery(&sample) {
            critical_streak = critical_streak.saturating_add(1);
            if critical_streak == CRITICAL_BATTERY_STREAK {
                // 2 секунды подряд ниже критического порога -> защита АКБ от глубокого разряда
                warn!(
                    "CRITICAL BATTERY ({} mV)! Disabling STM32 motors to protect Li-Ion pack",
                    sample.voltage_mv
                );
                StmLink::enable_motors(0, false);
                #[cfg(feature = "board-m5dial")]
                BuzzerBridge::play(BeepKind::Alert);
            }
        } else {
            critical_streak = 0;
        }
    }
}
