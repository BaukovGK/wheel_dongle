use defmt::{info, warn};
use embassy_stm32::gpio::Output;
use embassy_stm32::mode::Async;
use embassy_stm32::spi::Spi;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::Timer;
use haptic_math::FocCalibration;
use serde::{Deserialize, Serialize};
use wheel_protocol::{crc16_ccitt, AxisConfig, StmToHost};

use crate::config::motors::{STEER_POLE_PAIRS, THROTTLE_POLE_PAIRS};
use crate::config::storage::{
    FLASH_MAGIC as MAGIC, FLASH_SCHEMA_VERSION as SCHEMA_VERSION, MAX_SLOT_BYTES, PAGE_SIZE,
    SLOT_A_ADDR, SLOT_B_ADDR,
};
use crate::link::HostBridge;

const CMD_WRITE_ENABLE: u8 = 0x06;
const CMD_READ_STATUS1: u8 = 0x05;
const CMD_READ_DATA: u8 = 0x03;
const CMD_PAGE_PROGRAM: u8 = 0x02;
const CMD_SECTOR_ERASE_4K: u8 = 0x20;
const CMD_JEDEC_ID: u8 = 0x9F;

/// Ошибки работы с внешней W25Q64 NOR Flash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StorageError {
    FlashNotPresent,
    SpiError,
    SerializeError,
    VerifyFailed,
}

/// Сохранённая калибровка одной оси.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PersistedAxisCalib {
    pub calibrated: bool,
    pub pole_pairs: u8,
    pub zero_elec_rad: f32,
    pub sensor_dir: i8,
    pub center_offset_rad: f32,
}

impl PersistedAxisCalib {
    pub const fn uncalibrated(pole_pairs: u8) -> Self {
        Self {
            calibrated: false,
            pole_pairs,
            zero_elec_rad: 0.0,
            sensor_dir: 1,
            center_offset_rad: 0.0,
        }
    }

    pub const fn to_foc_calib(self) -> FocCalibration {
        FocCalibration {
            pole_pairs: self.pole_pairs,
            zero_elec_rad: self.zero_elec_rad,
            sensor_dir: self.sensor_dir,
        }
    }
}

/// Полный снимок энергонезависимой конфигурации `WheelRig` во Flash.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PersistedRigState {
    pub magic: u32,
    pub version: u16,
    pub generation: u32,
    pub steering_calib: PersistedAxisCalib,
    pub throttle_calib: PersistedAxisCalib,
    pub steering_cfg: AxisConfig,
    pub throttle_cfg: AxisConfig,
}

impl PersistedRigState {
    pub const fn default_new() -> Self {
        Self {
            magic: MAGIC,
            version: SCHEMA_VERSION,
            generation: 0,
            steering_calib: PersistedAxisCalib::uncalibrated(STEER_POLE_PAIRS),
            throttle_calib: PersistedAxisCalib::uncalibrated(THROTTLE_POLE_PAIRS),
            steering_cfg: AxisConfig::default_steering(),
            throttle_cfg: AxisConfig::default_throttle(),
        }
    }
}

/// Асинхронная команда фоновому контроллеру постоянной памяти (выполняется в thread-mode).
#[allow(dead_code)]
pub enum StorageRequest {
    Save { seq: u16, state: PersistedRigState },
    Wipe { seq: u16 },
}

static STORAGE_QUEUE: Channel<CriticalSectionRawMutex, StorageRequest, 2> = Channel::new();

/// Неблокирующий интерфейс постановки задач на запись во Flash (безопасен для RT-контура).
pub struct StorageBridge;

impl StorageBridge {
    pub fn try_request_save(seq: u16, state: PersistedRigState) -> bool {
        STORAGE_QUEUE
            .try_send(StorageRequest::Save { seq, state })
            .is_ok()
    }

    #[allow(dead_code)]
    pub fn try_request_wipe(seq: u16) -> bool {
        STORAGE_QUEUE.try_send(StorageRequest::Wipe { seq }).is_ok()
    }
}

/// Асинхронный DMA2-драйвер 8 МБ SPI NOR Flash W25Q64 (WeAct BlackPill: `PA4..PA7`).
pub struct W25q64Storage<'d> {
    spi: Spi<'d, Async>,
    cs: Output<'d>,
    present: bool,
    active_slot_is_b: bool,
    last_generation: u32,
}

impl<'d> W25q64Storage<'d> {
    pub async fn init(spi: Spi<'d, Async>, mut cs: Output<'d>) -> Self {
        cs.set_high();
        let mut s = Self {
            spi,
            cs,
            present: false,
            active_slot_is_b: false,
            last_generation: 0,
        };

        if let Ok(jedec) = s.read_jedec_id().await {
            if jedec[0] != 0x00 && jedec[0] != 0xFF {
                s.present = true;
                info!(
                    "W25Q64 SPI1 Flash detected: JEDEC={:02X} {:02X} {:02X}",
                    jedec[0], jedec[1], jedec[2]
                );
            } else {
                warn!(
                    "W25Q64 Flash not detected on SPI1 (JEDEC={:02X} {:02X} {:02X}), using RAM defaults",
                    jedec[0], jedec[1], jedec[2]
                );
            }
        }
        s
    }

    pub fn is_present(&self) -> bool {
        self.present
    }

    /// Загружает наиболее свежий валидный снимок из слотов A/B.
    pub async fn load(&mut self) -> Option<PersistedRigState> {
        if !self.present {
            return None;
        }
        let a = self.read_slot(SLOT_A_ADDR).await;
        let b = self.read_slot(SLOT_B_ADDR).await;

        match (a, b) {
            (Some(sa), Some(sb)) => {
                if sb.generation >= sa.generation {
                    self.active_slot_is_b = true;
                    self.last_generation = sb.generation;
                    info!("Loaded Flash slot B (gen={})", sb.generation);
                    Some(sb)
                } else {
                    self.active_slot_is_b = false;
                    self.last_generation = sa.generation;
                    info!("Loaded Flash slot A (gen={})", sa.generation);
                    Some(sa)
                }
            }
            (Some(sa), None) => {
                self.active_slot_is_b = false;
                self.last_generation = sa.generation;
                info!("Loaded Flash slot A (gen={})", sa.generation);
                Some(sa)
            }
            (None, Some(sb)) => {
                self.active_slot_is_b = true;
                self.last_generation = sb.generation;
                info!("Loaded Flash slot B (gen={})", sb.generation);
                Some(sb)
            }
            (None, None) => {
                info!("Flash slots empty, starting with factory defaults");
                None
            }
        }
    }

    /// Атомарно сохраняет состояние в неактивный слот (A или B) и проверяет CRC обратным чтением.
    pub async fn save(&mut self, state: &mut PersistedRigState) -> Result<u32, StorageError> {
        if !self.present {
            return Err(StorageError::FlashNotPresent);
        }

        let next_gen = self.last_generation.wrapping_add(1).max(1);
        state.magic = MAGIC;
        state.version = SCHEMA_VERSION;
        state.generation = next_gen;

        let mut buf = [0xFFu8; MAX_SLOT_BYTES];
        let payload_len = postcard::to_slice(state, &mut buf[2..MAX_SLOT_BYTES - 2])
            .map_err(|_| StorageError::SerializeError)?
            .len();

        let len_bytes = (payload_len as u16).to_le_bytes();
        buf[0] = len_bytes[0];
        buf[1] = len_bytes[1];

        let crc = crc16_ccitt(&buf[..2 + payload_len]).to_le_bytes();
        buf[2 + payload_len] = crc[0];
        buf[3 + payload_len] = crc[1];
        let total_len = 4 + payload_len;

        let target_b = !self.active_slot_is_b;
        let target_addr = if target_b { SLOT_B_ADDR } else { SLOT_A_ADDR };

        self.erase_sector_4k(target_addr).await?;
        self.write_bytes(target_addr, &buf[..total_len]).await?;

        // Верификация записанного слота обратным чтением
        let verified = self
            .read_slot(target_addr)
            .await
            .ok_or(StorageError::VerifyFailed)?;
        if verified.generation != next_gen {
            return Err(StorageError::VerifyFailed);
        }

        self.active_slot_is_b = target_b;
        self.last_generation = next_gen;
        info!(
            "Saved rig state to Flash slot {} (gen={}, {} bytes)",
            if target_b { "B" } else { "A" },
            next_gen,
            total_len
        );
        Ok(next_gen)
    }

    /// Полностью стирает оба A/B-слота (сброс к заводским настройкам).
    pub async fn wipe(&mut self) -> Result<(), StorageError> {
        if !self.present {
            return Err(StorageError::FlashNotPresent);
        }
        self.erase_sector_4k(SLOT_A_ADDR).await?;
        self.erase_sector_4k(SLOT_B_ADDR).await?;
        self.last_generation = 0;
        self.active_slot_is_b = false;
        info!("Wiped W25Q64 Flash slots A & B");
        Ok(())
    }

    async fn read_slot(&mut self, addr: u32) -> Option<PersistedRigState> {
        let mut buf = [0u8; MAX_SLOT_BYTES];
        self.read_bytes(addr, &mut buf).await.ok()?;

        let payload_len = u16::from_le_bytes([buf[0], buf[1]]) as usize;
        if payload_len == 0 || payload_len > MAX_SLOT_BYTES - 4 {
            return None;
        }
        let expected_crc = u16::from_le_bytes([buf[2 + payload_len], buf[3 + payload_len]]);
        let actual_crc = crc16_ccitt(&buf[..2 + payload_len]);
        if expected_crc != actual_crc {
            return None;
        }
        let state: PersistedRigState = postcard::from_bytes(&buf[2..2 + payload_len]).ok()?;
        if state.magic != MAGIC || state.version != SCHEMA_VERSION {
            return None;
        }
        Some(state)
    }

    async fn read_jedec_id(&mut self) -> Result<[u8; 3], StorageError> {
        let mut id = [0u8; 3];
        self.cs.set_low();
        let res = async {
            self.spi.write(&[CMD_JEDEC_ID]).await?;
            self.spi.read(&mut id).await
        }
        .await;
        self.cs.set_high();
        res.map_err(|_| StorageError::SpiError)?;
        Ok(id)
    }

    async fn write_enable(&mut self) -> Result<(), StorageError> {
        self.cs.set_low();
        let res = self.spi.write(&[CMD_WRITE_ENABLE]).await;
        self.cs.set_high();
        res.map_err(|_| StorageError::SpiError)
    }

    async fn wait_busy(&mut self) -> Result<(), StorageError> {
        loop {
            let mut sr1 = [0u8; 1];
            self.cs.set_low();
            let res = async {
                self.spi.write(&[CMD_READ_STATUS1]).await?;
                self.spi.read(&mut sr1).await
            }
            .await;
            self.cs.set_high();
            res.map_err(|_| StorageError::SpiError)?;
            if (sr1[0] & 0x01) == 0 {
                return Ok(());
            }
            Timer::after_millis(1).await;
        }
    }

    async fn erase_sector_4k(&mut self, addr: u32) -> Result<(), StorageError> {
        self.write_enable().await?;
        let cmd = [
            CMD_SECTOR_ERASE_4K,
            ((addr >> 16) & 0xFF) as u8,
            ((addr >> 8) & 0xFF) as u8,
            (addr & 0xFF) as u8,
        ];
        self.cs.set_low();
        let res = self.spi.write(&cmd).await;
        self.cs.set_high();
        res.map_err(|_| StorageError::SpiError)?;
        self.wait_busy().await
    }

    async fn read_bytes(&mut self, addr: u32, out: &mut [u8]) -> Result<(), StorageError> {
        let cmd = [
            CMD_READ_DATA,
            ((addr >> 16) & 0xFF) as u8,
            ((addr >> 8) & 0xFF) as u8,
            (addr & 0xFF) as u8,
        ];
        self.cs.set_low();
        let res = async {
            self.spi.write(&cmd).await?;
            self.spi.read(out).await
        }
        .await;
        self.cs.set_high();
        res.map_err(|_| StorageError::SpiError)
    }

    async fn write_bytes(&mut self, mut addr: u32, mut data: &[u8]) -> Result<(), StorageError> {
        while !data.is_empty() {
            let page_rem = PAGE_SIZE - ((addr as usize) % PAGE_SIZE);
            let chunk_len = data.len().min(page_rem);
            let (chunk, rest) = data.split_at(chunk_len);

            self.write_enable().await?;
            let cmd = [
                CMD_PAGE_PROGRAM,
                ((addr >> 16) & 0xFF) as u8,
                ((addr >> 8) & 0xFF) as u8,
                (addr & 0xFF) as u8,
            ];
            self.cs.set_low();
            let res = async {
                self.spi.write(&cmd).await?;
                self.spi.write(chunk).await
            }
            .await;
            self.cs.set_high();
            res.map_err(|_| StorageError::SpiError)?;
            self.wait_busy().await?;

            addr += chunk_len as u32;
            data = rest;
        }
        Ok(())
    }
}

/// Фоновая thread-mode задача обслуживания W25Q64 Flash (0 мкс влияния на RT-цикл FOC).
#[embassy_executor::task]
pub async fn storage_task(mut flash: W25q64Storage<'static>) {
    loop {
        match STORAGE_QUEUE.receive().await {
            StorageRequest::Save { seq, mut state } => {
                let ok = flash.save(&mut state).await.is_ok();
                if seq != 0 {
                    HostBridge::try_send(StmToHost::Ack {
                        seq,
                        ok,
                        code: if ok { 0 } else { 3 },
                    });
                }
            }
            StorageRequest::Wipe { seq } => {
                let ok = flash.wipe().await.is_ok();
                if seq != 0 {
                    HostBridge::try_send(StmToHost::Ack {
                        seq,
                        ok,
                        code: if ok { 0 } else { 4 },
                    });
                }
            }
        }
    }
}
