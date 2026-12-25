use embedded_hal_async::i2c::I2c;

/// Фиксированный 7-битный I2C-адрес магнитного энкодера AS5600.
pub const AS5600_ADDR: u8 = 0x36;

const REG_STATUS: u8 = 0x0B;
const REG_RAW_ANGLE_HI: u8 = 0x0C;

/// Статус магнитного поля по регистру `STATUS (0x0B)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MagnetStatus {
    /// Магнит обнаружен (MD).
    pub detected: bool,
    /// Магнит слишком слабый / далеко (ML).
    pub too_weak: bool,
    /// Магнит слишком сильный / близко (MH).
    pub too_strong: bool,
}

/// Асинхронный DMA-драйвер AS5600 с удержанием указателя `RAW_ANGLE (0x0C)`.
///
/// Использование DMA на двух независимых шинах (`I2C1` + `I2C2`) позволяет читать оба энкодера
/// одновременно через `embassy_futures::join::join`, сокращая суммарное время опроса до ~75 мкс
/// на 400 кГц при практически нулевой загрузке ядра Cortex-M4F.
pub struct As5600Async<I2C> {
    i2c: I2C,
    fast_pointer_armed: bool,
}

impl<I2C, E> As5600Async<I2C>
where
    I2C: I2c<Error = E>,
{
    pub fn new(i2c: I2C) -> Self {
        Self {
            i2c,
            fast_pointer_armed: false,
        }
    }

    /// Проверяет наличие и силу магнитного поля (на старте и при диагностике).
    pub async fn read_magnet_status(&mut self) -> Result<MagnetStatus, E> {
        self.fast_pointer_armed = false;
        let mut buf = [0u8; 1];
        self.i2c
            .write_read(AS5600_ADDR, &[REG_STATUS], &mut buf)
            .await?;
        let s = buf[0];
        Ok(MagnetStatus {
            detected: (s & (1 << 5)) != 0,
            too_weak: (s & (1 << 4)) != 0,
            too_strong: (s & (1 << 3)) != 0,
        })
    }

    /// Однократно выставляет внутренний указатель AS5600 на `RAW_ANGLE (0x0C)`.
    pub async fn arm_fast_angle_read(&mut self) -> Result<(), E> {
        self.i2c.write(AS5600_ADDR, &[REG_RAW_ANGLE_HI]).await?;
        self.fast_pointer_armed = true;
        Ok(())
    }

    /// Быстрое асинхронное DMA-чтение 12-битного угла `0..4095`.
    #[inline]
    pub async fn read_raw_angle(&mut self) -> Result<u16, E> {
        let mut buf = [0u8; 2];
        if self.fast_pointer_armed {
            if let Err(e) = self.i2c.read(AS5600_ADDR, &mut buf).await {
                self.fast_pointer_armed = false;
                return Err(e);
            }
        } else {
            self.i2c
                .write_read(AS5600_ADDR, &[REG_RAW_ANGLE_HI], &mut buf)
                .await?;
            self.fast_pointer_armed = true;
        }
        Ok((((buf[0] as u16) & 0x0F) << 8) | (buf[1] as u16))
    }
}
