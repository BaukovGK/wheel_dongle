use serde::{de::DeserializeOwned, Serialize};

use crate::config::MAX_RAW_PACKET_SIZE;

/// Ошибки кодирования/декодирования кадров UART.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    BufferTooSmall,
    SerializeFailed,
    DeserializeFailed,
    InvalidCobs,
    FrameTooShort,
    CrcMismatch,
    StreamOverflow,
}

/// CRC-16/CCITT-FALSE (полином 0x1021, начальное значение 0xFFFF).
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// Кодирует `input` методом COBS (без завершающего `0x00`).
pub fn cobs_encode(input: &[u8], output: &mut [u8]) -> Result<usize, FrameError> {
    if output.is_empty() {
        return Err(FrameError::BufferTooSmall);
    }

    let mut code_idx: usize = 0;
    let mut write_idx: usize = 1;
    let mut code: u8 = 1;

    for &byte in input {
        if byte == 0 {
            output[code_idx] = code;
            code_idx = write_idx;
            write_idx += 1;
            if write_idx > output.len() {
                return Err(FrameError::BufferTooSmall);
            }
            code = 1;
        } else {
            if write_idx >= output.len() {
                return Err(FrameError::BufferTooSmall);
            }
            output[write_idx] = byte;
            write_idx += 1;
            code += 1;
            if code == 0xFF {
                output[code_idx] = code;
                code_idx = write_idx;
                write_idx += 1;
                if write_idx > output.len() {
                    return Err(FrameError::BufferTooSmall);
                }
                code = 1;
            }
        }
    }

    output[code_idx] = code;
    Ok(write_idx)
}

/// Декодирует COBS-блок (без завершающего `0x00`).
pub fn cobs_decode(input: &[u8], output: &mut [u8]) -> Result<usize, FrameError> {
    if input.is_empty() {
        return Err(FrameError::InvalidCobs);
    }

    let mut read_idx: usize = 0;
    let mut write_idx: usize = 0;

    while read_idx < input.len() {
        let code = input[read_idx];
        if code == 0 {
            return Err(FrameError::InvalidCobs);
        }
        read_idx += 1;

        let copy_len = (code as usize) - 1;
        if read_idx + copy_len > input.len() {
            return Err(FrameError::InvalidCobs);
        }
        if write_idx + copy_len > output.len() {
            return Err(FrameError::BufferTooSmall);
        }

        for _ in 0..copy_len {
            let b = input[read_idx];
            if b == 0 {
                return Err(FrameError::InvalidCobs);
            }
            output[write_idx] = b;
            read_idx += 1;
            write_idx += 1;
        }

        if code < 0xFF && read_idx < input.len() {
            if write_idx >= output.len() {
                return Err(FrameError::BufferTooSmall);
            }
            output[write_idx] = 0;
            write_idx += 1;
        }
    }

    Ok(write_idx)
}

/// Сериализует сообщение в формат `[COBS(postcard_payload || crc16_le), 0x00]`.
pub fn encode_frame<T: Serialize>(msg: &T, out: &mut [u8]) -> Result<usize, FrameError> {
    let mut raw = [0u8; MAX_RAW_PACKET_SIZE];
    let payload_len = postcard::to_slice(msg, &mut raw[..MAX_RAW_PACKET_SIZE - 2])
        .map_err(|_| FrameError::SerializeFailed)?
        .len();

    let crc = crc16_ccitt(&raw[..payload_len]).to_le_bytes();
    raw[payload_len] = crc[0];
    raw[payload_len + 1] = crc[1];
    let total_raw = payload_len + 2;

    if out.len() < 2 {
        return Err(FrameError::BufferTooSmall);
    }
    let max_cobs = out.len() - 1;
    let cobs_len = cobs_encode(&raw[..total_raw], &mut out[..max_cobs])?;
    out[cobs_len] = 0x00;
    Ok(cobs_len + 1)
}

/// Декодирует кадр без завершающего `0x00`, проверяет CRC-16 и десериализует тип `T`.
pub fn decode_frame<T: DeserializeOwned>(cobs_frame: &[u8]) -> Result<T, FrameError> {
    let mut raw = [0u8; MAX_RAW_PACKET_SIZE];
    let raw_len = cobs_decode(cobs_frame, &mut raw)?;
    if raw_len < 3 {
        return Err(FrameError::FrameTooShort);
    }

    let payload_len = raw_len - 2;
    let expected_crc = u16::from_le_bytes([raw[payload_len], raw[payload_len + 1]]);
    let actual_crc = crc16_ccitt(&raw[..payload_len]);
    if expected_crc != actual_crc {
        return Err(FrameError::CrcMismatch);
    }

    postcard::from_bytes(&raw[..payload_len]).map_err(|_| FrameError::DeserializeFailed)
}

/// Потоковый приёмник COBS-кадров для UART RX (устойчив к обрывам и переполнению).
pub struct StreamDecoder<const N: usize> {
    buf: [u8; N],
    len: usize,
    overflowed: bool,
}

impl<const N: usize> StreamDecoder<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
            overflowed: false,
        }
    }

    pub fn reset(&mut self) {
        self.len = 0;
        self.overflowed = false;
    }

    /// Подаёт очередной байт с UART. При получении разделителя `0x00` возвращает
    /// готовый COBS-кадр (без нулевого байта) или ошибку переполнения.
    pub fn push_byte(&mut self, byte: u8) -> Option<Result<&[u8], FrameError>> {
        if byte == 0x00 {
            if self.overflowed {
                self.overflowed = false;
                self.len = 0;
                return Some(Err(FrameError::StreamOverflow));
            }
            if self.len == 0 {
                // Игнорируем пустые/повторные разделители для быстрой ресинхронизации.
                return None;
            }
            let frame_len = self.len;
            self.len = 0;
            return Some(Ok(&self.buf[..frame_len]));
        }

        if self.overflowed {
            return None;
        }

        if self.len < N {
            self.buf[self.len] = byte;
            self.len += 1;
        } else {
            self.overflowed = true;
        }
        None
    }
}

impl<const N: usize> Default for StreamDecoder<N> {
    fn default() -> Self {
        Self::new()
    }
}
