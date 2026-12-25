#![cfg_attr(not(test), no_std)]

pub mod config;
pub mod framing;
pub mod types;

pub use config::*;
pub use framing::{
    cobs_decode, cobs_encode, crc16_ccitt, decode_frame, encode_frame, FrameError, StreamDecoder,
};
pub use types::*;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_telemetry_fast() {
        let msg = StmToHost::Telemetry(TelemetryFast {
            seq: 42,
            steer_norm: -12345,
            throttle_norm: 28000,
            steer_deg_x10: -452,
            throttle_deg_x10: 315,
            buttons_mask: 0b0000_1010_0001,
            aux: [-32767, 0, 32767, 12000, 0, 0, 0, 0],
            v_bus_mv: 11850,
            thermal_pct: [12, 27],
            status: StatusFlags(StatusFlags::MOTORS_ENABLED | StatusFlags::STEER_CALIBRATED),
        });

        let mut wire = [0u8; MAX_WIRE_FRAME_SIZE];
        let n = encode_frame(&msg, &mut wire).expect("encode should succeed");
        assert_eq!(wire[n - 1], 0x00, "wire frame must end with 0x00 delimiter");
        assert!(
            !wire[..n - 1].contains(&0x00),
            "COBS payload must not contain zero bytes"
        );

        let decoded: StmToHost = decode_frame(&wire[..n - 1]).expect("decode should succeed");
        assert_eq!(decoded, msg);
    }

    #[test]
    fn roundtrip_axis_config_and_ffb() {
        let cfg = HostToStm::SetAxisConfig(AxisConfig::default_throttle());
        let mut wire = [0u8; MAX_WIRE_FRAME_SIZE];
        let n = encode_frame(&cfg, &mut wire).unwrap();
        let decoded: HostToStm = decode_frame(&wire[..n - 1]).unwrap();
        assert_eq!(decoded, cfg);

        let ffb = HostToStm::Ffb(FfbFrame {
            seq: 7,
            steer_const_mv: -1500,
            throttle_const_mv: 450,
            steer_gain_pct: 125,
            rumble: [
                RumbleEffect {
                    freq_hz_x10: 300,
                    amplitude_mv: 600,
                    duration_ms: 250,
                },
                RumbleEffect::default(),
            ],
            impulse: [
                ImpulseEffect {
                    force_mv: 2200,
                    decay_ms: 80,
                },
                ImpulseEffect::default(),
            ],
        });
        let n2 = encode_frame(&ffb, &mut wire).unwrap();
        let decoded2: HostToStm = decode_frame(&wire[..n2 - 1]).unwrap();
        assert_eq!(decoded2, ffb);
    }

    #[test]
    fn crc_detects_single_bit_corruption() {
        let msg = HostToStm::Command {
            seq: 99,
            cmd: SystemCommand::EmergencyStop,
        };
        let mut wire = [0u8; MAX_WIRE_FRAME_SIZE];
        let n = encode_frame(&msg, &mut wire).unwrap();

        // Инвертируем один бит внутри полезной нагрузки (не ломая нулевой байт COBS).
        wire[2] ^= 0x01;
        let res: Result<HostToStm, _> = decode_frame(&wire[..n - 1]);
        assert_eq!(res, Err(FrameError::CrcMismatch));
    }

    #[test]
    fn stream_decoder_handles_concatenated_and_corrupted_frames() {
        let m1 = StmToHost::Pong(0xDEAD_BEEF);
        let m2 = StmToHost::Ack {
            seq: 5,
            ok: true,
            code: 0,
        };

        let mut b1 = [0u8; MAX_WIRE_FRAME_SIZE];
        let mut b2 = [0u8; MAX_WIRE_FRAME_SIZE];
        let n1 = encode_frame(&m1, &mut b1).unwrap();
        let n2 = encode_frame(&m2, &mut b2).unwrap();

        let mut dec = StreamDecoder::<MAX_WIRE_FRAME_SIZE>::new();
        let mut received = Vec::new();

        // Ведущие нули (шум на линии) должны безопасно пропускаться.
        assert!(dec.push_byte(0x00).is_none());
        assert!(dec.push_byte(0x00).is_none());

        for &b in b1[..n1].iter().chain(b2[..n2].iter()) {
            if let Some(Ok(frame)) = dec.push_byte(b) {
                let parsed: StmToHost = decode_frame(frame).unwrap();
                received.push(parsed);
            }
        }

        assert_eq!(received, vec![m1, m2]);
    }

    #[test]
    fn stream_decoder_recovers_after_overflow() {
        let mut dec = StreamDecoder::<8>::new();
        for _ in 0..12 {
            assert!(dec.push_byte(0x42).is_none());
        }
        assert_eq!(dec.push_byte(0x00), Some(Err(FrameError::StreamOverflow)));

        // После переполнения следующий корректный кадр должен приняться нормально.
        let mut wire = [0u8; 32];
        let n = encode_frame(&StmToHost::Pong(7), &mut wire).unwrap();
        assert!(n <= 8 + 1);
        let mut ok_msg = None;
        for &b in &wire[..n] {
            if let Some(Ok(frame)) = dec.push_byte(b) {
                ok_msg = Some(decode_frame::<StmToHost>(frame).unwrap());
            }
        }
        assert_eq!(ok_msg, Some(StmToHost::Pong(7)));
    }

    #[test]
    fn battery_soc_curve_1s_and_2s() {
        assert_eq!(BatteryPack::LiIon1S.estimate_soc_pct(2950), 0);
        assert_eq!(BatteryPack::LiIon1S.estimate_soc_pct(4200), 100);
        assert_eq!(BatteryPack::LiIon2S.estimate_soc_pct(6000), 0);
        assert_eq!(BatteryPack::LiIon2S.estimate_soc_pct(8400), 100);
        let mid_2s = BatteryPack::LiIon2S.estimate_soc_pct(7400); // 3.70V/cell
        assert!((40..=50).contains(&mid_2s), "unexpected 2S mid SoC: {mid_2s}");
    }
}
