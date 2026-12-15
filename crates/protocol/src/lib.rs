#![cfg_attr(not(any(test, feature = "std")), no_std)]

//! Wire protocol shared by the ESP32 gateway and the STM32 measurement firmware.
//!
//! A [`RoutineCommand`] describes one supercapacitor characterization routine.
//! The ESP32 (I2C master) serializes it into a fixed-size [`Packet`] and sends
//! it to the STM32 (I2C slave, address `0x42`) with a `write_read`: 24 command
//! bytes followed by a 1-byte [`CommandStatus`] response.
//!
//! # Packet layout
//!
//! Byte 0 is the routine tag: `1` for EIS, `2` for CV, `3` for CCCD, and `4`
//! for CCCSD. All multi-byte fields are little-endian, and unused trailing
//! bytes are zero. Offsets are byte ranges within the 24-byte packet:
//!
//! | Routine | Tag | Fields |
//! |---------|-----|--------|
//! | EIS     | 1   | `1..5` `min_millihz` (u32), `5..9` `max_millihz` (u32), `9..11` `points` (u16), `11..15` `vpp_uv` (u32) |
//! | CV      | 2   | `1..3` `vpp_mv` (u16), `3..7` `offset_mv` (i32), `7..11` `scan_rate_uv_s` (u32), `11..13` `cycles` (u16) |
//! | CCCD    | 3   | `1..5` `current_ua` (u32), `5..9` `shunt_mohm` (u32), `9..13` `max_mv` (i32), `13..17` `min_mv` (i32), `17..19` `cycles` (u16) |
//! | CCCSD   | 4   | `1..5` `current_ua` (u32), `5..9` `shunt_mohm` (u32), `9..13` `max_mv` (i32), `13..17` `discharge_s` (u32) |
//!
//! The JSON representation used by the ESP32 front end is a flat, tagged
//! object with `"test_type"` set to `"eis"`, `"cv"`, `"cccd"`, or `"cccsd"`.
//! It is available with the `json` feature and is not used on the STM32.
//!
//! Telemetry is the legacy ASCII line `current voltage time_ms[_freq]`; see
//! [`telemetry`]. It is separate from the command enum because it carries
//! measurements, not request parameters. The ESP32 polls telemetry from the
//! STM32 in fixed [`POLL_CHUNK`]-byte reads.

pub mod telemetry;

pub use telemetry::*;

/// Acknowledgement byte written by the peer after accepting a packet.
///
/// Prefer [`CommandStatus::Accepted`] for new code.
pub const ACK_BYTE: u8 = CommandStatus::Accepted as u8;

/// Fixed size of an encoded [`RoutineCommand`] on the wire, in bytes.
pub const PACKET_LEN: usize = 24;

/// Fixed-size wire representation of a [`RoutineCommand`].
pub type Packet = [u8; PACKET_LEN];

/// A measurement routine requested from the STM32 firmware.
///
/// Values use explicit integer units so that no floating-point formatting or
/// parsing is required on either side of the link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(tag = "test_type", rename_all = "snake_case")
)]
pub enum RoutineCommand {
    /// Electrochemical impedance spectroscopy sweep.
    Eis {
        /// Lowest sweep frequency, in millihertz.
        min_millihz: u32,
        /// Highest sweep frequency, in millihertz.
        max_millihz: u32,
        /// Number of frequency points to measure.
        points: u16,
        /// Peak-to-peak excitation amplitude, in microvolts.
        vpp_uv: u32,
    },
    /// Cyclic voltammetry scan.
    Cv {
        /// Peak-to-peak voltage span, in millivolts.
        vpp_mv: u16,
        /// Center offset of the scan, in millivolts.
        offset_mv: i32,
        /// Scan rate, in microvolts per second.
        scan_rate_uv_s: u32,
        /// Number of scan cycles.
        cycles: u16,
    },
    /// Constant-current charge/discharge cycling.
    Cccd {
        /// Charge/discharge current, in microamps.
        current_ua: u32,
        /// Shunt resistance used to set the current, in milliohms.
        shunt_mohm: u32,
        /// Upper cell-voltage limit, in millivolts.
        max_mv: i32,
        /// Lower cell-voltage limit, in millivolts.
        min_mv: i32,
        /// Number of charge/discharge cycles.
        cycles: u16,
    },
    /// Constant-current charge followed by self-discharge.
    Cccsd {
        /// Charge current, in microamps.
        current_ua: u32,
        /// Shunt resistance used to set the current, in milliohms.
        shunt_mohm: u32,
        /// Upper cell-voltage limit, in millivolts.
        max_mv: i32,
        /// Self-discharge observation time, in seconds.
        discharge_s: u32,
    },
}

impl RoutineCommand {
    /// Returns the one-byte routine tag used at packet offset 0.
    pub fn tag(&self) -> u8 {
        match self {
            Self::Eis { .. } => 1,
            Self::Cv { .. } => 2,
            Self::Cccd { .. } => 3,
            Self::Cccsd { .. } => 4,
        }
    }

    /// Encodes the command into a fixed-size, little-endian packet.
    ///
    /// Bytes beyond the fields used by the selected routine are left at zero.
    pub fn encode(&self) -> Packet {
        let mut packet = Packet::default();
        packet[0] = self.tag();

        match *self {
            Self::Eis {
                min_millihz,
                max_millihz,
                points,
                vpp_uv,
            } => {
                packet[1..5].copy_from_slice(&min_millihz.to_le_bytes());
                packet[5..9].copy_from_slice(&max_millihz.to_le_bytes());
                packet[9..11].copy_from_slice(&points.to_le_bytes());
                packet[11..15].copy_from_slice(&vpp_uv.to_le_bytes());
            }
            Self::Cv {
                vpp_mv,
                offset_mv,
                scan_rate_uv_s,
                cycles,
            } => {
                packet[1..3].copy_from_slice(&vpp_mv.to_le_bytes());
                packet[3..7].copy_from_slice(&offset_mv.to_le_bytes());
                packet[7..11].copy_from_slice(&scan_rate_uv_s.to_le_bytes());
                packet[11..13].copy_from_slice(&cycles.to_le_bytes());
            }
            Self::Cccd {
                current_ua,
                shunt_mohm,
                max_mv,
                min_mv,
                cycles,
            } => {
                packet[1..5].copy_from_slice(&current_ua.to_le_bytes());
                packet[5..9].copy_from_slice(&shunt_mohm.to_le_bytes());
                packet[9..13].copy_from_slice(&max_mv.to_le_bytes());
                packet[13..17].copy_from_slice(&min_mv.to_le_bytes());
                packet[17..19].copy_from_slice(&cycles.to_le_bytes());
            }
            Self::Cccsd {
                current_ua,
                shunt_mohm,
                max_mv,
                discharge_s,
            } => {
                packet[1..5].copy_from_slice(&current_ua.to_le_bytes());
                packet[5..9].copy_from_slice(&shunt_mohm.to_le_bytes());
                packet[9..13].copy_from_slice(&max_mv.to_le_bytes());
                packet[13..17].copy_from_slice(&discharge_s.to_le_bytes());
            }
        }
        packet
    }

    /// Decodes a packet received from the wire.
    ///
    /// Only the fields belonging to the tagged routine are read; trailing
    /// bytes are ignored. Returns [`DecodeError::UnknownRoutine`] when the
    /// tag is not one of `1..=4`.
    pub fn decode(bytes: Packet) -> Result<Self, DecodeError> {
        let read_u16 = |offset: usize| u16::from_le_bytes([bytes[offset], bytes[offset + 1]]);

        let read_u32 = |offset: usize| {
            u32::from_le_bytes([
                bytes[offset],
                bytes[offset + 1],
                bytes[offset + 2],
                bytes[offset + 3],
            ])
        };

        let read_i32 = |offset: usize| {
            i32::from_le_bytes([
                bytes[offset],
                bytes[offset + 1],
                bytes[offset + 2],
                bytes[offset + 3],
            ])
        };

        match bytes[0] {
            1 => Ok(Self::Eis {
                min_millihz: read_u32(1),
                max_millihz: read_u32(5),
                points: read_u16(9),
                vpp_uv: read_u32(11),
            }),
            2 => Ok(Self::Cv {
                vpp_mv: read_u16(1),
                offset_mv: read_i32(3),
                scan_rate_uv_s: read_u32(7),
                cycles: read_u16(11),
            }),
            3 => Ok(Self::Cccd {
                current_ua: read_u32(1),
                shunt_mohm: read_u32(5),
                max_mv: read_i32(9),
                min_mv: read_i32(13),
                cycles: read_u16(17),
            }),
            4 => Ok(Self::Cccsd {
                current_ua: read_u32(1),
                shunt_mohm: read_u32(5),
                max_mv: read_i32(9),
                discharge_s: read_u32(13),
            }),
            other => Err(DecodeError::UnknownRoutine(other)),
        }
    }
}

/// Error returned when a wire packet cannot be decoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeError {
    /// The packet's tag does not identify a known routine.
    UnknownRoutine(u8),
}

impl core::fmt::Display for DecodeError {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        match *self {
            Self::UnknownRoutine(tag) => write!(f, "unknown routine tag: {tag}"),
        }
    }
}

impl core::error::Error for DecodeError {}

#[cfg(feature = "json")]
impl RoutineCommand {
    /// Parses the flat JSON representation used by the ESP32 front end.
    ///
    /// The object must contain a `test_type` field matching the variant name
    /// in snake case, plus every field of that variant.
    pub fn from_json(json: &str) -> serde_json::Result<Self> {
        serde_json::from_str(json)
    }

    /// Serializes the command to the flat JSON representation used by the
    /// ESP32 front end.
    pub fn to_json(&self) -> serde_json::Result<String> {
        serde_json::to_string(self)
    }
}

/// Status byte returned by the STM32 for a command transaction.
///
/// The ESP32 sends a [`RoutineCommand`] with `write_read` and reads this
/// one-byte status in the same transaction. Timeout, I/O, or no response is
/// handled by the ESP32 side and is not represented by this enum.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandStatus {
    /// Command decoded and accepted; the routine was started.
    Accepted = 0xA5,
    /// Command was valid, but a routine is already running. The command is
    /// rejected without preempting the running routine or clearing telemetry.
    Busy = 0xB0,
    /// Command was not acceptable (bad tag, decode/length error, or invalid
    /// parameters). Retrying the same bytes will not help.
    Invalid = 0xB1,
}

impl TryFrom<u8> for CommandStatus {
    type Error = &'static str;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0xA5 => Ok(Self::Accepted),
            0xB0 => Ok(Self::Busy),
            0xB1 => Ok(Self::Invalid),
            _ => Err("Invalid byte for CommandStatus"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EIS: RoutineCommand = RoutineCommand::Eis {
        min_millihz: 1_000,
        max_millihz: 1_000_000,
        points: 10,
        vpp_uv: 100_000,
    };

    const CV: RoutineCommand = RoutineCommand::Cv {
        vpp_mv: 5_000,
        offset_mv: 2_500,
        scan_rate_uv_s: 15_000,
        cycles: 3,
    };

    const CCCD: RoutineCommand = RoutineCommand::Cccd {
        current_ua: 203,
        shunt_mohm: 4_615_000,
        max_mv: 2_500,
        min_mv: 0,
        cycles: 30,
    };

    const CCCSD: RoutineCommand = RoutineCommand::Cccsd {
        current_ua: 203,
        shunt_mohm: 4_615_000,
        max_mv: 2_500,
        discharge_s: 2_000,
    };

    const ALL_COMMANDS: [RoutineCommand; 4] = [EIS, CV, CCCD, CCCSD];

    const EIS_BYTES: Packet = [
        1, 0xE8, 0x03, 0x00, 0x00, 0x40, 0x42, 0x0F, 0x00, 0x0A, 0x00, 0xA0, 0x86, 0x01, 0x00, 0,
        0, 0, 0, 0, 0, 0, 0, 0,
    ];

    const CV_BYTES: Packet = [
        2, 0x88, 0x13, 0xC4, 0x09, 0x00, 0x00, 0x98, 0x3A, 0x00, 0x00, 0x03, 0x00, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
    ];

    const CCCD_BYTES: Packet = [
        3, 0xCB, 0x00, 0x00, 0x00, 0x58, 0x6B, 0x46, 0x00, 0xC4, 0x09, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x1E, 0x00, 0, 0, 0, 0, 0,
    ];

    const CCCSD_BYTES: Packet = [
        4, 0xCB, 0x00, 0x00, 0x00, 0x58, 0x6B, 0x46, 0x00, 0xC4, 0x09, 0x00, 0x00, 0xD0, 0x07,
        0x00, 0x00, 0, 0, 0, 0, 0, 0, 0,
    ];

    const ENDIAN_CV: RoutineCommand = RoutineCommand::Cv {
        vpp_mv: 0x1234,
        offset_mv: 0x0102_0304,
        scan_rate_uv_s: 0x0506_0708,
        cycles: 0x090A,
    };
    const ENDIAN_PACKET: Packet = [
        2, 0x34, 0x12, 0x04, 0x03, 0x02, 0x01, 0x08, 0x07, 0x06, 0x05, 0x0A, 0x09, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
    ];

    const EXTREME_COMMANDS: [RoutineCommand; 4] = [
        RoutineCommand::Eis {
            min_millihz: 0,
            max_millihz: u32::MAX,
            points: 0,
            vpp_uv: u32::MAX,
        },
        RoutineCommand::Cv {
            vpp_mv: 0,
            offset_mv: i32::MIN,
            scan_rate_uv_s: u32::MAX,
            cycles: u16::MAX,
        },
        RoutineCommand::Cccd {
            current_ua: u32::MAX,
            shunt_mohm: 0,
            max_mv: i32::MAX,
            min_mv: i32::MIN,
            cycles: u16::MAX,
        },
        RoutineCommand::Cccsd {
            current_ua: 0,
            shunt_mohm: u32::MAX,
            max_mv: i32::MIN,
            discharge_s: u32::MAX,
        },
    ];

    const INVALID_ROUTINES: [u8; 3] = [0, 5, u8::MAX];

    fn used_len(command: RoutineCommand) -> usize {
        match command {
            RoutineCommand::Eis { .. } => 15,
            RoutineCommand::Cv { .. } => 13,
            RoutineCommand::Cccd { .. } => 19,
            RoutineCommand::Cccsd { .. } => 17,
        }
    }

    #[test]
    fn packet_len_is_stable() {
        assert_eq!(PACKET_LEN, 24);
    }

    #[test]
    fn tag_matches_variant() {
        assert_eq!(EIS.tag(), 1);
        assert_eq!(CV.tag(), 2);
        assert_eq!(CCCD.tag(), 3);
        assert_eq!(CCCSD.tag(), 4);
    }

    #[test]
    fn encodes_golden_packets() {
        assert_eq!(EIS.encode(), EIS_BYTES);
        assert_eq!(CV.encode(), CV_BYTES);
        assert_eq!(CCCD.encode(), CCCD_BYTES);
        assert_eq!(CCCSD.encode(), CCCSD_BYTES);
    }

    #[test]
    fn encode_zeroes_unused_trailing_bytes() {
        for command in ALL_COMMANDS {
            let packet = command.encode();
            assert!(
                packet[used_len(command)..].iter().all(|&byte| byte == 0),
                "unused trailing bytes are not zero: {command:?}"
            );
        }
    }

    #[test]
    fn round_trips_all_variants() {
        for command in ALL_COMMANDS {
            assert_eq!(RoutineCommand::decode(command.encode()), Ok(command));
        }
    }

    #[test]
    fn round_trips_extreme_values() {
        for command in EXTREME_COMMANDS {
            assert_eq!(RoutineCommand::decode(command.encode()), Ok(command));
        }
    }

    #[test]
    fn decodes_little_endian() {
        assert_eq!(RoutineCommand::decode(ENDIAN_PACKET), Ok(ENDIAN_CV));
    }

    #[test]
    fn decode_rejects_unknown_routine() {
        for tag in INVALID_ROUTINES {
            let mut bytes = EIS_BYTES;
            bytes[0] = tag;
            assert_eq!(
                RoutineCommand::decode(bytes),
                Err(DecodeError::UnknownRoutine(tag))
            );
        }
    }

    #[test]
    fn decode_ignores_unused_trailing_bytes() {
        for command in ALL_COMMANDS {
            let mut bytes = command.encode();
            bytes[20..].fill(0xFF);
            assert_eq!(RoutineCommand::decode(bytes), Ok(command));
        }
    }

    #[test]
    fn decode_error_display() {
        assert_eq!(
            DecodeError::UnknownRoutine(9).to_string(),
            "unknown routine tag: 9"
        );
    }

    #[test]
    fn decode_error_implements_error() {
        fn assert_error<E: core::error::Error>() {}
        assert_error::<DecodeError>();
    }

    #[cfg(feature = "json")]
    mod json_tests {
        use super::super::*;
        use super::{CCCD, CCCSD, CV, EIS};

        const EIS_JSON: &str = r#"{"test_type":"eis","min_millihz":1000,"max_millihz":1000000,"points":10,"vpp_uv":100000}"#;
        const CV_JSON: &str = r#"{"test_type":"cv","vpp_mv":5000,"offset_mv":2500,"scan_rate_uv_s":15000,"cycles":3}"#;
        const CCCD_JSON: &str = r#"{"test_type":"cccd","current_ua":203,"shunt_mohm":4615000,"max_mv":2500,"min_mv":0,"cycles":30}"#;
        const CCCSD_JSON: &str = r#"{"test_type":"cccsd","current_ua":203,"shunt_mohm":4615000,"max_mv":2500,"discharge_s":2000}"#;

        const INVALID_JSON: [&str; 8] = [
            r#"{"test_type":"nope"}"#,
            r#"{"test_type":"esr","cap_model":"A100F","pulse_ma":10000,"pulse_ms":1425}"#,
            r#"{"test_type":"cv","vpp_mv":5000,"offset_mv":2500,"scan_rate_uv_s":15000}"#,
            r#"{"test_type":"cv","vpp_mv":-1,"offset_mv":2500,"scan_rate_uv_s":15000,"cycles":3}"#,
            r#"{"test_type":"cv","vpp_mv":5000,"offset_mv":2500,"scan_rate_uv_s":15000,"cycles":70000}"#,
            r#"{"test_type":"cccd","current_ua":-1,"shunt_mohm":4615000,"max_mv":2500,"min_mv":0,"cycles":30}"#,
            r#"[]"#,
            r#"not json"#,
        ];

        #[test]
        fn parses_each_variant() {
            assert_eq!(RoutineCommand::from_json(EIS_JSON).unwrap(), EIS);
            assert_eq!(RoutineCommand::from_json(CV_JSON).unwrap(), CV);
            assert_eq!(RoutineCommand::from_json(CCCD_JSON).unwrap(), CCCD);
            assert_eq!(RoutineCommand::from_json(CCCSD_JSON).unwrap(), CCCSD);
        }

        #[test]
        fn serializes_flat_tagged_json() {
            let value: serde_json::Value = serde_json::from_str(&CV.to_json().unwrap()).unwrap();

            assert_eq!(value["test_type"].as_str(), Some("cv"));
            assert_eq!(value["vpp_mv"].as_u64(), Some(5_000));
            assert_eq!(value["offset_mv"].as_i64(), Some(2_500));
            assert_eq!(value["scan_rate_uv_s"].as_u64(), Some(15_000));
            assert_eq!(value["cycles"].as_u64(), Some(3));
            assert!(value.get("Cv").is_none());
        }

        #[test]
        fn round_trips_json() {
            for command in [EIS, CV, CCCD, CCCSD] {
                let json = command.to_json().unwrap();
                assert_eq!(RoutineCommand::from_json(&json).unwrap(), command);
            }
        }

        #[test]
        fn rejects_invalid_json() {
            for json in INVALID_JSON {
                assert!(RoutineCommand::from_json(json).is_err(), "accepted: {json}");
            }
        }
    }
}
