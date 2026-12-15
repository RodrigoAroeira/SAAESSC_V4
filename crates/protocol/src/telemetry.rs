//! Legacy ASCII telemetry sample line.
//!
//! The measurement firmware formats one line per sample:
//!
//! ```text
//! current voltage time_ms
//! current voltage time_ms frequency_hz   (EIS only)
//! ```
//!
//! The gateway assembles newline-terminated lines with [`LineAssembler`],
//! parses the fields, and forwards the canonical form to the host. Parsing is
//! pure, allocation-free, and never panics on arbitrary bytes.

use core::fmt;

/// Longest accepted sample line, excluding the line terminator.
pub const MAX_LINE: usize = 96;

/// Number of bytes the ESP32 polls from the STM32 in one telemetry read.
///
/// The STM32 serves queued telemetry bytes and pads the remainder with `0x00`
/// when fewer bytes are available. Callers must skip `0x00` padding bytes.
pub const POLL_CHUNK: usize = 64;

/// One telemetry value carried from the measurement firmware to the host.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Telemetry {
    /// A raw measurement sample.
    Sample {
        /// Measured or sourced current, in amperes.
        current_a: f32,
        /// Measured cell voltage, in volts.
        voltage_v: f32,
        /// Milliseconds since the routine started.
        time_ms: u32,
        /// Excitation frequency for an EIS point, in hertz.
        frequency_hz: Option<f32>,
    },
}

/// Error returned when an ASCII telemetry line cannot be parsed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TelemetryError {
    /// The line contains only whitespace.
    Empty,
    /// The line is longer than [`MAX_LINE`].
    LineTooLong,
    /// The line does not have three or four fields.
    FieldCount(usize),
    /// A field is not a valid decimal or integer.
    InvalidNumber,
    /// A floating-point field is `NaN` or infinite.
    NotFinite,
    /// The time field is not an unsigned 32-bit integer.
    InvalidTime,
    /// The EIS frequency is zero or negative.
    FrequencyNotPositive,
}

impl fmt::Display for TelemetryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Empty => f.write_str("empty telemetry line"),
            Self::LineTooLong => write!(f, "telemetry line exceeds {MAX_LINE} bytes"),
            Self::FieldCount(count) => write!(f, "expected 3 or 4 fields, found {count}"),
            Self::InvalidNumber => f.write_str("invalid decimal field"),
            Self::NotFinite => f.write_str("non-finite decimal field"),
            Self::InvalidTime => f.write_str("invalid unsigned time field"),
            Self::FrequencyNotPositive => f.write_str("frequency must be positive"),
        }
    }
}

impl core::error::Error for TelemetryError {}

impl Telemetry {
    /// Returns the sample fields, if this is a sample.
    pub fn sample(&self) -> (f32, f32, u32, Option<f32>) {
        match *self {
            Self::Sample {
                current_a,
                voltage_v,
                time_ms,
                frequency_hz,
            } => (current_a, voltage_v, time_ms, frequency_hz),
        }
    }
}

impl fmt::Display for Telemetry {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (current_a, voltage_v, time_ms, frequency_hz) = self.sample();
        write!(f, "{current_a:.3} {voltage_v:.3} {time_ms}")?;

        if let Some(frequency_hz) = frequency_hz {
            write!(f, " {frequency_hz:.3}")?;
        }

        Ok(())
    }
}

/// Parses one ASCII telemetry line.
///
/// Three fields produce a normal sample; four fields produce an EIS sample.
/// Leading and trailing whitespace is ignored, including `\r`.
pub fn parse_line(line: &[u8]) -> Result<Telemetry, TelemetryError> {
    if line.len() > MAX_LINE {
        return Err(TelemetryError::LineTooLong);
    }

    let mut fields = [None; 4];
    let mut count = 0;
    let mut index = 0;

    while index < line.len() {
        while index < line.len() && line[index].is_ascii_whitespace() {
            index += 1;
        }

        if index == line.len() {
            break;
        }

        let start = index;
        while index < line.len() && !line[index].is_ascii_whitespace() {
            index += 1;
        }

        if count == fields.len() {
            return Err(TelemetryError::FieldCount(count + 1));
        }

        fields[count] = Some(&line[start..index]);
        count += 1;
    }

    if count == 0 {
        return Err(TelemetryError::Empty);
    }

    if count != 3 && count != 4 {
        return Err(TelemetryError::FieldCount(count));
    }

    let field = |index: usize| fields[index].ok_or(TelemetryError::FieldCount(count));
    let current_a = parse_decimal(field(0)?)?;
    let voltage_v = parse_decimal(field(1)?)?;
    let time_ms = parse_time(field(2)?)?;

    let frequency_hz = if count == 4 {
        let frequency_hz = parse_decimal(field(3)?)?;

        if frequency_hz <= 0.0 {
            return Err(TelemetryError::FrequencyNotPositive);
        }

        Some(frequency_hz)
    } else {
        None
    };

    Ok(Telemetry::Sample {
        current_a,
        voltage_v,
        time_ms,
        frequency_hz,
    })
}

fn parse_decimal(bytes: &[u8]) -> Result<f32, TelemetryError> {
    let text = core::str::from_utf8(bytes).map_err(|_| TelemetryError::InvalidNumber)?;
    let value = text
        .parse::<f32>()
        .map_err(|_| TelemetryError::InvalidNumber)?;

    if !value.is_finite() {
        return Err(TelemetryError::NotFinite);
    }

    Ok(value)
}

fn parse_time(bytes: &[u8]) -> Result<u32, TelemetryError> {
    let text = core::str::from_utf8(bytes).map_err(|_| TelemetryError::InvalidTime)?;
    text.parse::<u32>().map_err(|_| TelemetryError::InvalidTime)
}

/// Rebuilds newline-terminated lines from a byte stream.
///
/// The assembler owns the framing boundary, so [`parse_line`] only sees one
/// complete line. Empty and whitespace-only lines are ignored. A line longer
/// than [`MAX_LINE`] produces one [`TelemetryError::LineTooLong`] when its
/// terminator arrives, then the assembler resynchronizes on the next line.
#[derive(Clone)]
pub struct LineAssembler {
    buffer: [u8; MAX_LINE],
    len: usize,
    overflow: bool,
}

impl Default for LineAssembler {
    fn default() -> Self {
        Self::new()
    }
}

impl LineAssembler {
    /// Creates an empty assembler.
    pub const fn new() -> Self {
        Self {
            buffer: [0; MAX_LINE],
            len: 0,
            overflow: false,
        }
    }

    /// Discards a partial line, for example after an idle timeout.
    pub fn reset(&mut self) {
        self.len = 0;
        self.overflow = false;
    }

    /// Consumes one byte and returns a parsed line when the byte completes one.
    ///
    /// `None` means the byte was stored or the line was blank. A completed line
    /// returns `Some(Ok(_))` for a sample and `Some(Err(_))` for a rejected
    /// line.
    pub fn push(&mut self, byte: u8) -> Option<Result<Telemetry, TelemetryError>> {
        if byte == b'\n' {
            let line = &self.buffer[..self.len];
            let event = if self.overflow {
                Some(Err(TelemetryError::LineTooLong))
            } else if line.iter().all(|byte| byte.is_ascii_whitespace()) {
                None
            } else {
                Some(parse_line(line))
            };

            self.reset();
            return event;
        }

        if self.overflow {
            return None;
        }

        if self.len < MAX_LINE {
            self.buffer[self.len] = byte;
            self.len += 1;
        } else {
            self.overflow = true;
        }

        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(line: &[u8]) -> Telemetry {
        parse_line(line).expect("valid telemetry line")
    }

    #[test]
    fn parses_three_fields() {
        assert_eq!(
            sample(b"0.203 2.500 12345"),
            Telemetry::Sample {
                current_a: 0.203,
                voltage_v: 2.500,
                time_ms: 12_345,
                frequency_hz: None,
            }
        );
    }

    #[test]
    fn parses_four_fields() {
        assert_eq!(
            sample(b"0.203 2.500 12345 1000.0"),
            Telemetry::Sample {
                current_a: 0.203,
                voltage_v: 2.500,
                time_ms: 12_345,
                frequency_hz: Some(1_000.0),
            }
        );
    }

    #[test]
    fn ignores_surrounding_whitespace() {
        assert_eq!(
            sample(b" \t 0.203   2.500\t12345 \r\n"),
            Telemetry::Sample {
                current_a: 0.203,
                voltage_v: 2.500,
                time_ms: 12_345,
                frequency_hz: None,
            }
        );
    }

    #[test]
    fn accepts_crlf_like_input() {
        assert_eq!(
            sample(b"0.1 1.0 1 2.0\r"),
            Telemetry::Sample {
                current_a: 0.1,
                voltage_v: 1.0,
                time_ms: 1,
                frequency_hz: Some(2.0),
            }
        );
    }

    #[test]
    fn rejects_wrong_field_counts() {
        let lines: [&[u8]; 6] = [
            b"",
            b" ",
            b"0.1",
            b"0.1 1.0",
            b"0.1 1.0 1 2.0 3.0",
            b"0.1 1.0 1 2.0 3.0 4.0",
        ];

        for line in lines {
            assert!(
                matches!(
                    parse_line(line),
                    Err(TelemetryError::Empty | TelemetryError::FieldCount(_))
                ),
                "accepted {line:?}"
            );
        }
    }

    #[test]
    fn rejects_non_finite_values() {
        let lines: [&[u8]; 5] = [
            b"NaN 1.0 1",
            b"0.1 NaN 1",
            b"0.1 inf 1",
            b"0.1 1.0 1 NaN",
            b"0.1 1.0 1 inf",
        ];

        for line in lines {
            assert_eq!(parse_line(line), Err(TelemetryError::NotFinite), "{line:?}");
        }
    }

    #[test]
    fn rejects_invalid_numbers() {
        let lines: [&[u8]; 4] = [b"x 1.0 1", b"0.1 y 1", b"0.1 1.0 1 z", b"0.1 1.0 1 2.0x"];

        for line in lines {
            assert_eq!(
                parse_line(line),
                Err(TelemetryError::InvalidNumber),
                "{line:?}"
            );
        }
    }

    #[test]
    fn rejects_invalid_time() {
        let lines: [&[u8]; 4] = [
            b"0.1 1.0 -1",
            b"0.1 1.0 1.5",
            b"0.1 1.0 4294967296",
            b"0.1 1.0 x",
        ];

        for line in lines {
            assert_eq!(
                parse_line(line),
                Err(TelemetryError::InvalidTime),
                "{line:?}"
            );
        }
    }

    #[test]
    fn rejects_non_positive_frequency() {
        let lines: [&[u8]; 2] = [b"0.1 1.0 1 0", b"0.1 1.0 1 -1.0"];

        for line in lines {
            assert_eq!(
                parse_line(line),
                Err(TelemetryError::FrequencyNotPositive),
                "{line:?}"
            );
        }
    }

    #[test]
    fn rejects_oversized_line() {
        let line = [b'0'; MAX_LINE + 1];
        assert_eq!(parse_line(&line), Err(TelemetryError::LineTooLong));
    }

    #[test]
    fn rejects_concatenated_samples() {
        assert!(matches!(
            parse_line(b"0.1 1.0 10 0.2 1.1 11"),
            Err(TelemetryError::FieldCount(_))
        ));
    }

    #[test]
    fn does_not_panic_on_arbitrary_bytes() {
        for byte in 0..=u8::MAX {
            let line = [b'0', b'.', b'1', b' ', b'1', b'.', b'0', b' ', byte, byte];
            let _ = parse_line(&line);
        }

        let _ = parse_line(&[0xFF, 0x00, 0x7F, b'\r', b'\n']);
    }

    #[test]
    fn display_round_trips() {
        use std::string::ToString;

        let three = sample(b"0.203 2.500 12345");
        assert_eq!(three.to_string(), "0.203 2.500 12345");
        assert_eq!(parse_line(three.to_string().as_bytes()), Ok(three));

        let four = sample(b"0.203 2.500 12345 1000.0");
        assert_eq!(four.to_string(), "0.203 2.500 12345 1000.000");
        assert_eq!(parse_line(four.to_string().as_bytes()), Ok(four));
    }

    #[test]
    fn error_implements_error() {
        fn assert_error<E: core::error::Error>() {}
        assert_error::<TelemetryError>();
    }

    fn push_all(
        assembler: &mut LineAssembler,
        bytes: &[u8],
    ) -> Vec<Result<Telemetry, TelemetryError>> {
        let mut events = Vec::new();

        for &byte in bytes {
            if let Some(event) = assembler.push(byte) {
                events.push(event);
            }
        }

        events
    }

    #[test]
    fn assembler_parses_newline_terminated_lines() {
        let mut assembler = LineAssembler::new();
        let events = push_all(&mut assembler, b"0.1 1.0 10\r\n0.2 1.1 11 50.0\n");

        assert_eq!(
            events,
            vec![Ok(sample(b"0.1 1.0 10")), Ok(sample(b"0.2 1.1 11 50.0")),]
        );
    }

    #[test]
    fn assembler_ignores_blank_lines() {
        let mut assembler = LineAssembler::new();

        assert!(push_all(&mut assembler, b"\n\r\n   \n\t \n").is_empty());
    }

    #[test]
    fn assembler_accepts_exactly_max_line() {
        let mut line = [b' '; MAX_LINE];
        line[..9].copy_from_slice(b"0.1 1.0 1");

        let mut input = line.to_vec();
        input.push(b'\n');

        let mut assembler = LineAssembler::new();
        let events = push_all(&mut assembler, &input);

        assert_eq!(events, vec![Ok(sample(b"0.1 1.0 1"))]);
    }

    #[test]
    fn assembler_reports_overflow_once_and_resynchronizes() {
        let mut assembler = LineAssembler::new();

        for _ in 0..=MAX_LINE {
            assert!(assembler.push(b'0').is_none());
        }

        assert_eq!(
            assembler.push(b'\n'),
            Some(Err(TelemetryError::LineTooLong))
        );

        let events = push_all(&mut assembler, b"0.2 1.2 20\n");
        assert_eq!(events, vec![Ok(sample(b"0.2 1.2 20"))]);
    }

    #[test]
    fn assembler_reset_discards_partial_line() {
        let mut assembler = LineAssembler::new();

        for &byte in b"0.1 1.0" {
            assert!(assembler.push(byte).is_none());
        }

        assembler.reset();

        let events = push_all(&mut assembler, b"0.3 1.3 30\n");
        assert_eq!(events, vec![Ok(sample(b"0.3 1.3 30"))]);
    }

    #[test]
    fn assembler_does_not_panic_on_arbitrary_bytes() {
        for byte in 0..=u8::MAX {
            let mut assembler = LineAssembler::new();
            let _ = push_all(&mut assembler, &[byte, b'\n']);
        }

        let mut assembler = LineAssembler::new();
        let _ = push_all(&mut assembler, &[0xFF, 0x00, 0x7F, b'\n']);
    }
}
