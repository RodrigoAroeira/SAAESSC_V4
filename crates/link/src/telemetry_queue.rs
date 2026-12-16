//! Queued ASCII telemetry bytes shared with the STM32 I2C TX path.

use core::fmt::Write as _;

use heapless::{Deque, String};
use protocol::{MAX_LINE, Telemetry};

/// Byte queue that drops the oldest complete line when full.
#[derive(Debug)]
pub struct TelemetryQueue<const CAP: usize> {
    bytes: Deque<u8, CAP>,
}

impl<const CAP: usize> Default for TelemetryQueue<CAP> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const CAP: usize> TelemetryQueue<CAP> {
    pub const fn new() -> Self {
        Self {
            bytes: Deque::new(),
        }
    }

    pub fn clear(&mut self) {
        self.bytes.clear();
    }

    /// Formats and queues one sample line.
    ///
    /// Returns `false` if the line cannot fit even after dropping old lines.
    pub fn push_sample(&mut self, sample: Telemetry) -> bool {
        let mut line = String::<{ MAX_LINE + 2 }>::new();
        if writeln!(line, "{sample}").is_err() {
            return false;
        }
        self.push_bytes(line.as_bytes())
    }

    /// Queues an already-formatted line, primarily for tests and diagnostics.
    pub fn push_line(&mut self, line: &str) -> bool {
        self.push_bytes(line.as_bytes())
    }

    fn push_bytes(&mut self, bytes: &[u8]) -> bool {
        while self.bytes.len() + bytes.len() > CAP && !self.bytes.is_empty() {
            while let Some(byte) = self.bytes.pop_front() {
                if byte == b'\n' {
                    break;
                }
            }
        }

        if self.bytes.len() + bytes.len() > CAP {
            return false;
        }

        for &byte in bytes {
            if self.bytes.push_back(byte).is_err() {
                return false;
            }
        }

        true
    }

    pub fn pop_byte(&mut self) -> Option<u8> {
        self.bytes.pop_front()
    }

    pub const fn len(&self) -> usize {
        self.bytes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.bytes.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(time_ms: u32) -> Telemetry {
        Telemetry::Sample {
            current_a: 0.125,
            voltage_v: 1.5,
            time_ms,
            frequency_hz: None,
        }
    }

    fn line(time_ms: u32) -> std::string::String {
        std::format!("{}\n", sample(time_ms))
    }

    fn drain<const CAP: usize>(queue: &mut TelemetryQueue<CAP>) -> std::string::String {
        let mut bytes = std::vec::Vec::new();
        while let Some(byte) = queue.pop_byte() {
            bytes.push(byte);
        }
        std::string::String::from_utf8(bytes).expect("queued bytes are ASCII")
    }

    #[test]
    fn lines_are_queued_in_order() {
        let mut queue = TelemetryQueue::<64>::new();
        assert!(queue.push_sample(sample(1)));
        assert!(queue.push_sample(sample(2)));

        assert!(!queue.is_empty());
        assert_eq!(queue.len(), line(1).len() + line(2).len());
        assert_eq!(drain(&mut queue), line(1) + &line(2));
    }

    #[test]
    fn overflow_drops_oldest_complete_line() {
        let mut queue = TelemetryQueue::<32>::new();
        assert!(queue.push_sample(sample(1)));
        assert!(queue.push_sample(sample(2)));
        assert!(queue.push_sample(sample(3)));

        let drained = drain(&mut queue);
        assert_eq!(drained, line(2) + &line(3));
        assert!(!drained.contains(&line(1)));
    }

    #[test]
    fn partial_line_is_never_left_at_the_front() {
        let mut queue = TelemetryQueue::<20>::new();
        assert!(queue.push_sample(sample(1)));
        for _ in 0..3 {
            let _ = queue.pop_byte();
        }
        assert!(!queue.is_empty());

        assert!(queue.push_sample(sample(2)));
        assert_eq!(drain(&mut queue), line(2));
    }

    #[test]
    fn line_too_large_for_queue_is_dropped_whole() {
        let mut queue = TelemetryQueue::<4>::new();
        assert!(!queue.push_sample(sample(1)));
        assert!(queue.is_empty());
    }

    #[test]
    fn clear_discards_everything() {
        let mut queue = TelemetryQueue::<64>::new();
        assert!(queue.push_line("partial"));
        queue.clear();
        assert!(queue.is_empty());
    }
}
