//! Pure I2C slave transaction state.
//!
//! The STM32 IRQ handler feeds hardware events into [`SlaveLink`]. Status bytes
//! are reserved for the read phase of a command transaction; telemetry reads
//! are served from the queue by the caller when no status is pending.

use protocol::{CommandStatus, PACKET_LEN, Packet, RoutineCommand};

/// Direction of the current transaction, from the master's point of view.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Master writes a command packet to the slave.
    MasterWrite,
    /// Master reads a status byte or telemetry from the slave.
    MasterRead,
}

/// What the IRQ handler should do with a completed command packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandOutcome {
    /// Packet is incomplete; nothing to do yet.
    None,
    /// Valid command accepted; enqueue it for the routine runner.
    Accepted(RoutineCommand),
    /// Command rejected with the included status; do not enqueue it.
    Rejected(CommandStatus),
}

/// Command receive state and pending status byte, with no MCU dependencies.
#[derive(Debug)]
pub struct SlaveLink {
    rx_buf: Packet,
    rx_len: usize,
    pending_status: Option<CommandStatus>,
}

impl Default for SlaveLink {
    fn default() -> Self {
        Self::new()
    }
}

impl SlaveLink {
    pub const fn new() -> Self {
        Self {
            rx_buf: [0; PACKET_LEN],
            rx_len: 0,
            pending_status: None,
        }
    }

    /// Handles the address-matched event before data bytes are transferred.
    pub fn on_address(&mut self, direction: Direction) {
        match direction {
            Direction::MasterWrite => {
                self.rx_len = 0;
                self.pending_status = None;
            }
            Direction::MasterRead => {
                if self.rx_len > 0 && self.rx_len != PACKET_LEN {
                    // A truncated write followed by a read still gets a status
                    // reply instead of telemetry bytes.
                    self.pending_status = Some(CommandStatus::Invalid);
                }
            }
        }
    }

    /// Adds one received byte and completes the command when the packet is full.
    ///
    /// `busy` is the shared running flag. A valid packet received while busy is
    /// rejected with [`CommandStatus::Busy`] and never returned for enqueueing.
    pub fn push_rx_byte(&mut self, byte: u8, busy: bool) -> CommandOutcome {
        if self.rx_len >= PACKET_LEN {
            self.pending_status = Some(CommandStatus::Invalid);
            return CommandOutcome::Rejected(CommandStatus::Invalid);
        }

        self.rx_buf[self.rx_len] = byte;
        self.rx_len += 1;

        if self.rx_len < PACKET_LEN {
            return CommandOutcome::None;
        }

        match RoutineCommand::decode(self.rx_buf) {
            Ok(command) if !busy => {
                self.pending_status = Some(CommandStatus::Accepted);
                CommandOutcome::Accepted(command)
            }
            Ok(_) => self.reject(CommandStatus::Busy),
            Err(_) => self.reject(CommandStatus::Invalid),
        }
    }

    fn reject(&mut self, status: CommandStatus) -> CommandOutcome {
        self.pending_status = Some(status);
        CommandOutcome::Rejected(status)
    }

    /// Overrides the pending status, e.g. when the command channel is full.
    pub fn set_pending_status(&mut self, status: CommandStatus) {
        self.pending_status = Some(status);
    }

    /// Takes the status byte for a command read phase.
    ///
    /// `None` means the caller should serve telemetry from its TX queue.
    pub fn take_status_byte(&mut self) -> Option<u8> {
        self.pending_status.take().map(|status| status as u8)
    }

    /// Handles the stop condition at the end of a transaction.
    pub fn on_stop(&mut self) {
        if self.rx_len > 0 {
            if self.rx_len != PACKET_LEN {
                self.pending_status = Some(CommandStatus::Invalid);
            } else if self.pending_status.is_some() {
                // Complete write without a read phase: drop the status so it
                // cannot leak into the next telemetry read.
                self.pending_status = None;
            }
        }
        self.rx_len = 0;
    }

    /// Resets transaction state after a bus error.
    pub fn on_error(&mut self) {
        self.rx_len = 0;
        self.pending_status = None;
    }

    pub const fn rx_len(&self) -> usize {
        self.rx_len
    }

    pub const fn pending_status(&self) -> Option<CommandStatus> {
        self.pending_status
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CV: RoutineCommand = RoutineCommand::Cv {
        vpp_mv: 5_000,
        offset_mv: 2_500,
        scan_rate_uv_s: 15_000,
        cycles: 3,
    };

    fn feed(link: &mut SlaveLink, packet: Packet, busy: bool) -> CommandOutcome {
        let mut outcome = CommandOutcome::None;
        for byte in packet {
            outcome = link.push_rx_byte(byte, busy);
        }
        outcome
    }

    #[test]
    fn valid_idle_command_is_accepted_once() {
        let mut link = SlaveLink::new();
        link.on_address(Direction::MasterWrite);

        let packet = CV.encode();
        for (index, byte) in packet.into_iter().enumerate() {
            let outcome = link.push_rx_byte(byte, false);
            if index + 1 == PACKET_LEN {
                assert_eq!(outcome, CommandOutcome::Accepted(CV));
            } else {
                assert_eq!(outcome, CommandOutcome::None);
            }
        }

        assert_eq!(link.pending_status(), Some(CommandStatus::Accepted));
        assert_eq!(link.take_status_byte(), Some(0xA5));
        assert_eq!(link.take_status_byte(), None);
    }

    #[test]
    fn valid_busy_command_is_rejected_without_enqueue() {
        let mut link = SlaveLink::new();
        link.on_address(Direction::MasterWrite);

        assert_eq!(
            feed(&mut link, CV.encode(), true),
            CommandOutcome::Rejected(CommandStatus::Busy)
        );
        assert_eq!(link.pending_status(), Some(CommandStatus::Busy));
        assert_eq!(link.take_status_byte(), Some(0xB0));
    }

    #[test]
    fn bad_tag_is_invalid() {
        let mut packet = CV.encode();
        packet[0] = 99;

        let mut link = SlaveLink::new();
        link.on_address(Direction::MasterWrite);

        assert_eq!(
            feed(&mut link, packet, false),
            CommandOutcome::Rejected(CommandStatus::Invalid)
        );
        assert_eq!(link.take_status_byte(), Some(0xB1));
    }

    #[test]
    fn truncated_write_then_read_replies_invalid() {
        let mut link = SlaveLink::new();
        link.on_address(Direction::MasterWrite);
        for byte in [1, 2, 3] {
            assert_eq!(link.push_rx_byte(byte, false), CommandOutcome::None);
        }

        link.on_address(Direction::MasterRead);
        assert_eq!(link.pending_status(), Some(CommandStatus::Invalid));
        assert_eq!(link.take_status_byte(), Some(0xB1));
    }

    #[test]
    fn complete_write_without_read_does_not_leak_status() {
        let mut link = SlaveLink::new();
        link.on_address(Direction::MasterWrite);
        assert_eq!(
            feed(&mut link, CV.encode(), false),
            CommandOutcome::Accepted(CV)
        );

        link.on_stop();
        assert_eq!(link.pending_status(), None);
        assert_eq!(link.take_status_byte(), None);
        assert_eq!(link.rx_len(), 0);
    }

    #[test]
    fn repeated_start_read_consumes_status_once() {
        let mut link = SlaveLink::new();
        link.on_address(Direction::MasterWrite);
        assert_eq!(
            feed(&mut link, CV.encode(), false),
            CommandOutcome::Accepted(CV)
        );

        link.on_address(Direction::MasterRead);
        assert_eq!(link.take_status_byte(), Some(0xA5));
        assert_eq!(link.take_status_byte(), None);
    }

    #[test]
    fn extra_bytes_are_invalid_and_error_resets_state() {
        let mut link = SlaveLink::new();
        link.on_address(Direction::MasterWrite);
        for _ in 0..PACKET_LEN + 2 {
            let _ = link.push_rx_byte(0x00, false);
        }
        assert_eq!(link.pending_status(), Some(CommandStatus::Invalid));

        link.on_error();
        assert_eq!(link.rx_len(), 0);
        assert_eq!(link.pending_status(), None);
    }
}
