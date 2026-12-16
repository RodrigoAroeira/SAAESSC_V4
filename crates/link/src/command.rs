//! Master-side command result, independent of the ESP-IDF I2C driver.

use protocol::CommandStatus;

/// Outcome of forwarding one command to the STM32.
///
/// `Status` carries a status byte returned by the slave. `Io` means the
/// transaction failed locally (bus lock, timeout, missing or unknown byte)
/// and is not a STM32 status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandResult {
    Status(CommandStatus),
    Io,
}

impl CommandResult {
    /// Host-facing status name used by the serial and HTTP front ends.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Status(CommandStatus::Accepted) => "FORWARD_SUCCESS",
            Self::Status(CommandStatus::Busy) => "BUSY",
            Self::Status(CommandStatus::Invalid) => "INVALID",
            Self::Io => "IO_ERROR",
        }
    }

    /// Maps one received status byte, treating unknown bytes as local I/O errors.
    pub fn from_status_byte(byte: u8) -> Self {
        CommandStatus::try_from(byte).map_or(Self::Io, Self::Status)
    }

    pub const fn is_accepted(self) -> bool {
        matches!(self, Self::Status(CommandStatus::Accepted))
    }
}

impl From<CommandStatus> for CommandResult {
    fn from(status: CommandStatus) -> Self {
        Self::Status(status)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maps_known_status_bytes() {
        assert_eq!(
            CommandResult::from_status_byte(0xA5),
            CommandResult::Status(CommandStatus::Accepted)
        );
        assert_eq!(
            CommandResult::from_status_byte(0xB0),
            CommandResult::Status(CommandStatus::Busy)
        );
        assert_eq!(
            CommandResult::from_status_byte(0xB1),
            CommandResult::Status(CommandStatus::Invalid)
        );
    }

    #[test]
    fn unknown_or_missing_byte_is_io_error() {
        assert_eq!(CommandResult::from_status_byte(0x00), CommandResult::Io);
        assert_eq!(CommandResult::from_status_byte(0xA6), CommandResult::Io);
        assert_eq!(
            CommandResult::from(CommandStatus::Accepted),
            CommandResult::Status(CommandStatus::Accepted)
        );
        assert!(CommandResult::Status(CommandStatus::Accepted).is_accepted());
        assert!(!CommandResult::Io.is_accepted());
    }

    #[test]
    fn host_strings_are_stable() {
        assert_eq!(
            CommandResult::Status(CommandStatus::Accepted).as_str(),
            "FORWARD_SUCCESS"
        );
        assert_eq!(CommandResult::Status(CommandStatus::Busy).as_str(), "BUSY");
        assert_eq!(
            CommandResult::Status(CommandStatus::Invalid).as_str(),
            "INVALID"
        );
        assert_eq!(CommandResult::Io.as_str(), "IO_ERROR");
    }
}
