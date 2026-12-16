//! I2C master link to the STM32 measurement firmware (7-bit address `0x42`).
//!
//! All communication with the STM32 runs over this single I2C bus:
//! - Commands: `write_read` sends the 24-byte [`RoutineCommand`] packet and
//!   reads back one [`CommandStatus`] byte in one repeated-start transaction.
//! - Telemetry: a background worker polls the slave in `POLL_CHUNK`-sized
//!   reads for pending ASCII lines (`current voltage time_ms[_freq]\n`),
//!   ignoring `0x00` idle padding bytes.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::Result;
use esp_idf_svc::hal::delay::TickType;
use esp_idf_svc::hal::gpio::AnyIOPin;
use esp_idf_svc::hal::i2c::{I2c, I2cConfig, I2cDriver};
use esp_idf_svc::hal::units::FromValueType;
use protocol::{CommandStatus, LineAssembler, POLL_CHUNK, RoutineCommand};

use crate::hub::TelemetryHub;
use crate::state::RunState;

/// 7-bit I2C address of the STM32 measurement slave.
pub const SLAVE_ADDRESS: u8 = 0x42;

/// Bus clock speed (matches STM32 `MX_I2C1_Init` `ClockSpeed = 100000`).
const I2C_FREQ_KHZ: u32 = 100;

/// Transaction timeout for command dispatch and telemetry reads.
const IO_TIMEOUT: Duration = Duration::from_millis(100);

/// Polling cadence while a measurement run is active.
const ACTIVE_POLL_INTERVAL: Duration = Duration::from_millis(5);

/// Polling cadence while idle (drains any trailing bytes from the slave).
const IDLE_POLL_INTERVAL: Duration = Duration::from_millis(50);

pub type SharedI2c = Arc<Mutex<I2cDriver<'static>>>;

pub fn open(
    i2c: impl I2c + 'static,
    sda: AnyIOPin<'static>,
    scl: AnyIOPin<'static>,
) -> Result<SharedI2c> {
    let config = I2cConfig::new().baudrate(I2C_FREQ_KHZ.kHz().into());
    let driver = I2cDriver::new(i2c, sda, scl, &config)?;

    log::info!("I2C master ready (target=0x{SLAVE_ADDRESS:02x}, {I2C_FREQ_KHZ} kHz)");

    Ok(Arc::new(Mutex::new(driver)))
}

/// Outcome of forwarding one command to the STM32.
///
/// The first three variants are status bytes returned by the slave. `Io` means
/// the transaction failed locally (bus lock, timeout, missing or unknown byte)
/// and is not a STM32 status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandResult {
    Accepted,
    Busy,
    Invalid,
    Io,
}

impl CommandResult {
    /// Host-facing status name used by the serial and HTTP front ends.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Accepted => "FORWARD_SUCCESS",
            Self::Busy => "BUSY",
            Self::Invalid => "INVALID",
            Self::Io => "IO_ERROR",
        }
    }
}

/// Sends a 24-byte [`RoutineCommand`] and returns the typed command result.
pub fn send_command(bus: &SharedI2c, cmd: &RoutineCommand) -> CommandResult {
    let Ok(mut driver) = bus.lock() else {
        return CommandResult::Io;
    };

    let packet = cmd.encode();
    let mut status = [0u8; 1];
    let timeout = TickType::from(IO_TIMEOUT).0;

    if let Err(error) = driver.write_read(SLAVE_ADDRESS, &packet, &mut status, timeout) {
        log::warn!("command write_read failed: {error:?}");
        return CommandResult::Io;
    }

    match CommandStatus::try_from(status[0]) {
        Ok(CommandStatus::Accepted) => CommandResult::Accepted,
        Ok(CommandStatus::Busy) => CommandResult::Busy,
        Ok(CommandStatus::Invalid) => CommandResult::Invalid,
        Err(_) => {
            log::warn!("unknown command status byte 0x{:02x}", status[0]);
            CommandResult::Io
        }
    }
}

/// Polls the STM32 slave forever and feeds parsed lines into [`TelemetryHub`].
pub fn run_telemetry_poller(bus: SharedI2c, hub: Arc<TelemetryHub>, state: Arc<RunState>) {
    let mut assembler = LineAssembler::new();
    let mut buffer = [0u8; POLL_CHUNK];
    let timeout = TickType::from(IO_TIMEOUT).0;

    loop {
        let read_result = {
            let Ok(mut driver) = bus.lock() else {
                assembler.reset();
                std::thread::sleep(IDLE_POLL_INTERVAL);
                continue;
            };
            driver.read(SLAVE_ADDRESS, &mut buffer, timeout)
        };

        let mut got_data = false;

        if read_result.is_ok() {
            for &byte in &buffer {
                // The slave pads unread tail bytes with NUL when its TX ring
                // has fewer than `POLL_CHUNK` bytes queued.
                if byte == 0x00 {
                    continue;
                }

                got_data = true;

                let Some(event) = assembler.push(byte) else {
                    continue;
                };

                match event {
                    Ok(sample) => {
                        if state.record_sample(&sample) {
                            hub.push(sample);
                        }
                    }
                    Err(_) => state.note_error("telemetry line rejected"),
                }
            }
        } else {
            // A failed read leaves stale bytes in the buffer. Drop any partial
            // line instead of joining it to the next successful read.
            assembler.reset();
        }

        if !got_data {
            let sleep_for = if state.is_running() {
                ACTIVE_POLL_INTERVAL
            } else {
                IDLE_POLL_INTERVAL
            };
            std::thread::sleep(sleep_for);
        }
    }
}
