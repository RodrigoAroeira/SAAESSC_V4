//! I2C slave that receives the legacy ASCII telemetry stream.
//!
//! The measurement firmware is the I2C master and writes
//! `current voltage time_ms[_freq]\n` to 7-bit address `0x42`. This module
//! owns the byte stream, rebuilds lines, and hands parsed samples to the hub.
//! It never writes telemetry back to the master.

use std::sync::Arc;
use std::time::Duration;

use anyhow::Result;
use esp_idf_svc::hal::delay::TickType;
use esp_idf_svc::hal::gpio::AnyIOPin;
use esp_idf_svc::hal::i2c::{I2c, I2cSlaveConfig, I2cSlaveDriver};
use protocol::LineAssembler;

use crate::hub::TelemetryHub;
use crate::state::RunState;

/// Legacy 7-bit telemetry address. The STM32 HAL passes `0x42 << 1`.
pub const SLAVE_ADDRESS: u8 = 0x42;

/// Bytes drained per I2C read. Larger than the longest accepted line.
const RX_BUFFER: usize = 256;

/// How long a read waits before the line assembler is reset.
const READ_TIMEOUT: Duration = Duration::from_millis(100);

/// Runs the I2C slave forever.
///
/// The caller spawns this on its own thread because `read` blocks while it
/// waits for the master.
pub fn run(
    i2c: impl I2c + 'static,
    sda: AnyIOPin<'static>,
    scl: AnyIOPin<'static>,
    hub: Arc<TelemetryHub>,
    state: Arc<RunState>,
) -> Result<()> {
    let config = I2cSlaveConfig::new()
        .rx_buffer_length(RX_BUFFER)
        .tx_buffer_length(16);
    let mut driver = I2cSlaveDriver::new(i2c, sda, scl, SLAVE_ADDRESS, &config)?;

    log::info!("I2C telemetry slave listening on 0x{SLAVE_ADDRESS:02x}");

    let mut assembler = LineAssembler::new();
    let mut buffer = [0u8; RX_BUFFER];
    let timeout = TickType::from(READ_TIMEOUT).0;

    loop {
        match driver.read(&mut buffer, timeout) {
            Ok(count) => {
                for &byte in &buffer[..count] {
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
            }
            // The timeout also ends a partial line when the master goes quiet.
            Err(_) => assembler.reset(),
        }
    }
}
