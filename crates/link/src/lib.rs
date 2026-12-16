#![no_std]

//! Host-testable link and run-state logic shared by the two MCUs.
//!
//! This crate contains no MCU drivers or ESP-IDF dependencies. The ESP32 master
//! maps slave status bytes to host-facing results, and the STM32 slave keeps the
//! command/RX and telemetry/TX state machines here so both can be tested with
//! `cargo test -p link`.

#[cfg(test)]
extern crate std;

pub mod command;
pub mod run;
pub mod slave;
pub mod telemetry_queue;

pub use command::CommandResult;
pub use run::{RunMachine, Snapshot, TELEMETRY_TIMEOUT_MS, Terminal};
pub use slave::{CommandOutcome, Direction, SlaveLink};
pub use telemetry_queue::TelemetryQueue;
