//! Host link: JSON commands, `Ping`/`Pong`, telemetry lines, and `end`.
//!
//! USB CDC is the first transport. On an ESP32-S3 with the `native-usb`
//! feature it uses the USB Serial/JTAG peripheral; otherwise it uses the
//! console (UART0), which is the only option on classic ESP32.
//!
//! The legacy host contract is line oriented:
//!
//! ```text
//! host -> Ping        gateway -> Pong
//! host -> 1           gateway -> (nothing; arm the capture)
//! host -> end         gateway -> end
//! gateway -> current voltage time_ms[_freq]
//! gateway -> end      exactly once per run
//! ```
//!
//! JSON `RoutineCommand` lines still work for the new host. Logs must not be
//! written to this transport while a run is active.

use std::fmt::Write as _;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::Result;
#[cfg(all(feature = "native-usb", esp32s3))]
use esp_idf_svc::hal::delay::TickType;
use esp_idf_svc::hal::uart::UartDriver;
#[cfg(all(feature = "native-usb", esp32s3))]
use esp_idf_svc::hal::usb_serial::UsbSerialDriver;
use protocol::RoutineCommand;

use crate::hub::TelemetryHub;
use crate::state::{RunState, Terminal};
use crate::uart;

const MAX_COMMAND_LINE: usize = 512;
const POLL_INTERVAL: Duration = Duration::from_millis(10);
const BANNER: &str = "Serial REPL ready: Ping/Pong, JSON commands, telemetry";

trait HostTransport {
    /// One byte, or `None` when nothing is available right now.
    fn read_byte(&mut self) -> Result<Option<u8>>;

    fn write_all(&mut self, bytes: &[u8]) -> Result<()>;
}

#[cfg(not(all(feature = "native-usb", esp32s3)))]
struct ConsoleTransport {
    stdin: std::io::Stdin,
    stdout: std::io::Stdout,
}

#[cfg(not(all(feature = "native-usb", esp32s3)))]
impl ConsoleTransport {
    fn new() -> Self {
        Self {
            stdin: std::io::stdin(),
            stdout: std::io::stdout(),
        }
    }
}

#[cfg(not(all(feature = "native-usb", esp32s3)))]
impl HostTransport for ConsoleTransport {
    fn read_byte(&mut self) -> Result<Option<u8>> {
        use std::io::Read;

        let mut byte = [0u8; 1];

        match self.stdin.lock().read(&mut byte) {
            Ok(0) => Ok(None),
            Ok(_) => Ok(Some(byte[0])),
            Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => Ok(None),
            Err(error) => Err(error.into()),
        }
    }

    fn write_all(&mut self, bytes: &[u8]) -> Result<()> {
        use std::io::Write;

        self.stdout.write_all(bytes)?;
        self.stdout.flush()?;

        Ok(())
    }
}

#[cfg(all(feature = "native-usb", esp32s3))]
const WRITE_TIMEOUT: Duration = Duration::from_millis(100);

/// Consecutive timed-out writes before the rest of a line is dropped.
///
/// Without a bound, a host that stops draining the USB TX ring would block the
/// command loop forever.
#[cfg(all(feature = "native-usb", esp32s3))]
const WRITE_STALL_LIMIT: u32 = 5;

#[cfg(all(feature = "native-usb", esp32s3))]
struct UsbTransport(UsbSerialDriver<'static>);

#[cfg(all(feature = "native-usb", esp32s3))]
impl HostTransport for UsbTransport {
    fn read_byte(&mut self) -> Result<Option<u8>> {
        let mut byte = [0u8; 1];
        let read = self.0.read(&mut byte, 0)?;

        Ok(if read > 0 { Some(byte[0]) } else { None })
    }

    fn write_all(&mut self, bytes: &[u8]) -> Result<()> {
        if !self.0.is_connected() {
            // No host is attached; drop the line instead of blocking the link.
            return Ok(());
        }

        let timeout = TickType::from(WRITE_TIMEOUT).0;
        let mut offset = 0;
        let mut stalls = 0;

        while offset < bytes.len() {
            let written = self.0.write(&bytes[offset..], timeout)?;

            if written == 0 {
                if !self.0.is_connected() {
                    return Ok(());
                }

                stalls += 1;

                if stalls >= WRITE_STALL_LIMIT {
                    // The host stopped draining the TX ring. Drop the rest of
                    // this line; keeping the loop alive matters more.
                    return Ok(());
                }

                continue;
            }

            stalls = 0;
            offset += written;
        }

        Ok(())
    }
}

#[cfg(not(all(feature = "native-usb", esp32s3)))]
pub fn run(
    shared: Arc<Mutex<UartDriver<'static>>>,
    hub: Arc<TelemetryHub>,
    state: Arc<RunState>,
) -> Result<()> {
    host_loop(shared, hub, state, ConsoleTransport::new())
}

#[cfg(all(feature = "native-usb", esp32s3))]
pub fn run(
    shared: Arc<Mutex<UartDriver<'static>>>,
    hub: Arc<TelemetryHub>,
    state: Arc<RunState>,
    usb: UsbSerialDriver<'static>,
) -> Result<()> {
    host_loop(shared, hub, state, UsbTransport(usb))
}

fn host_loop<S: HostTransport>(
    shared: Arc<Mutex<UartDriver<'static>>>,
    hub: Arc<TelemetryHub>,
    state: Arc<RunState>,
    mut transport: S,
) -> Result<()> {
    log::info!("{BANNER}");

    let mut line = Vec::with_capacity(MAX_COMMAND_LINE);
    let mut overflow = false;
    let mut output = String::with_capacity(64);

    loop {
        let mut worked = false;

        // Detect a silent run before accepting a new command, so its terminal
        // marker is not lost when the host immediately starts another run.
        let _ = state.poll();

        if state.take_end().is_some() {
            flush_samples(&hub, &mut transport, &mut output)?;
            hub.clear();
            transport.write_all(b"end\n")?;
            worked = true;
        }

        // Commands first: `Ping` must beat any queued sample.
        for _ in 0..64 {
            let Some(byte) = transport.read_byte()? else {
                break;
            };

            worked = true;

            match byte {
                b'\n' => {
                    if !overflow {
                        handle_command(&shared, &hub, &state, &mut transport, &line)?;
                    }
                    line.clear();
                    overflow = false;
                }
                b'\r' => {}
                _ if overflow => {}
                _ if line.len() < MAX_COMMAND_LINE => line.push(byte),
                _ => {
                    line.clear();
                    overflow = true;
                    transport.write_all(b"{\"status\": \"LINE_TOO_LONG\"}\n")?;
                }
            }
        }

        // A partial command may be a `Ping`; do not interleave a sample first.
        let command_pending = !line.is_empty() || overflow;

        if state.is_running() {
            if !command_pending && flush_samples(&hub, &mut transport, &mut output)? {
                worked = true;
            }
        } else {
            // Idle samples are already counted and dropped by the run state.
            hub.clear();
        }

        if !worked {
            std::thread::sleep(POLL_INTERVAL);
        }
    }
}

/// Writes every queued sample and reports whether anything was written.
fn flush_samples(
    hub: &TelemetryHub,
    transport: &mut impl HostTransport,
    output: &mut String,
) -> Result<bool> {
    let mut wrote = false;

    while let Some(sample) = hub.pop() {
        output.clear();
        let _ = writeln!(output, "{sample}");
        transport.write_all(output.as_bytes())?;
        wrote = true;
    }

    Ok(wrote)
}

/// Ends the active run, if any, before a new capture replaces it.
///
/// Without this, starting a run while the previous one is still marked active
/// would clear its terminal marker and the host would never see its `end`.
fn end_active_run(
    hub: &TelemetryHub,
    state: &RunState,
    transport: &mut impl HostTransport,
) -> Result<()> {
    let stopped = state.stop(Terminal::Aborted);
    let pending = state.take_end().is_some();

    if stopped || pending {
        let mut output = String::with_capacity(64);
        flush_samples(hub, transport, &mut output)?;
        transport.write_all(b"end\n")?;
    }

    Ok(())
}

fn handle_command(
    shared: &Arc<Mutex<UartDriver<'static>>>,
    hub: &Arc<TelemetryHub>,
    state: &Arc<RunState>,
    transport: &mut impl HostTransport,
    line: &[u8],
) -> Result<()> {
    let Ok(text) = std::str::from_utf8(line) else {
        transport.write_all(b"{\"status\": \"BAD_JSON\"}\n")?;
        return Ok(());
    };
    let text = text.trim();

    if text.is_empty() {
        return Ok(());
    }

    match text {
        "Ping" => {
            transport.write_all(b"Pong\n")?;
        }
        "1" => {
            end_active_run(hub, state, transport)?;
            hub.clear();
            state.start(None);
        }
        "end" => {
            hub.clear();
            let _ = state.stop(Terminal::Aborted);

            // Consume any queued timeout marker so the main loop cannot emit a
            // second `end` for the same run.
            let _ = state.take_end();
            transport.write_all(b"end\n")?;
        }
        r#"{"command":"status"}"# => {
            let snapshot = state.snapshot();
            let stats = hub.stats();
            let last_error = match snapshot.last_error {
                Some(error) => format!("\"{error}\""),
                None => "null".to_owned(),
            };
            let terminal = match snapshot.terminal {
                Some(reason) => format!("\"{}\"", reason.as_str()),
                None => "null".to_owned(),
            };
            let last = match stats.last {
                Some(sample) => format!("\"{sample}\""),
                None => "null".to_owned(),
            };
            let response = format!(
                "{{\"status\":\"{}\",\"samples\":{},\"idle_samples\":{},\"hub_samples\":{},\"queued\":{},\"dropped\":{},\"elapsed_ms\":{},\"last\":{},\"last_error\":{},\"terminal\":{}}}\n",
                if snapshot.running { "RUNNING" } else { "IDLE" },
                snapshot.samples,
                snapshot.idle_samples,
                stats.samples,
                stats.queued,
                stats.dropped,
                snapshot.elapsed_ms,
                last,
                last_error,
                terminal,
            );

            transport.write_all(response.as_bytes())?;
        }
        r#"{"command":"abort"}"# => {
            hub.clear();
            let stopped = state.stop(Terminal::Aborted);
            let pending = state.take_end();

            if stopped || pending.is_some() {
                transport.write_all(b"end\n")?;
            } else {
                transport.write_all(b"{\"status\":\"IDLE\"}\n")?;
            }
        }
        _ => match RoutineCommand::from_json(text) {
            Ok(command) => {
                // A new routine replaces any active run. End it first so the
                // samples it already queued are not mistaken for the new run.
                end_active_run(hub, state, transport)?;

                let forwarded = uart::forward(shared, &command);

                if forwarded {
                    hub.clear();
                    state.start(Some(matches!(command, RoutineCommand::Eis { .. })));
                }

                let status = if forwarded {
                    "FORWARD_SUCCESS"
                } else {
                    "FORWARD_FAIL"
                };
                let response = format!("{{\"status\": \"{status}\"}}\n");
                transport.write_all(response.as_bytes())?;
            }
            Err(_) => transport.write_all(b"{\"status\": \"BAD_JSON\"}\n")?,
        },
    }

    Ok(())
}
