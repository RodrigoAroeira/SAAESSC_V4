use std::sync::Arc;

use embedded_svc::http::Headers;
use esp_idf_svc::http::Method;
use esp_idf_svc::http::server::{Configuration as ServerConfig, EspHttpServer};
use esp_idf_svc::io::{Read, Write};
use protocol::{CommandStatus, RoutineCommand};

use crate::i2c_bus::{self, CommandResult, SharedI2c};
use crate::state::{RunState, Terminal};

const MAX_BODY: usize = 256;
const RESP_ACCEPTED: &[u8] = br#"{"status": "FORWARD_SUCCESS"}"#;
const RESP_BUSY: &[u8] = br#"{"status": "BUSY"}"#;
const RESP_INVALID: &[u8] = br#"{"status": "INVALID"}"#;
const RESP_IO: &[u8] = br#"{"status": "IO_ERROR"}"#;

pub fn start(bus: SharedI2c, state: Arc<RunState>) -> anyhow::Result<EspHttpServer<'static>> {
    let mut server = EspHttpServer::new(&ServerConfig {
        // JSON parsing needs more stack than the default handler stack.
        stack_size: 10240,
        ..Default::default()
    })?;

    server.fn_handler::<anyhow::Error, _>("/api/run-test", Method::Post, move |mut req| {
        let len = req.content_len().unwrap_or(0) as usize;

        if len == 0 || len > MAX_BODY {
            req.into_status_response(413)?.write_all(RESP_INVALID)?;
            return Ok(());
        }

        let mut body = vec![0u8; len];
        req.read_exact(&mut body)?;

        let Some(command) = std::str::from_utf8(&body)
            .ok()
            .and_then(|text| RoutineCommand::from_json(text).ok())
        else {
            req.into_ok_response()?.write_all(RESP_INVALID)?;
            return Ok(());
        };

        let payload = match i2c_bus::send_command(&bus, &command) {
            CommandResult::Status(CommandStatus::Accepted) => {
                // End the previous run without clearing its queued telemetry.
                // The serial host link flushes that telemetry and emits the
                // single `end` on its next pass.
                state.restart(
                    Some(matches!(command, RoutineCommand::Eis { .. })),
                    Terminal::Aborted,
                );
                RESP_ACCEPTED
            }
            CommandResult::Status(CommandStatus::Busy) => RESP_BUSY,
            CommandResult::Status(CommandStatus::Invalid) => RESP_INVALID,
            CommandResult::Io => RESP_IO,
        };

        req.into_ok_response()?.write_all(payload)?;

        Ok(())
    })?;

    log::info!("HTTP listening on port 80");

    Ok(server)
}
