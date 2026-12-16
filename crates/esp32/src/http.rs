use std::sync::Arc;

use embedded_svc::http::Headers;
use esp_idf_svc::http::Method;
use esp_idf_svc::http::server::{Configuration as ServerConfig, EspHttpServer};
use esp_idf_svc::io::{Read, Write};
use protocol::RoutineCommand;

use crate::hub::TelemetryHub;
use crate::i2c_bus::{self, CommandResult, SharedI2c};
use crate::state::RunState;

const MAX_BODY: usize = 256;
const RESP_ACCEPTED: &[u8] = br#"{"status": "FORWARD_SUCCESS"}"#;
const RESP_BUSY: &[u8] = br#"{"status": "BUSY"}"#;
const RESP_INVALID: &[u8] = br#"{"status": "INVALID"}"#;
const RESP_IO: &[u8] = br#"{"status": "IO_ERROR"}"#;

pub fn start(
    bus: SharedI2c,
    hub: Arc<TelemetryHub>,
    state: Arc<RunState>,
) -> anyhow::Result<EspHttpServer<'static>> {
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
            CommandResult::Accepted => {
                hub.clear();
                state.start(Some(matches!(command, RoutineCommand::Eis { .. })));
                RESP_ACCEPTED
            }
            CommandResult::Busy => RESP_BUSY,
            CommandResult::Invalid => RESP_INVALID,
            CommandResult::Io => RESP_IO,
        };

        req.into_ok_response()?.write_all(payload)?;

        Ok(())
    })?;

    log::info!("HTTP listening on port 80");

    Ok(server)
}
