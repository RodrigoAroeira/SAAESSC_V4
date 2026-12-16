//! Run state shared by the host link and the I2C receiver.
//!
//! v0 has no completion frame from the measurement firmware. The gateway marks
//! a run finished on an explicit host stop or after telemetry goes quiet. The
//! pure state machine lives in `link::RunMachine`; this wrapper supplies a
//! monotonic millisecond clock and a std mutex.

use std::sync::{Mutex, OnceLock};
use std::time::Instant;

use link::RunMachine;
pub use link::{Snapshot, Terminal};
use protocol::Telemetry;

static CLOCK_START: OnceLock<Instant> = OnceLock::new();

fn now_ms() -> u64 {
    let start = CLOCK_START.get_or_init(Instant::now);
    start.elapsed().as_millis() as u64
}

/// Thread-safe run state.
pub struct RunState {
    inner: Mutex<RunMachine>,
}

impl Default for RunState {
    fn default() -> Self {
        Self::new()
    }
}

impl RunState {
    pub fn new() -> Self {
        Self {
            inner: Mutex::new(RunMachine::new(now_ms())),
        }
    }

    /// Arms a capture, replacing any previous run.
    ///
    /// [`Self::restart`] should be used when replacing an active run: it keeps
    /// the pending terminal `end` for the host link to emit.
    pub fn start(&self, expects_frequency: Option<bool>) {
        let now = now_ms();
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .start(expects_frequency, now);
    }

    /// Ends the active run and arms a replacement without losing its `end`.
    ///
    /// Used by the HTTP front end, which has no serial writer of its own. The
    /// host link emits the queued `end` on its next pass.
    pub fn restart(&self, expects_frequency: Option<bool>, reason: Terminal) -> bool {
        let now = now_ms();
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .restart(expects_frequency, reason, now)
    }

    /// Records a parsed sample and reports whether it belongs to the active run.
    pub fn record_sample(&self, sample: &Telemetry) -> bool {
        let (_, _, _, frequency_hz) = sample.sample();
        let now = now_ms();
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .record_sample(frequency_hz.is_some(), now)
    }

    pub fn note_error(&self, error: &'static str) {
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .note_error(error);
    }

    /// Stops an active run and queues exactly one `end` marker.
    pub fn stop(&self, reason: Terminal) -> bool {
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .stop(reason)
    }

    /// Returns and clears one queued terminal marker.
    ///
    /// The host link turns this into the single `end\n` line of a run.
    pub fn take_end(&self) -> Option<Terminal> {
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .take_end()
    }

    /// Stops a silent run after the 3 s telemetry quiet period.
    pub fn poll(&self) -> Option<Terminal> {
        let now = now_ms();
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .poll(now, link::TELEMETRY_TIMEOUT_MS)
    }

    pub fn is_running(&self) -> bool {
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .is_running()
    }

    pub fn snapshot(&self) -> Snapshot {
        let now = now_ms();
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .snapshot(now)
    }
}
