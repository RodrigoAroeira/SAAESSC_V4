//! Run state shared by the host link and the I2C receiver.
//!
//! v0 has no completion frame from the measurement firmware. The gateway marks
//! a run finished on an explicit host stop or after telemetry goes quiet.

use std::sync::Mutex;
use std::time::{Duration, Instant};

use protocol::Telemetry;

/// Telemetry quiet period that ends a run.
pub const TELEMETRY_TIMEOUT: Duration = Duration::from_millis(3_000);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Terminal {
    Aborted,
    Timeout,
}

impl Terminal {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Aborted => "ABORTED",
            Self::Timeout => "TIMEOUT",
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Snapshot {
    pub running: bool,
    pub samples: u64,
    pub idle_samples: u64,
    pub elapsed_ms: u64,
    pub last_error: Option<&'static str>,
    pub terminal: Option<Terminal>,
}

struct Inner {
    running: bool,
    samples: u64,
    idle_samples: u64,
    started: Instant,
    last_sample: Instant,
    last_error: Option<&'static str>,
    terminal: Option<Terminal>,
    end_pending: bool,
    expects_frequency: Option<bool>,
}

/// Thread-safe run state.
pub struct RunState {
    inner: Mutex<Inner>,
}

impl Default for RunState {
    fn default() -> Self {
        Self::new()
    }
}

impl RunState {
    pub fn new() -> Self {
        let now = Instant::now();

        Self {
            inner: Mutex::new(Inner {
                running: false,
                samples: 0,
                idle_samples: 0,
                started: now,
                last_sample: now,
                last_error: None,
                terminal: None,
                end_pending: false,
                expects_frequency: None,
            }),
        }
    }

    /// Arms a capture, replacing any previous run.
    ///
    /// `expects_frequency` tells the receiver whether the active routine is
    /// EIS: `Some(true)` requires a frequency field, `Some(false)` rejects one,
    /// and `None` accepts either shape.
    pub fn start(&self, expects_frequency: Option<bool>) {
        let mut inner = self.inner.lock().unwrap_or_else(|error| error.into_inner());
        let now = Instant::now();

        inner.running = true;
        inner.samples = 0;
        inner.started = now;
        inner.last_sample = now;
        inner.last_error = None;
        inner.terminal = None;
        inner.end_pending = false;
        inner.expects_frequency = expects_frequency;
    }

    /// Records a parsed sample and reports whether it belongs to the active run.
    ///
    /// Samples received while idle are counted and dropped. A sample whose
    /// shape does not match the active routine is rejected and recorded as the
    /// last error.
    pub fn record_sample(&self, sample: &Telemetry) -> bool {
        let mut inner = self.inner.lock().unwrap_or_else(|error| error.into_inner());

        if !inner.running {
            inner.idle_samples = inner.idle_samples.saturating_add(1);
            return false;
        }

        let (_, _, _, frequency_hz) = sample.sample();

        if let Some(expects_frequency) = inner.expects_frequency
            && frequency_hz.is_some() != expects_frequency
        {
            inner.last_error = Some("telemetry shape does not match routine");
            return false;
        }

        inner.samples = inner.samples.saturating_add(1);
        inner.last_sample = Instant::now();

        true
    }

    pub fn note_error(&self, error: &'static str) {
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .last_error = Some(error);
    }

    /// Stops an active run and queues exactly one `end` marker.
    ///
    /// Returns `true` when this call stopped the run.
    pub fn stop(&self, reason: Terminal) -> bool {
        let mut inner = self.inner.lock().unwrap_or_else(|error| error.into_inner());

        if !inner.running {
            return false;
        }

        inner.running = false;
        inner.terminal = Some(reason);
        inner.end_pending = true;

        true
    }

    /// Returns and clears a queued terminal marker.
    ///
    /// The host link turns this into the single `end\n` line of a run.
    pub fn take_end(&self) -> Option<Terminal> {
        let mut inner = self.inner.lock().unwrap_or_else(|error| error.into_inner());

        if !inner.end_pending {
            return None;
        }

        inner.end_pending = false;
        inner.terminal
    }

    /// Stops a silent run after [`TELEMETRY_TIMEOUT`].
    pub fn poll(&self) -> Option<Terminal> {
        let mut inner = self.inner.lock().unwrap_or_else(|error| error.into_inner());

        if !inner.running || inner.last_sample.elapsed() < TELEMETRY_TIMEOUT {
            return None;
        }

        inner.running = false;
        inner.terminal = Some(Terminal::Timeout);
        inner.end_pending = true;

        Some(Terminal::Timeout)
    }

    pub fn is_running(&self) -> bool {
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .running
    }

    pub fn snapshot(&self) -> Snapshot {
        let inner = self.inner.lock().unwrap_or_else(|error| error.into_inner());

        Snapshot {
            running: inner.running,
            samples: inner.samples,
            idle_samples: inner.idle_samples,
            elapsed_ms: inner.started.elapsed().as_millis() as u64,
            last_error: inner.last_error,
            terminal: inner.terminal,
        }
    }
}
