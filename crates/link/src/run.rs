//! Run-state machine shared by the ESP32 host link and HTTP front end.

/// Telemetry quiet period that ends a run, in milliseconds.
pub const TELEMETRY_TIMEOUT_MS: u64 = 3_000;

/// Why a terminal `end` was queued.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Terminal {
    Aborted,
    Timeout,
}

impl Terminal {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Aborted => "ABORTED",
            Self::Timeout => "TIMEOUT",
        }
    }
}

/// Public view of the run state.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Snapshot {
    pub running: bool,
    pub samples: u64,
    pub idle_samples: u64,
    pub elapsed_ms: u64,
    pub last_error: Option<&'static str>,
    pub terminal: Option<Terminal>,
}

/// Pure run state. The caller supplies the current time in milliseconds.
#[derive(Debug)]
pub struct RunMachine {
    running: bool,
    samples: u64,
    idle_samples: u64,
    started_ms: u64,
    last_sample_ms: u64,
    last_error: Option<&'static str>,
    terminal: Option<Terminal>,
    pending_ends: u8,
    pending_terminal: Option<Terminal>,
    expects_frequency: Option<bool>,
}

impl RunMachine {
    pub fn new(now_ms: u64) -> Self {
        Self {
            running: false,
            samples: 0,
            idle_samples: 0,
            started_ms: now_ms,
            last_sample_ms: now_ms,
            last_error: None,
            terminal: None,
            pending_ends: 0,
            pending_terminal: None,
            expects_frequency: None,
        }
    }

    /// Arms a capture, replacing any previous run.
    ///
    /// A pending terminal `end` is preserved: the host link emits it before it
    /// forwards samples from the replacement run.
    pub fn start(&mut self, expects_frequency: Option<bool>, now_ms: u64) {
        self.running = true;
        self.samples = 0;
        self.started_ms = now_ms;
        self.last_sample_ms = now_ms;
        self.last_error = None;
        self.terminal = None;
        self.expects_frequency = expects_frequency;

        if self.pending_ends == 0 {
            self.pending_terminal = None;
        }
    }

    /// Ends the active run and arms a replacement without losing its `end`.
    ///
    /// Returns `true` when a run was active and replaced.
    pub fn restart(
        &mut self,
        expects_frequency: Option<bool>,
        reason: Terminal,
        now_ms: u64,
    ) -> bool {
        let was_running = self.running;
        if was_running {
            self.queue_end(reason);
        }
        self.start(expects_frequency, now_ms);
        was_running
    }

    fn queue_end(&mut self, reason: Terminal) {
        self.running = false;
        self.terminal = Some(reason);
        self.pending_ends = self.pending_ends.saturating_add(1);
        self.pending_terminal = Some(reason);
    }

    /// Records a parsed sample and reports whether it belongs to the active run.
    pub fn record_sample(&mut self, has_frequency: bool, now_ms: u64) -> bool {
        if !self.running {
            self.idle_samples = self.idle_samples.saturating_add(1);
            return false;
        }

        if let Some(expects_frequency) = self.expects_frequency
            && has_frequency != expects_frequency
        {
            self.last_error = Some("telemetry shape does not match routine");
            return false;
        }

        self.samples = self.samples.saturating_add(1);
        self.last_sample_ms = now_ms;
        true
    }

    pub fn note_error(&mut self, error: &'static str) {
        self.last_error = Some(error);
    }

    /// Stops an active run and queues exactly one `end` marker.
    pub fn stop(&mut self, reason: Terminal) -> bool {
        if !self.running {
            return false;
        }
        self.queue_end(reason);
        true
    }

    /// Returns and clears one queued terminal marker.
    pub fn take_end(&mut self) -> Option<Terminal> {
        if self.pending_ends == 0 {
            return None;
        }

        self.pending_ends -= 1;
        let reason = self.pending_terminal.unwrap_or(Terminal::Aborted);
        if self.pending_ends == 0 {
            self.pending_terminal = None;
        }

        Some(reason)
    }

    /// Stops a silent run after the timeout; returns the queued reason.
    pub fn poll(&mut self, now_ms: u64, timeout_ms: u64) -> Option<Terminal> {
        if !self.running || now_ms.saturating_sub(self.last_sample_ms) < timeout_ms {
            return None;
        }

        self.queue_end(Terminal::Timeout);
        Some(Terminal::Timeout)
    }

    pub const fn is_running(&self) -> bool {
        self.running
    }

    pub const fn pending_end_count(&self) -> u8 {
        self.pending_ends
    }

    pub fn snapshot(&self, now_ms: u64) -> Snapshot {
        Snapshot {
            running: self.running,
            samples: self.samples,
            idle_samples: self.idle_samples,
            elapsed_ms: now_ms.saturating_sub(self.started_ms),
            last_error: self.last_error,
            terminal: self.terminal,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stop_queues_exactly_one_end() {
        let mut run = RunMachine::new(0);
        run.start(None, 0);

        assert!(run.stop(Terminal::Aborted));
        assert!(!run.stop(Terminal::Aborted));
        assert_eq!(run.pending_end_count(), 1);
        assert_eq!(run.take_end(), Some(Terminal::Aborted));
        assert_eq!(run.take_end(), None);
    }

    #[test]
    fn timeout_requires_full_quiet_period() {
        let mut run = RunMachine::new(0);
        run.start(None, 0);

        assert_eq!(
            run.poll(TELEMETRY_TIMEOUT_MS - 1, TELEMETRY_TIMEOUT_MS),
            None
        );
        assert_eq!(
            run.poll(TELEMETRY_TIMEOUT_MS, TELEMETRY_TIMEOUT_MS),
            Some(Terminal::Timeout)
        );
        assert_eq!(run.take_end(), Some(Terminal::Timeout));
        assert!(!run.is_running());
    }

    #[test]
    fn recorded_sample_refreshes_quiet_period() {
        let mut run = RunMachine::new(0);
        run.start(None, 0);

        assert!(run.record_sample(false, 2_000));
        assert_eq!(run.poll(4_000, TELEMETRY_TIMEOUT_MS), None);
        assert_eq!(
            run.poll(5_001, TELEMETRY_TIMEOUT_MS),
            Some(Terminal::Timeout)
        );
    }

    #[test]
    fn restart_keeps_the_old_run_end() {
        let mut run = RunMachine::new(0);
        run.start(Some(true), 0);

        assert!(run.restart(Some(false), Terminal::Aborted, 10));
        assert!(run.is_running());
        assert_eq!(run.snapshot(10).terminal, None);
        assert_eq!(run.take_end(), Some(Terminal::Aborted));
        assert_eq!(run.take_end(), None);
    }

    #[test]
    fn multiple_restarts_preserve_each_end() {
        let mut run = RunMachine::new(0);
        run.start(None, 0);
        assert!(run.restart(None, Terminal::Aborted, 10));
        assert!(run.restart(None, Terminal::Aborted, 20));

        assert_eq!(run.pending_end_count(), 2);
        assert_eq!(run.take_end(), Some(Terminal::Aborted));
        assert_eq!(run.take_end(), Some(Terminal::Aborted));
        assert_eq!(run.take_end(), None);
    }

    #[test]
    fn plain_start_preserves_an_unemitted_end() {
        let mut run = RunMachine::new(0);
        run.start(None, 0);
        assert!(run.stop(Terminal::Timeout));
        run.start(None, 10);

        assert_eq!(run.take_end(), Some(Terminal::Timeout));
    }

    #[test]
    fn shape_mismatch_is_rejected_while_running() {
        let mut run = RunMachine::new(0);
        run.start(Some(true), 0);

        assert!(!run.record_sample(false, 1));
        assert_eq!(
            run.snapshot(1).last_error,
            Some("telemetry shape does not match routine")
        );
        assert!(run.record_sample(true, 2));
        assert_eq!(run.snapshot(2).samples, 1);
    }

    #[test]
    fn idle_samples_are_counted() {
        let mut run = RunMachine::new(0);
        assert!(!run.record_sample(false, 1));
        assert_eq!(run.snapshot(1).idle_samples, 1);
    }
}
