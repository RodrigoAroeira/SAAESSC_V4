//! Bounded telemetry hand-off between the I2C slave and the host link.
//!
//! The hub does not know about USB, Wi-Fi, or I2C. It only stores parsed
//! [`Telemetry`] samples, reports the latest one, and counts overflow.
//! Callers typically [`clear`](TelemetryHub::clear) the queue when a new run is
//! armed so stale samples from a previous run are not forwarded.

use std::collections::VecDeque;
use std::sync::Mutex;

use protocol::Telemetry;

/// Default capacity used by [`TelemetryHub::default()`].
///
/// Holds up to this many [`Telemetry`] samples before [`TelemetryHub::push`]
/// drops the oldest queued sample to make room.
pub const HUB_CAPACITY: usize = 64;

/// Snapshot of [`TelemetryHub`] state, returned by [`TelemetryHub::stats`].
///
/// The counters describe the lifetime of the hub instance since creation
/// (or last process start); they are not reset by [`TelemetryHub::clear`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HubStats {
    /// Number of samples currently waiting in the queue to be popped.
    pub queued: usize,
    /// Total number of samples ever accepted by [`TelemetryHub::push`] (before
    /// overflow handling), including those that were later dropped from the
    /// front of the queue.
    pub samples: u64,
    /// Number of samples discarded from the front of the queue because the
    /// queue was full when a new sample arrived.
    pub dropped: u64,
    /// Most recent sample passed to [`TelemetryHub::push`], if any.
    pub last: Option<Telemetry>,
}

struct Inner {
    queue: VecDeque<Telemetry>,
    capacity: usize,
    samples: u64,
    dropped: u64,
    last: Option<Telemetry>,
}

/// Bounded, thread-safe queue of parsed telemetry samples.
///
/// Producers (e.g. the I2C slave) call [`push`](Self::push); consumers (e.g. the
/// host link) call [`pop`](Self::pop). When the queue is full, the oldest sample
/// is dropped so the consumer sees the most recent data first in time order as it
/// drains.
///
/// A mutex guards all state; if a thread panics while holding it, later calls
/// recover by taking the inner value (`unwrap_or_else(|e| e.into_inner())`).
pub struct TelemetryHub {
    inner: Mutex<Inner>,
}

impl Default for TelemetryHub {
    /// Creates a hub with [`HUB_CAPACITY`] slots.
    fn default() -> Self {
        Self::new(HUB_CAPACITY)
    }
}

impl TelemetryHub {
    /// Creates a hub that can hold at most `capacity` queued samples.
    ///
    /// If `capacity` is zero, it is raised to `1` so the hub always keeps room
    /// for the latest sample strategy described in [`push`](Self::push).
    pub fn new(capacity: usize) -> Self {
        Self {
            inner: Mutex::new(Inner {
                queue: VecDeque::with_capacity(capacity),
                capacity: capacity.max(1),
                samples: 0,
                dropped: 0,
                last: None,
            }),
        }
    }

    /// Appends `sample` to the queue.
    ///
    /// Always increments [`HubStats::samples`] and updates [`HubStats::last`].
    /// If the queue already holds [`HubStats::queued`] equal to the configured
    /// capacity, the oldest queued sample is removed first and
    /// [`HubStats::dropped`] is incremented.
    pub fn push(&self, sample: Telemetry) {
        let mut inner = self.inner.lock().unwrap_or_else(|error| error.into_inner());

        inner.samples = inner.samples.saturating_add(1);
        inner.last = Some(sample);

        if inner.queue.len() == inner.capacity {
            inner.queue.pop_front();
            inner.dropped = inner.dropped.saturating_add(1);
        }

        inner.queue.push_back(sample);
    }

    /// Removes and returns the oldest queued sample, or `None` if the queue is
    /// empty.
    pub fn pop(&self) -> Option<Telemetry> {
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .queue
            .pop_front()
    }

    /// Removes all queued samples without changing [`HubStats::samples`],
    /// [`HubStats::dropped`], or [`HubStats::last`].
    ///
    /// Used when arming a new run so samples from a previous run are not
    /// forwarded.
    pub fn clear(&self) {
        self.inner
            .lock()
            .unwrap_or_else(|error| error.into_inner())
            .queue
            .clear();
    }

    /// Returns a point-in-time snapshot of queue length, counters, and the last
    /// sample seen.
    pub fn stats(&self) -> HubStats {
        let inner = self.inner.lock().unwrap_or_else(|error| error.into_inner());

        HubStats {
            queued: inner.queue.len(),
            samples: inner.samples,
            dropped: inner.dropped,
            last: inner.last,
        }
    }
}
