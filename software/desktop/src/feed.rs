//! Reads the source in its own thread, so a slow, stuck or dead source never blocks the window.
use std::{
    collections::VecDeque,
    io,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{self, RecvTimeoutError, Sender},
        Arc, Mutex, PoisonError,
    },
    thread,
    time::{Duration, Instant},
};
use ui::state::{Source, State};

/// One snapshot, with the time it arrived.
#[derive(Clone, Debug)]
pub struct Sample {
    pub at: Instant,
    pub state: State,
    /// Snapshots per second over the last two seconds, if known.
    pub rate_hz: Option<f32>,
}

#[derive(Default)]
struct Shared {
    latest: Mutex<Option<Arc<Sample>>>,
    stopped: AtomicBool,
}

/// The newest snapshot of a source. Dropping it asks the thread to end, without waiting for it.
pub struct Feed {
    shared: Arc<Shared>,
    _end: Sender<()>,
}

/// Runs when the thread ends for any reason, also when the source panics.
struct Ending<W: Fn()> {
    shared: Arc<Shared>,
    wake: W,
}

impl<W: Fn()> Drop for Ending<W> {
    fn drop(&mut self) {
        self.shared.stopped.store(true, Ordering::Release);
        (self.wake)();
    }
}

impl Feed {
    /// Asks `source` for one snapshot per `interval`. `wake` runs after each one and at the end.
    pub fn start(
        mut source: impl Source + Send + 'static,
        interval: Duration,
        wake: impl Fn() + Send + 'static,
    ) -> io::Result<Self> {
        let shared = Arc::new(Shared::default());
        let (end, ended) = mpsc::channel();
        let ending = Ending {
            shared: Arc::clone(&shared),
            wake,
        };
        thread::Builder::new()
            .name("source".into())
            .spawn(move || {
                let ending = ending;
                let mut arrivals = VecDeque::new();
                let mut due = Instant::now();
                loop {
                    let state = source.next();
                    let at = Instant::now();
                    arrivals.push_back(at);
                    if arrivals.len() > 40 {
                        arrivals.pop_front();
                    }
                    let span = at.duration_since(arrivals[0]).as_secs_f32();
                    let rate_hz = (span > 0.0).then(|| (arrivals.len() - 1) as f32 / span);
                    let sample = Arc::new(Sample { at, state, rate_hz });
                    *ending
                        .shared
                        .latest
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner) = Some(sample);
                    (ending.wake)();
                    // A late source goes on from now: no burst to catch up.
                    due = (due + interval).max(at);
                    let wait = due.saturating_duration_since(Instant::now());
                    if ended.recv_timeout(wait) != Err(RecvTimeoutError::Timeout) {
                        return;
                    }
                }
            })?;
        Ok(Self { shared, _end: end })
    }

    /// The newest snapshot, if one ever came. The lock is held for one copy of a pointer only.
    pub fn latest(&self) -> Option<Arc<Sample>> {
        self.shared
            .latest
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }

    /// The thread ended: nothing new can come.
    pub fn stopped(&self) -> bool {
        self.shared.stopped.load(Ordering::Acquire)
    }
}
