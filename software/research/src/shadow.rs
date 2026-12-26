//! Both flight kernels, copied by `build.rs`. A stop can be noted and ignored.
use std::cell::Cell;

thread_local! {
    static IGNORE: Cell<bool> = const { Cell::new(false) };
    static LAST: Cell<Option<u8>> = const { Cell::new(None) };
}

/// Called by the copies when they want to stop the motors. False: they fly on.
fn stop(reason: u8) -> bool {
    LAST.set(Some(reason));
    !IGNORE.get()
}

/// For the flights of this thread.
pub fn ignore_stops(yes: bool) {
    IGNORE.set(yes);
    LAST.set(None);
}

/// The stop asked since the last call.
pub fn asked() -> Option<&'static str> {
    LAST.take()
        .map(|r| ["WildTakeoff", "Blocked", "UpsideDown", "Crash"][usize::from(r)])
}

#[allow(dead_code, clippy::all)]
pub mod vol {
    include!(concat!(env!("OUT_DIR"), "/vol/lib.rs"));
}
#[allow(dead_code, clippy::all)]
pub mod fixed {
    include!(concat!(env!("OUT_DIR"), "/fixed/lib.rs"));
}
