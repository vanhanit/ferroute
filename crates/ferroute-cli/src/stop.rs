// SPDX-License-Identifier: AGPL-3.0-only
//! Ctrl-C and `kill`: the first one ends the run with the best board so far, the next one
//! ends the program at once.

use signal_hook::consts::{SIGINT, SIGTERM};
use signal_hook::flag;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::Duration;

/// Exit code after a second signal, as shells report an interrupted program.
const INTERRUPTED: i32 = 130;

/// How often the flag is looked at to tell the user about the first signal.
const LOOK: Duration = Duration::from_millis(100);

/// The flag the first signal sets. Handlers are per process, so they are installed once.
pub fn requested() -> Arc<AtomicBool> {
    static STOP: OnceLock<Arc<AtomicBool>> = OnceLock::new();
    STOP.get_or_init(|| {
        let stop = Arc::new(AtomicBool::new(false));
        match install(&stop) {
            // A handler may not print, so a thread that waits for the flag does.
            Ok(()) => tell(stop.clone()),
            Err(e) => eprintln!("warning: an interrupt will discard the result: {e}"),
        }
        stop
    })
    .clone()
}

fn install(stop: &Arc<AtomicBool>) -> std::io::Result<()> {
    for signal in [SIGINT, SIGTERM] {
        // In this order: the second signal finds the flag set and quits.
        flag::register_conditional_shutdown(signal, INTERRUPTED, stop.clone())?;
        flag::register(signal, stop.clone())?;
    }
    Ok(())
}

fn tell(stop: Arc<AtomicBool>) {
    std::thread::spawn(move || {
        while !stop.load(Ordering::Relaxed) {
            std::thread::sleep(LOOK);
        }
        tell_now();
    });
}

/// Tells the user about the first signal, if there was one and nobody has yet: a run may end
/// before the waiting thread looks again.
pub fn tell_now() {
    static TOLD: AtomicBool = AtomicBool::new(false);
    if due(&requested(), &TOLD) {
        eprintln!("stopping: writing the best board so far (once more to quit at once)");
    }
}

/// `true` once, and only after the signal.
fn due(stop: &AtomicBool, told: &AtomicBool) -> bool {
    stop.load(Ordering::Relaxed) && !told.swap(true, Ordering::Relaxed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_signal_is_told_once_and_not_before_it_came() {
        let (stop, told) = (AtomicBool::new(false), AtomicBool::new(false));
        assert!(!due(&stop, &told));
        stop.store(true, Ordering::Relaxed);
        assert!(due(&stop, &told));
        assert!(!due(&stop, &told));
    }
}
