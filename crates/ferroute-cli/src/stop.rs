// SPDX-License-Identifier: AGPL-3.0-only
//! Ctrl-C and `kill`: the first one ends the run with the best board so far, the next one
//! ends the program at once.

use std::sync::Arc;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, Ordering};

/// Exit code after a second signal, as shells report an interrupted program.
const INTERRUPTED: i32 = 130;

/// The flag the first signal sets. Handlers are per process, so they are installed once.
pub fn requested() -> Arc<AtomicBool> {
    static STOP: OnceLock<Arc<AtomicBool>> = OnceLock::new();
    STOP.get_or_init(|| {
        let stop = Arc::new(AtomicBool::new(false));
        let flag = stop.clone();
        let handler = move || {
            if flag.swap(true, Ordering::Relaxed) {
                std::process::exit(INTERRUPTED);
            }
            eprintln!("stopping: writing the best board so far (once more to quit at once)");
        };
        if let Err(e) = ctrlc::set_handler(handler) {
            eprintln!("warning: an interrupt will discard the result: {e}");
        }
        stop
    })
    .clone()
}
