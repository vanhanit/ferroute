// SPDX-License-Identifier: AGPL-3.0-only
//! Cooperative stop signal for long runs.
//!
//! The wall clock stays at the edges (the CLI builds the check, e.g. "15 minutes after this
//! seed started"); the router and the engine only *ask* [`Deadline::expired`] between
//! iterations and before optional passes, and then return the best state they have. A run
//! whose deadline never fires is unchanged, so output stays a pure function of (board,
//! config, seed) unless a deadline actually cuts it short (INV-DET-1, reported as
//! `timed_out`).

use std::sync::Arc;

type Check = Arc<dyn Fn() -> bool + Send + Sync>;

/// A cooperative deadline: `expired()` asks the injected check (never expires by default).
#[derive(Clone, Default)]
pub struct Deadline(Option<Check>);

impl Deadline {
    /// A deadline that never expires.
    #[must_use]
    pub const fn never() -> Self {
        Self(None)
    }

    /// A deadline that has expired once `check` returns `true`.
    #[must_use]
    pub fn new(check: impl Fn() -> bool + Send + Sync + 'static) -> Self {
        Self(Some(Arc::new(check)))
    }

    /// Expired when either `self` or `other` is.
    #[must_use]
    pub fn or(self, other: Self) -> Self {
        match (self.0, other.0) {
            (None, o) => Self(o),
            (s, None) => Self(s),
            (Some(a), Some(b)) => Self::new(move || a() || b()),
        }
    }

    /// `true` once the run should stop at its next checkpoint.
    #[must_use]
    pub fn expired(&self) -> bool {
        self.0.as_ref().is_some_and(|f| f())
    }

    /// `true` when a check is installed (it may still never fire).
    #[must_use]
    pub const fn is_set(&self) -> bool {
        self.0.is_some()
    }
}

impl std::fmt::Debug for Deadline {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(if self.is_set() { "Deadline(set)" } else { "Deadline(never)" })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, Ordering};

    #[test]
    fn never_and_or() {
        assert!(!Deadline::never().expired());
        assert!(!Deadline::default().is_set());
        let flag = Arc::new(AtomicBool::new(false));
        let f = Arc::clone(&flag);
        let d = Deadline::new(move || f.load(Ordering::Relaxed));
        assert!(d.is_set() && !d.expired());
        let both = d.clone().or(Deadline::never());
        assert!(both.is_set());
        flag.store(true, Ordering::Relaxed);
        assert!(d.expired() && both.expired());
        assert!(Deadline::never().or(d).expired());
        assert_eq!(format!("{:?}", Deadline::never()), "Deadline(never)");
    }
}
