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
use std::time::Duration;

type Check = Arc<dyn Fn() -> bool + Send + Sync>;
type Left = Arc<dyn Fn() -> Duration + Send + Sync>;

/// A cooperative deadline: `expired()` asks the injected checks (never expires by default).
#[derive(Clone, Default)]
pub struct Deadline {
    check: Option<Check>,
    /// Time left, and how much of it the finishing stages need.
    left: Option<(Left, Duration)>,
}

impl Deadline {
    /// A deadline that never expires.
    #[must_use]
    pub const fn never() -> Self {
        Self { check: None, left: None }
    }

    /// A deadline that has expired once `check` returns `true`.
    #[must_use]
    pub fn new(check: impl Fn() -> bool + Send + Sync + 'static) -> Self {
        Self { check: Some(Arc::new(check)), left: None }
    }

    /// A deadline that has expired once `left` returns zero. The last `reserve` of it is for
    /// finishing what there is ([`Deadline::wraps_up`]).
    #[must_use]
    pub fn timed(left: impl Fn() -> Duration + Send + Sync + 'static, reserve: Duration) -> Self {
        Self { check: None, left: Some((Arc::new(left), reserve)) }
    }

    /// Expired when either `self` or `other` is.
    #[must_use]
    pub fn or(self, other: Self) -> Self {
        let check: Option<Check> = match (self.check, other.check) {
            (None, o) => o,
            (s, None) => s,
            (Some(a), Some(b)) => Some(Arc::new(move || a() || b())),
        };
        let left: Option<(Left, Duration)> = match (self.left, other.left) {
            (None, o) => o,
            (s, None) => s,
            (Some((a, ra)), Some((b, rb))) => Some((Arc::new(move || a().min(b())), ra.max(rb))),
        };
        Self { check, left }
    }

    /// `true` once the run should stop at its next checkpoint.
    #[must_use]
    pub fn expired(&self) -> bool {
        self.check.as_ref().is_some_and(|f| f())
            || self.left.as_ref().is_some_and(|(left, _)| left().is_zero())
    }

    /// `true` once open-ended searches should stop, so that there is time to cut the pours
    /// round what they found and to join again what that takes apart.
    #[must_use]
    pub fn wraps_up(&self) -> bool {
        self.expired() || self.left.as_ref().is_some_and(|(left, reserve)| left() <= *reserve)
    }

    /// `true` if work that takes `time` would not end before the deadline.
    #[must_use]
    pub fn short_of(&self, time: Duration) -> bool {
        self.expired() || self.left.as_ref().is_some_and(|(left, _)| left() < time)
    }

    /// Half of the time left before finishing, for one of several stages: the pours are cut
    /// after each, and the next one sees what that took apart. Unchanged without a clock.
    #[must_use]
    pub fn half(&self) -> Self {
        let mut half = self.clone();
        if let Some((left, reserve)) = &self.left {
            let (left, later) = (left.clone(), left().saturating_sub(*reserve) / 2);
            half.left = Some((Arc::new(move || left().saturating_sub(later)), *reserve));
        }
        half
    }

    /// One `nth` of the time left, for work other stages must not wait long for. Unchanged
    /// without a clock.
    #[must_use]
    pub fn share(&self, nth: u32) -> Self {
        let mut share = self.clone();
        if let Some((left, _)) = &self.left {
            let (now, left) = (left(), left.clone());
            let later = now.saturating_sub(now / nth.max(1));
            share.left = Some((Arc::new(move || left().saturating_sub(later)), Duration::ZERO));
        }
        share
    }

    /// `true` where the time is limited.
    #[must_use]
    pub const fn is_timed(&self) -> bool {
        self.left.is_some()
    }

    /// `true` when a check is installed (it may still never fire).
    #[must_use]
    pub const fn is_set(&self) -> bool {
        self.check.is_some() || self.left.is_some()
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

    #[test]
    fn a_timed_deadline_keeps_time_for_finishing() {
        let secs = Duration::from_secs;
        let at = |left: u64| Deadline::timed(move || secs(left), secs(10));
        let state = |d: &Deadline| (d.wraps_up(), d.expired());
        assert_eq!(state(&at(11)), (false, false));
        assert_eq!(state(&at(10)), (true, false));
        assert_eq!(state(&at(0)), (true, true));
        assert!(at(30).short_of(secs(31)) && !at(30).short_of(secs(30)));
        // Without a clock there is always time, until the check fires.
        assert!(!Deadline::never().short_of(secs(1 << 40)) && !Deadline::never().wraps_up());
        let stopped = at(30).or(Deadline::new(|| true));
        assert!(stopped.expired() && stopped.wraps_up() && stopped.short_of(secs(1)));
        // A stage gets half of what is left before finishing.
        let clock = Arc::new(std::sync::atomic::AtomicU64::new(30));
        let c = Arc::clone(&clock);
        let all = Deadline::timed(move || secs(c.load(Ordering::Relaxed)), secs(10));
        let stage = all.half();
        assert!(!stage.wraps_up());
        clock.store(20, Ordering::Relaxed);
        assert_eq!((state(&stage), state(&all)), ((true, false), (false, false)));
        assert!(!Deadline::never().half().is_set());
        // Work on the side gets a share of all that is left (20 s), here 5 s.
        let aside = all.share(4);
        assert!(!aside.expired() && !Deadline::never().share(4).is_set());
        clock.store(16, Ordering::Relaxed);
        assert!(!aside.expired());
        clock.store(15, Ordering::Relaxed);
        assert!(aside.expired() && !all.expired());
        // A signal to stop is no time limit.
        assert!(stopped.is_timed() && !Deadline::new(|| true).is_timed());
        // The nearer of two clocks counts.
        assert_eq!(state(&at(30).or(at(5))), (true, false));
    }
}
