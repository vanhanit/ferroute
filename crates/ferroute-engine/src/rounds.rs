// SPDX-License-Identifier: AGPL-3.0-only
//! How the re-stitch rounds of a cut pour go on.
//!
//! A round gives open pads of a pour their way to it, and may rip the traces that wall the
//! pour off. Often the first round closes as many connections as it opens, and the next one
//! many more, since it starts from other copper; and where a round with rip-ups loses, one
//! without them may still gain.

/// What becomes of a round, and how the next one goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Verdict {
    /// Better than before it.
    Keep,
    /// No better, but go on from it; the caller remembers the state before it.
    GoOn,
    /// Undo it, and rip nothing up from now on.
    Undo,
    /// Undo it, and stop.
    Stop,
}

#[derive(Debug, Default)]
pub(super) struct Rounds {
    went_on: bool,
    /// Rip nothing up any more.
    pub(super) gentle: bool,
}

impl Rounds {
    /// Judges a round that took the open connections from `was` to `now` and `ripped` nets on
    /// the way; `refused` if it may not stay whatever it closed.
    pub(super) fn judge(
        &mut self,
        was: usize,
        now: usize,
        ripped: usize,
        refused: bool,
    ) -> Verdict {
        if now < was && !refused {
            return Verdict::Keep;
        }
        // Without rip-ups the next round would do the same again.
        if ripped == 0 {
            return Verdict::Stop;
        }
        if now == was && !refused && !self.went_on {
            self.went_on = true;
            return Verdict::GoOn;
        }
        self.gentle = true;
        Verdict::Undo
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_round_that_gains_nothing_is_gone_on_from_once() {
        let mut r = Rounds::default();
        assert_eq!(r.judge(42, 42, 7, false), Verdict::GoOn);
        assert_eq!(r.judge(42, 28, 3, false), Verdict::Keep);
        assert!(!r.gentle);
        assert_eq!(r.judge(28, 28, 3, false), Verdict::Undo);
        assert!(r.gentle);
        assert_eq!(r.judge(28, 27, 0, false), Verdict::Keep);
        assert_eq!(r.judge(27, 27, 0, false), Verdict::Stop);
    }

    #[test]
    fn a_worse_round_is_tried_again_without_rip_ups() {
        let mut r = Rounds::default();
        assert_eq!(r.judge(37, 122, 1, false), Verdict::Undo);
        assert!(r.gentle);
        assert_eq!(r.judge(37, 40, 0, false), Verdict::Stop);
    }

    #[test]
    fn a_refused_round_never_stays() {
        let mut r = Rounds::default();
        assert_eq!(r.judge(10, 5, 2, true), Verdict::Undo);
        assert_eq!(r.judge(10, 10, 2, true), Verdict::Undo);
        assert_eq!(r.judge(10, 5, 0, true), Verdict::Stop);
    }
}
