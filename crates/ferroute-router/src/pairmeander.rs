// SPDX-License-Identifier: AGPL-3.0-only
//! Coupled meanders: both halves of a differential pair bump *together*, so a whole pair can
//! be lengthened (to match another pair) without opening its gap. Each half follows the same
//! rounded square wave, one pair pitch apart: the fillets of the two halves share their
//! centres, so the gap is the same along legs, tops and corners, and since a bump turns as
//! much left as right both halves gain the same length. Pure integer geometry like
//! [`crate::meander`]; the caller verifies the copper ([`crate::tune`]).
//!
//! Local frame (along `x`, bump side `y`), inner width `c`, pitch `p`: the *lower* half (away
//! from the bump side) has legs at `x` and `x + c`, the *upper* half at `x − p` and
//! `x + c + p`; bumps repeat every `2(c + p)`, which leaves `c` between neighbouring bumps
//! too. Upper feet and lower tops have the inner radius `r ≤ c / 2`, the others `r + p`.

use crate::meander::{Bump, Piece, Place, bump_chain, mid_radius, run_frame};
use ferroute_board::ARC_MAX_SAG;
use ferroute_geom::{Coord, Point};
use std::f64::consts::PI;

/// Two parallel octilinear runs of a pair, both directed the same way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CoupledRun {
    /// The half on the side the bumps rise to.
    pub upper: (Point, Point),
    /// The other half.
    pub lower: (Point, Point),
}

/// Limits of a coupled meander in real nanometres.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CoupledLimits {
    /// Least centre distance of neighbouring legs of one half.
    pub spacing: Coord,
    /// Greatest bump height.
    pub amplitude: Coord,
    /// Straight coupled run kept before the first and after the last fillet.
    pub margin: Coord,
    /// Least centre-line radius of a fillet.
    pub min_radius: Coord,
    /// How much smaller than concentric the outer fillets are. Both halves still turn between
    /// the same lines, so the gap opens by up to `0.41 · corner_slack` inside a corner and is
    /// unchanged elsewhere. Needed where the gap equals the clearance: the oracle covers an
    /// arc by polygons that bulge a little, which would read as too close ([`cover_slack`]).
    pub corner_slack: Coord,
}

/// The [`CoupledLimits::corner_slack`] that keeps the polygon covers of two arcs (outer
/// radius `r`) apart as far as the arcs' own ends are: a chord of a piece with sagitta `s`
/// leaves the circle at the angle `√(2s / r)`, two radii `x` apart open at the angle's rate
/// times `x`, so `x = √(2·s·r)`, doubled for the covers of both arcs.
#[must_use]
pub fn cover_slack(r: Coord) -> Coord {
    #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
    let slack = (4.0 * ARC_MAX_SAG * r as f64).sqrt().ceil() as Coord;
    slack
}

/// The runs in the lower half's local frame.
struct Frame {
    /// Length of one local unit (nm).
    unit: f64,
    /// Pair pitch, rounded up (never tighter).
    pitch: Coord,
    /// Local position of the upper run's start.
    shift: Coord,
    /// Overlap of both runs.
    lo: Coord,
    hi: Coord,
    /// Bump side relative to the direction of the runs, as in [`bump_chain`].
    side: i8,
}

impl CoupledRun {
    fn frame(&self) -> Option<Frame> {
        let ((ua, ub), (la, lb)) = (self.upper, self.lower);
        let (upper_len, _) = run_frame(ua, ub)?;
        let (lower_len, unit) = run_frame(la, lb)?;
        let dir = |a: Point, b: Point| Point::new((b.x - a.x).signum(), (b.y - a.y).signum());
        let u = dir(la, lb);
        if dir(ua, ub) != u {
            return None;
        }
        let n = Point::new(u.y, -u.x);
        let norm = i128::from(u.x.abs() + u.y.abs());
        let off = ua - la;
        let (along, across) = (off.dot(u), off.dot(n));
        let pitch = Coord::try_from((across.abs() + norm - 1) / norm).ok()?;
        let shift = Coord::try_from(along.div_euclid(norm)).ok()?;
        (pitch > 0).then_some(Frame {
            unit,
            pitch,
            shift,
            lo: shift.max(0),
            hi: (shift + upper_len).min(lower_len),
            side: if across > 0 { 1 } else { -1 },
        })
    }

    /// Length (nm) over which the two runs lie side by side; 0 if they are not parallel.
    #[must_use]
    pub fn overlap(&self) -> f64 {
        #[allow(clippy::cast_precision_loss)]
        self.frame().map_or(0.0, |f| (f.hi - f.lo).max(0) as f64 * f.unit)
    }

    /// Centre lines `(upper, lower)` of the runs with bumps that lengthen *each* half by up to
    /// `need` nm (never more), using the lowest amplitude that meets it. `None` if not even one
    /// bump fits or the smallest one would overshoot.
    #[must_use]
    pub fn meander(
        &self,
        need: f64,
        lim: &CoupledLimits,
        place: Place,
    ) -> Option<(Vec<Piece>, Vec<Piece>)> {
        let f = self.frame()?;
        #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
        let up = |v: Coord| (v as f64 / f.unit).ceil() as Coord;
        #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
        let tallest = (lim.amplitude as f64 / f.unit).floor() as Coord;
        let (c, margin, min_radius) = (up(lim.spacing), up(lim.margin), up(lim.min_radius));
        let (p, need) = (f.pitch, need / f.unit);
        // Radii with exact halfway points; the outer one at most 168 nm shorter than asked,
        // which widens the gap in the corner by < 0.1 µm and never narrows it.
        let slack_up = up(lim.corner_slack);
        let outer = |r: Coord| mid_radius((r + p - slack_up).max(r), 1);
        let r0 = mid_radius(c / 2, min_radius);
        if r0 < min_radius.max(1) || 2 * r0 > c {
            return None;
        }
        let period = 2 * (c + p);
        // Bumps from the first to the last foot tangent point.
        let extent = |n: Coord| 2 * (p + r0) + c + (n - 1) * period;
        let room = f.hi - f.lo - 2 * margin;
        let capacity = (room - extent(1)).div_euclid(period) + 1;
        if capacity < 1 || need <= 0.0 {
            return None;
        }
        #[allow(clippy::cast_precision_loss)]
        let gain = |h: Coord, r: Coord| 2.0 * h as f64 - (4.0 - PI) * (r + outer(r)) as f64;
        let per_full = gain(tallest, r0);
        let least = |r: Coord| gain(r + outer(r), r);
        if tallest < r0 + outer(r0) {
            return None;
        }
        #[allow(clippy::cast_possible_truncation)]
        let n = ((need / per_full).ceil().max(1.0) as Coord).min(capacity);
        #[allow(clippy::cast_precision_loss)]
        let per_bump = (need / n as f64).min(per_full);
        #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
        let (r, h) = if per_bump >= least(r0) {
            let h = ((per_bump - gain(0, r0)) / 2.0).floor() as Coord;
            (r0, h.clamp(r0 + outer(r0), tallest))
        } else {
            // least(r) ≈ (π − 2)(2r + p − slack)
            let r = ((per_bump / (PI - 2.0) - (p - slack_up) as f64) / 2.0).floor() as Coord;
            let r = mid_radius(r, min_radius);
            if r < min_radius.max(1) {
                return None;
            }
            (r, r + outer(r))
        };
        let slack = room - extent(n);
        let first = f.lo + margin + place.offset(slack) + p + r0;
        let big = outer(r);
        let (mut upper, mut lower) = (Vec::new(), Vec::new());
        for k in 0..n {
            let x = first + k * period;
            lower.push(Bump { rise: x, fall: x + c, height: h, base_radius: big, top_radius: r });
            upper.push(Bump {
                rise: x - p - f.shift,
                fall: x + c + p - f.shift,
                height: h,
                base_radius: r,
                top_radius: big,
            });
        }
        let ((ua, ub), (la, lb)) = (self.upper, self.lower);
        Some((bump_chain(ua, ub, f.side, &upper), bump_chain(la, lb, f.side, &lower)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::meander::pieces_length;

    const PITCH: Coord = 350_000;
    const LIM: CoupledLimits = CoupledLimits {
        spacing: 450_000,
        amplitude: 2_700_000,
        margin: 450_000,
        min_radius: 75_001,
        corner_slack: 0,
    };

    /// Runs along x and along a diagonal, upper half on either side, starts staggered.
    fn runs() -> Vec<CoupledRun> {
        let p = Point::new;
        let d = 247_488; // 0.35 mm / √2
        vec![
            CoupledRun {
                upper: (p(0, -PITCH), p(12_000_000, -PITCH)),
                lower: (p(700_001, 0), p(11_000_000, 0)),
            },
            CoupledRun {
                upper: (p(0, PITCH), p(12_000_000, PITCH)),
                lower: (p(0, 0), p(12_000_000, 0)),
            },
            CoupledRun {
                upper: (p(9_000_000, PITCH), p(-1_000_000, PITCH)),
                lower: (p(9_000_000, 0), p(-1_000_000, 0)),
            },
            CoupledRun {
                upper: (p(d, -d), p(9_000_000 + d, 9_000_000 - d)),
                lower: (p(0, 0), p(9_000_000, 9_000_000)),
            },
            // Odd parity: the starts are half a diagonal unit apart.
            CoupledRun {
                upper: (p(-d, d + 1), p(9_000_000 - d, 9_000_000 + d + 1)),
                lower: (p(0, 0), p(9_000_000, 9_000_000)),
            },
        ]
    }

    /// Points every ~5 µm along a centre line.
    #[allow(clippy::cast_precision_loss)]
    fn samples(ps: &[Piece]) -> Vec<(f64, f64)> {
        let mut out = Vec::new();
        for p in ps {
            match p {
                Piece::Line(a, b) => {
                    let n = (a.dist(*b) / 5_000.0).ceil().max(1.0);
                    for k in 0..=(n as usize) {
                        let t = k as f64 / n;
                        out.push((
                            a.x as f64 + t * (b.x - a.x) as f64,
                            a.y as f64 + t * (b.y - a.y) as f64,
                        ));
                    }
                }
                Piece::Arc(a) => {
                    let (c, sweep) = (a.circle().expect("circle"), a.sweep().expect("sweep"));
                    let from = (a.start.y as f64 - c.cy).atan2(a.start.x as f64 - c.cx);
                    for k in 0..=100 {
                        let t = from + sweep * f64::from(k) / 100.0;
                        out.push((c.cx + c.r * t.cos(), c.cy + c.r * t.sin()));
                    }
                }
            }
        }
        out
    }

    #[test]
    fn both_halves_gain_the_need_equally() {
        for run in runs() {
            for need in [6_000_000.0, 2_500_000.0, 700_000.0] {
                for place in Place::ALL {
                    let (u, l) = run.meander(need, &LIM, place).expect("fits");
                    let gu = pieces_length(&u) - run.upper.0.dist(run.upper.1);
                    let gl = pieces_length(&l) - run.lower.0.dist(run.lower.1);
                    assert!((gu - gl).abs() < 10.0, "{run:?}: {gu} vs {gl}");
                    assert!(gu <= need + 10.0 && gu > need - 1_000.0, "{run:?}: {gu} for {need}");
                }
            }
        }
    }

    #[test]
    fn the_gap_is_constant_along_legs_tops_and_corners() {
        for run in runs() {
            let (u, l) = run.meander(5_000_000.0, &LIM, Place::Centre).expect("fits");
            let (su, sl) = (samples(&u), samples(&l));
            let (lo, hi) = run.frame().map(|f| (f.lo, f.hi)).expect("frame");
            assert!(hi > lo);
            // Every upper point off the original line has the lower half one pitch away.
            let (a, b) = run.upper;
            #[allow(clippy::cast_precision_loss)]
            let height = |q: (f64, f64)| {
                let (dx, dy) = ((b.x - a.x) as f64, (b.y - a.y) as f64);
                ((q.0 - a.x as f64) * dy - (q.1 - a.y as f64) * dx).abs() / dx.hypot(dy)
            };
            let mut seen = 0;
            for q in su.iter().filter(|q| height(**q) > 10.0) {
                let d = sl.iter().map(|r| (q.0 - r.0).hypot(q.1 - r.1)).fold(f64::MAX, f64::min);
                assert!((d - PITCH as f64).abs() < 150.0, "{run:?}: {d} at {q:?}");
                seen += 1;
            }
            assert!(seen > 500);
        }
    }

    #[test]
    fn corner_slack_opens_the_gap_in_corners_only() {
        let slack = cover_slack(LIM.spacing / 2 + PITCH);
        assert!((10_000..40_000).contains(&slack), "{slack}");
        let lim = CoupledLimits { corner_slack: slack, ..LIM };
        for run in runs() {
            let (u, l) = run.meander(5_000_000.0, &lim, Place::Centre).expect("fits");
            let sl = samples(&l);
            let gaps = samples(&u)
                .into_iter()
                .map(|q| sl.iter().map(|r| (q.0 - r.0).hypot(q.1 - r.1)).fold(f64::MAX, f64::min));
            let (mut lo, mut hi) = (f64::MAX, 0.0f64);
            // The runs overlap in the middle; their staggered ends are not side by side.
            let n = gaps.len();
            for g in gaps.skip(n / 4).take(n / 2) {
                (lo, hi) = (lo.min(g), hi.max(g));
            }
            #[allow(clippy::cast_precision_loss)]
            let (pitch, open) = (PITCH as f64, 0.42 * slack as f64);
            assert!(lo > pitch - 2.0 && hi < pitch + open + 100.0, "{lo}..{hi} {run:?}");
            assert!(hi > pitch + open / 2.0, "opens in the corner: {hi}");
        }
    }

    #[test]
    fn what_does_not_fit_is_refused() {
        let run = runs()[1];
        assert!(run.meander(300_000.0, &LIM, Place::Centre).is_none(), "smallest bump overshoots");
        let short = CoupledRun {
            upper: (Point::new(0, PITCH), Point::new(1_500_000, PITCH)),
            lower: (Point::new(0, 0), Point::new(1_500_000, 0)),
        };
        assert!(short.meander(2_000_000.0, &LIM, Place::Centre).is_none(), "no room");
        assert!((short.overlap() - 1_500_000.0).abs() < 1.0);
        let opposed = CoupledRun { lower: (short.lower.1, short.lower.0), ..short };
        assert!(opposed.meander(2_000_000.0, &LIM, Place::Centre).is_none());
        assert!(opposed.overlap() == 0.0);
        let low = CoupledLimits { amplitude: 500_000, ..LIM };
        assert!(run.meander(2_000_000.0, &low, Place::Centre).is_none(), "below the fillets");
    }
}
