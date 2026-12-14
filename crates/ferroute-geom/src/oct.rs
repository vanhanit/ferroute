// SPDX-License-Identifier: AGPL-3.0-only
//! Exact octilinear 8-DOPs ("octagons").
//!
//! An [`Oct`] is the closed convex set
//! `{p : x₀ ≤ x ≤ x₁, y₀ ≤ y ≤ y₁, s₀ ≤ x + y ≤ s₁, d₀ ≤ x − y ≤ d₁}` with integer
//! constants: every side is 0°/45°/90°, which is exactly the shape an octilinear wire can
//! hug. The topological router (`ferroute_router::topo`) uses octagons to place the
//! vertices of its visibility graph; legality itself is always decided by the exact
//! [`Hull`] predicates.
//!
//! * [`Oct::of_hull`] is a **superset** of a hull grown by a clearance: its open interior
//!   contains every point closer than `radius + r` to the hull's core, so a centre-line
//!   that stays out of the interior keeps the clearance (touching is legal, like the
//!   oracle's `gap < clearance` violation test). Diagonal supports use `⌈r·√2⌉`, computed
//!   with an exact integer square root.
//! * [`Oct::corners`] are integer points **on or at most 1 nm outside** the octagon (each
//!   is an axis line meeting a diagonal line; where two diagonals meet at a half-integer
//!   point the axis bound is the rounded-up half sum, see [`Oct::normalize`]).
//! * [`Oct::segment_hits_interior`] is exact (i128 rational clipping).

use crate::{Coord, Dir8, Hull, Point, Rect};
use smallvec::SmallVec;

/// A closed octilinear 8-DOP with integer constants (see the module docs).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct Oct {
    /// `x₀ ≤ x ≤ x₁`.
    pub x: [Coord; 2],
    /// `y₀ ≤ y ≤ y₁`.
    pub y: [Coord; 2],
    /// `s₀ ≤ x + y ≤ s₁`.
    pub s: [Coord; 2],
    /// `d₀ ≤ x − y ≤ d₁`.
    pub d: [Coord; 2],
}

/// `⌈r·√2⌉` for `r ≥ 0` (exact; `0` for negative `r`).
#[must_use]
pub fn diag_ceil(r: Coord) -> Coord {
    if r <= 0 {
        return 0;
    }
    let r = u128::from(r.unsigned_abs());
    let n = 2 * r * r;
    let s = n.isqrt();
    let s = if s * s < n { s + 1 } else { s };
    Coord::try_from(s).unwrap_or(Coord::MAX)
}

/// `⌈v / 2⌉` for any sign.
const fn ceil_half(v: Coord) -> Coord {
    v.div_euclid(2) + v.rem_euclid(2)
}

/// `⌊v / 2⌋` for any sign.
const fn floor_half(v: Coord) -> Coord {
    v.div_euclid(2)
}

/// A corner of an octagon with the directions of its two incident sides.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Corner {
    pub at: Point,
    /// Direction of the axis side (`N` for a vertical side, `E` for a horizontal one).
    pub axis: Dir8,
    /// Direction of the diagonal side (`NE` for `x + y` const, `SE` for `x − y` const).
    pub diag: Dir8,
}

impl Oct {
    /// The 8-DOP of the convex hull of `pts` grown by a disk of radius `r ≥ 0`
    /// (`None` for no points).
    #[must_use]
    pub fn from_points(pts: &[Point], r: Coord) -> Option<Self> {
        let first = *pts.first()?;
        let mut o = Self {
            x: [first.x, first.x],
            y: [first.y, first.y],
            s: [first.x + first.y, first.x + first.y],
            d: [first.x - first.y, first.x - first.y],
        };
        for p in &pts[1..] {
            o.x = [o.x[0].min(p.x), o.x[1].max(p.x)];
            o.y = [o.y[0].min(p.y), o.y[1].max(p.y)];
            o.s = [o.s[0].min(p.x + p.y), o.s[1].max(p.x + p.y)];
            o.d = [o.d[0].min(p.x - p.y), o.d[1].max(p.x - p.y)];
        }
        Some(o.grown(r))
    }

    /// The octagon of `h` grown by `r` (a superset of `h ⊕ disk(r)`).
    #[must_use]
    pub fn of_hull(h: &Hull, r: Coord) -> Self {
        Self::from_points(&h.pts, h.radius + r).unwrap_or(Self {
            x: [0, 0],
            y: [0, 0],
            s: [0, 0],
            d: [0, 0],
        })
    }

    /// Grown by a disk of radius `r ≥ 0` (superset of the Minkowski sum).
    #[must_use]
    pub fn grown(self, r: Coord) -> Self {
        let r = r.max(0);
        let q = diag_ceil(r);
        Self {
            x: [self.x[0] - r, self.x[1] + r],
            y: [self.y[0] - r, self.y[1] + r],
            s: [self.s[0] - q, self.s[1] + q],
            d: [self.d[0] - q, self.d[1] + q],
        }
        .normalize()
    }

    /// Tightens every constant to the bound implied by the others (never removing a point
    /// of the set; where the implied bound is a half integer it is rounded outwards).
    #[must_use]
    pub fn normalize(self) -> Self {
        let mut o = self;
        for _ in 0..8 {
            let prev = o;
            o.x[1] =
                o.x[1].min(o.s[1] - o.y[0]).min(o.d[1] + o.y[1]).min(ceil_half(o.s[1] + o.d[1]));
            o.x[0] =
                o.x[0].max(o.s[0] - o.y[1]).max(o.d[0] + o.y[0]).max(floor_half(o.s[0] + o.d[0]));
            o.y[1] =
                o.y[1].min(o.s[1] - o.x[0]).min(o.x[1] - o.d[0]).min(ceil_half(o.s[1] - o.d[0]));
            o.y[0] =
                o.y[0].max(o.s[0] - o.x[1]).max(o.x[0] - o.d[1]).max(floor_half(o.s[0] - o.d[1]));
            o.s[1] = o.s[1].min(o.x[1] + o.y[1]);
            o.s[0] = o.s[0].max(o.x[0] + o.y[0]);
            o.d[1] = o.d[1].min(o.x[1] - o.y[0]);
            o.d[0] = o.d[0].max(o.x[0] - o.y[1]);
            if o == prev {
                break;
            }
        }
        o
    }

    /// No point satisfies all constraints.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.x[0] > self.x[1]
            || self.y[0] > self.y[1]
            || self.s[0] > self.s[1]
            || self.d[0] > self.d[1]
    }

    /// Bounding box.
    #[must_use]
    pub fn bbox(&self) -> Rect {
        Rect::new(Point::new(self.x[0], self.y[0]), Point::new(self.x[1], self.y[1]))
    }

    /// Is `p` in the closed octagon?
    #[must_use]
    pub const fn contains(&self, p: Point) -> bool {
        let (s, d) = (p.x + p.y, p.x - p.y);
        self.x[0] <= p.x
            && p.x <= self.x[1]
            && self.y[0] <= p.y
            && p.y <= self.y[1]
            && self.s[0] <= s
            && s <= self.s[1]
            && self.d[0] <= d
            && d <= self.d[1]
    }

    /// Is `p` in the open interior?
    #[must_use]
    pub const fn contains_open(&self, p: Point) -> bool {
        let (s, d) = (p.x + p.y, p.x - p.y);
        self.x[0] < p.x
            && p.x < self.x[1]
            && self.y[0] < p.y
            && p.y < self.y[1]
            && self.s[0] < s
            && s < self.s[1]
            && self.d[0] < d
            && d < self.d[1]
    }

    /// The (up to 8) corners in counter-clockwise order of the outward normals
    /// (`+x`, `+x+y`, `+y`, `−x+y`, `−x`, `−x−y`, `−y`, `+x−y`), consecutive duplicates
    /// removed. Each lies on the boundary or at most 1 nm outside it.
    #[must_use]
    pub fn corners(&self) -> SmallVec<[Corner; 8]> {
        let o = self;
        let c = |x: Coord, y: Coord, axis: Dir8, diag: Dir8| Corner {
            at: Point::new(x, y),
            axis,
            diag,
        };
        let raw = [
            c(o.x[1], o.s[1] - o.x[1], Dir8::N, Dir8::NE),
            c(o.s[1] - o.y[1], o.y[1], Dir8::E, Dir8::NE),
            c(o.d[0] + o.y[1], o.y[1], Dir8::E, Dir8::SE),
            c(o.x[0], o.x[0] - o.d[0], Dir8::N, Dir8::SE),
            c(o.x[0], o.s[0] - o.x[0], Dir8::N, Dir8::NE),
            c(o.s[0] - o.y[0], o.y[0], Dir8::E, Dir8::NE),
            c(o.d[1] + o.y[0], o.y[0], Dir8::E, Dir8::SE),
            c(o.x[1], o.x[1] - o.d[1], Dir8::N, Dir8::SE),
        ];
        let mut out: SmallVec<[Corner; 8]> = SmallVec::new();
        for k in raw {
            if out.last().is_none_or(|l| l.at != k.at) {
                out.push(k);
            }
        }
        while out.len() > 1 && out[0].at == out[out.len() - 1].at {
            out.pop();
        }
        out
    }

    /// Does the closed segment `a`–`b` meet the open interior? Exact.
    #[must_use]
    pub fn segment_hits_interior(&self, a: Point, b: Point) -> bool {
        // Feasible t ∈ [0, 1] with lo < f(t) < hi for the four linear forms f.
        // Lower bound t > n/d (strict) and upper bound t < n/d, as rationals with d > 0.
        let mut lo: (i128, i128, bool) = (0, 1, false); // t ≥ 0 (closed)
        let mut hi: (i128, i128, bool) = (1, 1, false); // t ≤ 1 (closed)
        let forms = [
            (a.x, b.x, self.x),
            (a.y, b.y, self.y),
            (a.x + a.y, b.x + b.y, self.s),
            (a.x - a.y, b.x - b.y, self.d),
        ];
        // a/b > c/d with b, d > 0  ⟺  a·d > c·b
        let gt = |p: (i128, i128), q: (i128, i128)| p.0 * q.1 > q.0 * p.1;
        for (fa, fb, [l, h]) in forms {
            let (fa, fb, l, h) = (i128::from(fa), i128::from(fb), i128::from(l), i128::from(h));
            let df = fb - fa;
            if df == 0 {
                if !(l < fa && fa < h) {
                    return false;
                }
                continue;
            }
            // l < fa + t·df < h
            let (low, up) =
                if df > 0 { ((l - fa, df), (h - fa, df)) } else { ((fa - h, -df), (fa - l, -df)) };
            if gt(low, (lo.0, lo.1)) || (!gt((lo.0, lo.1), low) && !lo.2) {
                lo = (low.0, low.1, true);
            }
            if gt((hi.0, hi.1), up) || (!gt(up, (hi.0, hi.1)) && !hi.2) {
                hi = (up.0, up.1, true);
            }
        }
        let (l, h) = ((lo.0, lo.1), (hi.0, hi.1));
        if gt(h, l) {
            return true;
        }
        // Equal bounds: non-empty only if both are closed (never here: the strict form
        // constraints make at least one side open unless the interior is degenerate).
        !gt(l, h) && !lo.2 && !hi.2
    }

    /// Translated by `v`.
    #[must_use]
    pub const fn translated(self, v: Point) -> Self {
        let (s, d) = (v.x + v.y, v.x - v.y);
        Self {
            x: [self.x[0] + v.x, self.x[1] + v.x],
            y: [self.y[0] + v.y, self.y[1] + v.y],
            s: [self.s[0] + s, self.s[1] + s],
            d: [self.d[0] + d, self.d[1] + d],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn hull_strategy() -> impl Strategy<Value = Hull> {
        (
            prop::collection::vec((-2_000_000i64..2_000_000, -2_000_000i64..2_000_000), 1..5),
            0i64..300_000,
        )
            .prop_map(|(pts, r)| {
                let pts: Vec<Point> = pts.into_iter().map(|(x, y)| Point::new(x, y)).collect();
                let hull = crate::convex_hull(&pts);
                let pts = if hull.is_empty() { pts[..1].to_vec() } else { hull };
                Hull::polygon(&pts, r)
            })
    }

    #[test]
    fn diag_ceil_is_exact() {
        assert_eq!(diag_ceil(0), 0);
        assert_eq!(diag_ceil(1), 2);
        assert_eq!(diag_ceil(5), 8); // 7.07…
        assert_eq!(diag_ceil(1_000_000), 1_414_214);
        for r in [3i64, 70, 12_345, 1 << 29] {
            let q = i128::from(diag_ceil(r));
            let n = 2 * i128::from(r) * i128::from(r);
            assert!(q * q >= n && (q - 1) * (q - 1) < n, "r={r}");
        }
    }

    #[test]
    fn square_pad_octagon() {
        let h = Hull::polygon(
            &[Point::new(0, 0), Point::new(100, 0), Point::new(100, 100), Point::new(0, 100)],
            0,
        );
        let o = Oct::of_hull(&h, 10);
        assert_eq!(o.x, [-10, 110]);
        assert_eq!(o.y, [-10, 110]);
        assert_eq!(o.s, [-15, 215]);
        assert_eq!(o.d, [-115, 115]);
        assert_eq!(o.corners().len(), 8);
        assert!(o.corners().iter().all(|c| !o.contains_open(c.at) && o.contains(c.at)));
        // Horizontal segment along the top side touches only.
        assert!(!o.segment_hits_interior(Point::new(-50, -10), Point::new(150, -10)));
        assert!(o.segment_hits_interior(Point::new(-50, -9), Point::new(150, -9)));
        // A diagonal along the chamfer touches only.
        assert!(!o.segment_hits_interior(Point::new(-15, 0), Point::new(0, -15)));
        assert!(o.segment_hits_interior(Point::new(-14, 0), Point::new(0, -14)));
        // Segment ending on the boundary from outside.
        assert!(!o.segment_hits_interior(Point::new(-50, 50), Point::new(-10, 50)));
        assert!(o.segment_hits_interior(Point::new(-50, 50), Point::new(-9, 50)));
        // Fully inside, degenerate.
        assert!(o.segment_hits_interior(Point::new(50, 50), Point::new(50, 50)));
    }

    #[test]
    fn half_integer_vertex_rounds_outwards() {
        // x+y ≤ 5 and x−y ≤ 0 meet at (2.5, 2.5).
        let o = Oct { x: [-100, 100], y: [-100, 100], s: [-100, 5], d: [-100, 0] }.normalize();
        for c in o.corners() {
            assert!(!o.contains_open(c.at));
            let near = (-1..=1).any(|dx| (-1..=1).any(|dy| o.contains(c.at + Point::new(dx, dy))));
            assert!(near, "{c:?} too far from {o:?}");
        }
    }

    proptest! {
        #![proptest_config(ProptestConfig {
            cases: std::env::var("FERROUTE_PROP_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(256),
            ..ProptestConfig::default()
        })]

        /// Outside the open interior ⇒ at least `radius + r` from the core.
        #[test]
        fn octagon_is_a_superset(h in hull_strategy(), r in 0i64..200_000,
                                 q in prop::collection::vec((-3_000_000i64..3_000_000, -3_000_000i64..3_000_000), 64)) {
            let o = Oct::of_hull(&h, r);
            for (x, y) in q {
                let p = Point::new(x, y);
                if !o.contains_open(p) {
                    prop_assert!(!h.clearance_violated(&Hull::disk(p, 0), r), "{p:?} {o:?}");
                }
            }
            for c in o.corners() {
                prop_assert!(!o.contains_open(c.at));
                prop_assert!(!h.clearance_violated(&Hull::disk(c.at, 0), r));
                let near = (-1..=1).any(|dx| (-1..=1).any(|dy| o.contains(c.at + Point::new(dx, dy))));
                prop_assert!(near);
            }
        }

        #[test]
        fn normalize_keeps_the_set(h in hull_strategy(), r in 0i64..200_000,
                                   q in prop::collection::vec((-3_000_000i64..3_000_000, -3_000_000i64..3_000_000), 64)) {
            let raw = {
                let o = Oct::of_hull(&h, 0);
                let q2 = diag_ceil(r + h.radius);
                Oct { x: [o.x[0] - r, o.x[1] + r], y: [o.y[0] - r, o.y[1] + r],
                      s: [o.s[0] - q2, o.s[1] + q2], d: [o.d[0] - q2, o.d[1] + q2] }
            };
            let n = raw.normalize();
            prop_assert_eq!(n.normalize(), n);
            for (x, y) in q {
                let p = Point::new(x, y);
                prop_assert_eq!(raw.contains(p), n.contains(p));
            }
        }

        /// The exact segment test agrees with dense rational sampling.
        #[test]
        fn segment_test_matches_sampling(h in hull_strategy(), r in 0i64..200_000,
                                         a in (-3_000_000i64..3_000_000, -3_000_000i64..3_000_000),
                                         b in (-3_000_000i64..3_000_000, -3_000_000i64..3_000_000),
                                         snap in 0u8..3) {
            let o = Oct::of_hull(&h, r);
            let a = Point::new(a.0, a.1);
            let mut b = Point::new(b.0, b.1);
            // Octilinear segments through corners are the interesting (touching) cases.
            if snap > 0 {
                let c = o.corners()[usize::from(snap) % o.corners().len()].at;
                b = c;
            }
            let hits = o.segment_hits_interior(a, b);
            const K: i64 = 256;
            let scaled = Oct {
                x: [o.x[0] * K, o.x[1] * K], y: [o.y[0] * K, o.y[1] * K],
                s: [o.s[0] * K, o.s[1] * K], d: [o.d[0] * K, o.d[1] * K],
            };
            let sampled = (0..=K).any(|t| scaled.contains_open(Point::new(a.x * (K - t) + b.x * t, a.y * (K - t) + b.y * t)));
            if sampled {
                prop_assert!(hits);
            }
            if !hits {
                prop_assert!(!sampled);
            }
        }
    }
}
