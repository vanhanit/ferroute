// SPDX-License-Identifier: AGPL-3.0-only
//! Circular arcs given KiCad-style by start, mid and end points (nm).
//!
//! Everything here is deterministic (INV-DET-3): circle fitting and chord bisection use only
//! IEEE `+ − × ÷ sqrt`, angles use [`crate::detmath::atan2`]. [`Arc::cover`] returns convex
//! capsules whose union is a *superset* of the arc's copper (INV-DRC-1), so the exact
//! clearance predicates stay conservative for curved copper.

use crate::detmath::{atan2, hypot};
use crate::{Coord, Hull, Point};

/// Circle in floating point (centre and radius, nm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle {
    pub cx: f64,
    pub cy: f64,
    pub r: f64,
}

/// An arc from `start` through `mid` to `end`. `mid` must lie strictly inside the arc and
/// split it into two parts of less than 180° each (KiCad writes the true midpoint).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Arc {
    pub start: Point,
    pub mid: Point,
    pub end: Point,
}

#[allow(clippy::cast_precision_loss)]
fn pf(p: Point) -> (f64, f64) {
    (p.x as f64, p.y as f64)
}

impl Arc {
    #[must_use]
    pub const fn new(start: Point, mid: Point, end: Point) -> Self {
        Self { start, mid, end }
    }

    /// Circle through the three points; `None` when they are collinear or coincide.
    #[must_use]
    pub fn circle(&self) -> Option<Circle> {
        let (ax, ay) = pf(self.start);
        let (bx, by) = (pf(self.mid).0 - ax, pf(self.mid).1 - ay);
        let (cx, cy) = (pf(self.end).0 - ax, pf(self.end).1 - ay);
        let d = 2.0 * (bx * cy - by * cx);
        if d == 0.0 {
            return None;
        }
        let (b2, c2) = (bx * bx + by * by, cx * cx + cy * cy);
        let ux = (cy * b2 - by * c2) / d;
        let uy = (bx * c2 - cx * b2) / d;
        Some(Circle { cx: ax + ux, cy: ay + uy, r: hypot(ux, uy) })
    }

    /// Signed sweep (radians, positive = counter-clockwise in the maths frame, i.e.
    /// clockwise on a y-down screen); `None` for a degenerate arc.
    #[must_use]
    pub fn sweep(&self) -> Option<f64> {
        let c = self.circle()?;
        let ang = |p: Point, q: Point| {
            let (px, py) = (pf(p).0 - c.cx, pf(p).1 - c.cy);
            let (qx, qy) = (pf(q).0 - c.cx, pf(q).1 - c.cy);
            atan2(px * qy - py * qx, px * qx + py * qy)
        };
        Some(ang(self.start, self.mid) + ang(self.mid, self.end))
    }

    /// Arc length (nm); the polyline length for a degenerate (collinear) arc.
    #[must_use]
    pub fn length(&self) -> f64 {
        match (self.circle(), self.sweep()) {
            (Some(c), Some(s)) => c.r * s.abs(),
            _ => self.start.dist(self.mid) + self.mid.dist(self.end),
        }
    }

    /// Integer polyline from `start` to `end` whose chords stay within the returned bound
    /// (nm, including the ≤ 1 nm of rounding) of the true arc. Chords are bisected until
    /// their sagitta is at most `max_sag`.
    #[must_use]
    pub fn flatten(&self, max_sag: f64) -> (Vec<Point>, f64) {
        let Some(c) = self.circle() else {
            return (vec![self.start, self.mid, self.end], 0.0);
        };
        let mut pts = vec![self.start];
        let mut worst = 0.0f64;
        for (p, q) in [(self.start, self.mid), (self.mid, self.end)] {
            bisect(&c, pf(p), pf(q), max_sag.max(1.0), 0, &mut pts, &mut worst);
            pts.push(q);
        }
        pts.dedup();
        (pts, worst + 1.0)
    }

    /// Convex hulls covering the copper of this arc drawn `width` wide: a superset of the
    /// true copper (the arc's centre-line swept by a disk of `width / 2`).
    ///
    /// The arc is split into pieces of equal sweep; piece `j` lies in the triangle of its end
    /// points and the meeting point of their tangents, so the triangle grown by `width / 2`
    /// covers its copper. Every vertex is an integer box around the true point (f64 error
    /// bounded generously), except that the arc's own end points are exact and, where an end
    /// tangent is octilinear (exact rational centre), the meeting point is snapped outward
    /// *along* that tangent. Each piece bulges outward by at most `max_sag` in its middle and
    /// not at all at an octilinear end, so copper laid tangentially at exactly the clearance
    /// beside a straight run (a meander foot next to a partner trace) is legal.
    #[must_use]
    pub fn cover(&self, width: Coord, max_sag: f64) -> Vec<Hull> {
        let h = width / 2;
        let (Some(c), Some(sweep)) =
            (self.exact_centre().map(|e| e.circle(self.start)), self.sweep())
        else {
            let pts = [self.start, self.mid, self.end];
            return pts.windows(2).map(|w| Hull::capsule(w[0], w[1], h)).collect();
        };
        let r = c.r;
        let sag = max_sag.max(1.0);
        let step = 2.0 * crate::detmath::acos(r / (r + sag));
        let quarter = std::f64::consts::FRAC_PI_2;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let k = ((sweep.abs() / step.min(quarter)).ceil() as usize).clamp(1, 4096);
        let (sx, sy) = (pf(self.start).0 - c.cx, pf(self.start).1 - c.cy);
        let t0 = atan2(sy, sx);
        #[allow(clippy::cast_precision_loss)]
        let delta = sweep / k as f64;
        let on = |rad: f64, ang: f64| {
            let (sn, cs) = crate::detmath::sin_cos(ang);
            (c.cx + rad * cs, c.cy + rad * sn)
        };
        // Generous bound on the f64 error of every computed point (nm).
        let err = 1e-9 * (c.cx.abs() + c.cy.abs() + 2.0 * r) + 1e-3;
        let bx = |(x, y): (f64, f64)| -> [Point; 4] {
            #[allow(clippy::cast_possible_truncation)]
            let (x0, x1, y0, y1) = (
                (x - err).floor() as Coord,
                (x + err).ceil() as Coord,
                (y - err).floor() as Coord,
                (y + err).ceil() as Coord,
            );
            [Point::new(x0, y0), Point::new(x1, y0), Point::new(x1, y1), Point::new(x0, y1)]
        };
        let tangents = self.end_tangents();
        let mut out = Vec::with_capacity(k);
        #[allow(clippy::cast_precision_loss)]
        for j in 0..k {
            let mut pts: Vec<Point> = Vec::with_capacity(12);
            for (end, idx) in [(self.start, 0), (self.end, k)] {
                if idx == j || idx == j + 1 {
                    pts.push(end);
                }
            }
            for idx in [j, j + 1] {
                if idx != 0 && idx != k {
                    pts.extend(bx(on(r, t0 + delta * idx as f64)));
                }
            }
            let meet = on(r / crate::detmath::cos(delta / 2.0), t0 + delta * (j as f64 + 0.5));
            let snapped = match (j, j + 1 == k) {
                (0, _) => tangents[0].map(|t| (self.start, t)),
                (_, true) => tangents[1].map(|t| (self.end, t)),
                _ => None,
            };
            match snapped {
                Some((p, t)) => pts.push(snap_along(p, t, meet, err)),
                None => pts.extend(bx(meet)),
            }
            // Both tangents exact (one piece): the meeting point lies on both lines; add
            // the end's snap too (their hull still holds the true point).
            if k == 1
                && let (Some(_), Some(t)) = (tangents[0], tangents[1])
            {
                pts.push(snap_along(self.end, t, meet, err));
            }
            let hull = crate::convex_hull(&pts);
            out.push(match hull.len() {
                1 => Hull::disk(hull[0], h),
                2 => Hull::capsule(hull[0], hull[1], h),
                _ => Hull::polygon(&hull, h),
            });
        }
        out
    }

    /// The centre as an exact rational (coordinates ≤ 2³¹, so every product fits i128);
    /// `None` for collinear or coinciding points.
    fn exact_centre(&self) -> Option<ExactCentre> {
        let (b, e) = (self.mid - self.start, self.end - self.start);
        let (bx, by, cx, cy) = (i128::from(b.x), i128::from(b.y), i128::from(e.x), i128::from(e.y));
        let d = 2 * (bx * cy - by * cx);
        let (b2, c2) = (bx * bx + by * by, cx * cx + cy * cy);
        (d != 0).then(|| ExactCentre { ux: cy * b2 - by * c2, uy: bx * c2 - cx * b2, d })
    }

    /// Exact travel directions at the start (pointing ahead) and the end (pointing back)
    /// when the tangent there is octilinear: the centre is rational, so the radius vector
    /// is an exact integer multiple. `None` for other directions or a degenerate arc.
    fn end_tangents(&self) -> [Option<Point>; 2] {
        let Some(ExactCentre { ux, uy, d }) = self.exact_centre() else {
            return [None, None];
        };
        let e = self.end - self.start;
        let (cx, cy) = (i128::from(e.x), i128::from(e.y));
        let dir = |vx: i128, vy: i128, ahead: Point| -> Option<Point> {
            // Radius vector (vx, vy) (any positive or negative scale); tangent ⟂ it.
            let unit = |v: i128| -> Coord {
                match v.signum() {
                    1 => 1,
                    -1 => -1,
                    _ => 0,
                }
            };
            if !(vx == 0 || vy == 0 || vx.abs() == vy.abs()) {
                return None;
            }
            let t = Point::new(-unit(vy), unit(vx));
            match t.dot(ahead).signum() {
                1 => Some(t),
                -1 => Some(-t),
                _ => None,
            }
        };
        // Start: radius vector ∝ (ux, uy). End: (end − start)·d − (ux, uy).
        let start = dir(ux, uy, self.mid - self.start);
        let end = dir(cx * d - ux, cy * d - uy, self.mid - self.end);
        [start, end]
    }
}

/// Exact circle centre relative to `start`: `(ux, uy) / d`.
#[derive(Clone, Copy)]
struct ExactCentre {
    ux: i128,
    uy: i128,
    d: i128,
}

impl ExactCentre {
    /// The circle in f64, centre rounded once from the exact rational.
    #[allow(clippy::cast_precision_loss)]
    fn circle(self, start: Point) -> Circle {
        let (ux, uy) = (self.ux as f64 / self.d as f64, self.uy as f64 / self.d as f64);
        Circle { cx: pf(start).0 + ux, cy: pf(start).1 + uy, r: hypot(ux, uy) }
    }
}

/// The point `p + s·t` on the exact line through `p` along the octilinear `t`, with the
/// integer `s` at or beyond the projection of `q` (computed within `err`).
fn snap_along(p: Point, t: Point, q: (f64, f64), err: f64) -> Point {
    let (tx, ty) = (pf(t).0, pf(t).1);
    let s = ((q.0 - pf(p).0) * tx + (q.1 - pf(p).1) * ty) / (tx * tx + ty * ty);
    #[allow(clippy::cast_possible_truncation)]
    let s = (s + err).ceil().max(0.0) as Coord;
    p + t * s
}

/// Appends the interior points of the minor arc `p → q` (exclusive of both ends).
fn bisect(
    c: &Circle,
    p: (f64, f64),
    q: (f64, f64),
    max_sag: f64,
    depth: u32,
    out: &mut Vec<Point>,
    worst: &mut f64,
) {
    let (mx, my) = ((p.0 + q.0) / 2.0 - c.cx, (p.1 + q.1) / 2.0 - c.cy);
    let d = hypot(mx, my);
    let sag = c.r - d;
    if sag <= max_sag || depth >= 24 || d == 0.0 {
        *worst = worst.max(sag);
        return;
    }
    let m = (c.cx + mx * c.r / d, c.cy + my * c.r / d);
    bisect(c, p, m, max_sag, depth + 1, out, worst);
    #[allow(clippy::cast_possible_truncation)]
    out.push(Point::new(m.0.round() as Coord, m.1.round() as Coord));
    bisect(c, m, q, max_sag, depth + 1, out, worst);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    /// Quarter circle of radius 1 mm centred at the origin: (1,0) → (√½,√½) → (0,1) mm.
    fn quarter() -> Arc {
        Arc::new(Point::new(1_000_000, 0), Point::new(707_107, 707_107), Point::new(0, 1_000_000))
    }

    #[test]
    fn circle_sweep_and_length() {
        let a = quarter();
        let c = a.circle().expect("circle");
        assert!(c.cx.abs() < 1.0 && c.cy.abs() < 1.0 && (c.r - 1e6).abs() < 1.0, "{c:?}");
        let s = a.sweep().expect("sweep");
        // The integer mid is ≤ 0.5 nm off the circle, which moves the centre by ~1 nm.
        assert!((s - FRAC_PI_2).abs() < 1e-5, "{s}");
        assert!((a.length() - 1e6 * FRAC_PI_2).abs() < 10.0, "{}", a.length());
        let rev = Arc::new(a.end, a.mid, a.start);
        assert!((rev.sweep().expect("sweep") + FRAC_PI_2).abs() < 1e-5, "reversed is negative");
        // A 270° arc (mid on the far side) is measured correctly.
        let big = Arc::new(Point::new(1_000_000, 0), Point::new(-707_107, -707_107), a.end);
        assert!((big.length() - 1e6 * 1.5 * PI).abs() < 20.0, "{}", big.length());
    }

    #[test]
    fn degenerate_arcs_fall_back_to_the_polyline() {
        let line = Arc::new(Point::new(0, 0), Point::new(5, 0), Point::new(10, 0));
        assert_eq!(line.circle(), None);
        assert_eq!(line.length(), 10.0);
        assert_eq!(line.flatten(1.0), (vec![line.start, line.mid, line.end], 0.0));
    }

    #[test]
    fn flatten_stays_within_the_bound_and_keeps_endpoints() {
        let a = quarter();
        let (pts, bound) = a.flatten(500.0);
        assert_eq!((pts[0], *pts.last().expect("end")), (a.start, a.end));
        assert!(pts.contains(&a.mid));
        assert!(bound <= 501.0 && pts.len() >= 5, "{bound} {}", pts.len());
        let c = a.circle().expect("circle");
        for p in &pts {
            let r = hypot(p.x as f64 - c.cx, p.y as f64 - c.cy);
            assert!((r - c.r).abs() <= 1.0, "vertex on the circle: {r}");
        }
    }

    #[test]
    fn cover_is_a_superset_of_the_copper() {
        let a = quarter();
        let w = 250_000;
        let hulls = a.cover(w, 2_000.0);
        let c = a.circle().expect("circle");
        // Sample the true copper (annular sector) densely: every sample is covered.
        for i in 0..=400 {
            let t = FRAC_PI_2 * f64::from(i) / 400.0;
            for k in [-1.0, -0.5, 0.0, 0.5, 1.0] {
                let r = c.r + k * f64::from(w as i32) / 2.0;
                #[allow(clippy::cast_possible_truncation)]
                let p = Point::new((r * t.cos()).round() as Coord, (r * t.sin()).round() as Coord);
                assert!(
                    hulls.iter().any(|h| h.clearance_violated(&Hull::disk(p, 0), 1)),
                    "uncovered copper at {p:?}"
                );
            }
        }
    }

    /// Samples the true copper of `a` drawn `w` wide (annular sector and round end caps) and
    /// asserts every sample lies in the cover.
    fn assert_covers(a: Arc, w: Coord) {
        let hulls = a.cover(w, 2_000.0);
        let c = a.circle().expect("circle");
        let s = a.sweep().expect("sweep");
        let (sx, sy) = (a.start.x as f64 - c.cx, a.start.y as f64 - c.cy);
        let t0 = crate::detmath::atan2(sy, sx);
        // 1 nm inside the true boundary: samples are rounded to integers.
        let h = w as f64 / 2.0 - 1.0;
        let covered = |x: f64, y: f64| {
            #[allow(clippy::cast_possible_truncation)]
            let p = Point::new(x.round() as Coord, y.round() as Coord);
            hulls.iter().any(|hh| hh.clearance_violated(&Hull::disk(p, 0), 1))
        };
        for i in 0..=400 {
            let (sn, cs) = crate::detmath::sin_cos(t0 + s * f64::from(i) / 400.0);
            for k in [-1.0, -0.5, 0.0, 0.5, 1.0] {
                let r = c.r + k * h;
                assert!(covered(c.cx + r * cs, c.cy + r * sn), "uncovered copper at {i} {k}");
            }
        }
        for e in [a.start, a.end] {
            for i in 0..32 {
                let (sn, cs) = crate::detmath::sin_cos(f64::from(i) * PI / 16.0);
                assert!(covered(e.x as f64 + h * cs, e.y as f64 + h * sn), "uncovered cap");
            }
        }
    }

    #[test]
    fn cover_is_a_superset_for_any_orientation() {
        let w = 200_000;
        assert_covers(quarter(), w);
        assert_covers(Arc::new(quarter().end, quarter().mid, quarter().start), w);
        // Exact circle, diagonal run (local Pythagorean point in a 45° frame).
        let (u, n) = (Point::new(1, 1), Point::new(1, -1));
        let at = |x: Coord, y: Coord| Point::new(3_000_000, 2_000_000) + u * x + n * y;
        assert_covers(Arc::new(at(0, 0), at(300_000, 100_000), at(500_000, 500_000)), w);
        // A long shallow arc and a near half circle.
        assert_covers(
            Arc::new(Point::new(0, 0), Point::new(5_000_000, 40_000), Point::new(10_000_000, 0)),
            w,
        );
        assert_covers(
            Arc::new(Point::new(0, 0), Point::new(1_000_000, 990_000), Point::new(2_000_000, 1)),
            w,
        );
    }

    /// A meander foot: a quarter arc leaving a straight run tangentially, its outer side
    /// facing a partner trace at exactly the clearance. The cover adds nothing outward at
    /// the arc's octilinear ends, so the partner is legal (INV-DRC-1 still holds).
    #[test]
    fn cover_is_exact_on_the_outer_side_of_octilinear_ends() {
        let (w, g, r) = (250_000, 200_000, 500_000);
        // Centre (0, r); start straight above it (tangent along x), end to its right.
        let a = Arc::new(Point::new(0, 0), Point::new(300_000, r - 400_000), Point::new(r, r));
        let hulls = a.cover(w, 2_000.0);
        let along =
            Hull::capsule(Point::new(-2_000_000, -(w + g)), Point::new(2_000_000, -(w + g)), w / 2);
        let beside =
            Hull::capsule(Point::new(r + w + g, r), Point::new(r + w + g, 3_000_000), w / 2);
        for p in [&along, &beside] {
            assert!(hulls.iter().all(|h| !h.clearance_violated(p, g)), "{p:?}");
            // ... and the cover is not loose: 1 nm closer violates.
            let q = p.translated(if p == &along { Point::new(0, 1) } else { Point::new(-1, 0) });
            assert!(hulls.iter().any(|h| h.clearance_violated(&q, g)), "{q:?}");
        }
        assert_covers(a, w);
    }

    proptest::proptest! {
        #![proptest_config(proptest::prelude::ProptestConfig {
            cases: std::env::var("FERROUTE_PROP_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(256),
            ..proptest::prelude::ProptestConfig::default()
        })]

        /// INV-DRC-1: the cover holds the copper of any arc (rounded integer points, any
        /// radius, centre and sweep up to 340°).
        #[test]
        fn cover_holds_the_copper_of_random_arcs(
            cx in -50_000_000i64..50_000_000, cy in -50_000_000i64..50_000_000,
            r in 50_000i64..20_000_000, a0 in 0.0f64..std::f64::consts::TAU, sweep in -5.9f64..5.9,
            w in 50_000i64..1_000_000,
        ) {
            proptest::prop_assume!(sweep.abs() > 0.05);
            #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
            let at = |t: f64| {
                let (sn, cs) = crate::detmath::sin_cos(t);
                Point::new((cx as f64 + r as f64 * cs).round() as Coord,
                           (cy as f64 + r as f64 * sn).round() as Coord)
            };
            let a = Arc::new(at(a0), at(a0 + sweep / 2.0), at(a0 + sweep));
            proptest::prop_assume!(a.circle().is_some());
            assert_covers(a, w);
        }
    }
}
