// SPDX-License-Identifier: AGPL-3.0-only
//! Integer polygon booleans for copper pours (`i_overlay`, exact `i64` engine).
//!
//! Fills are sets of [`Region`]s (an outer ring plus hole rings). KiCad stores holes as
//! *bridged* single outlines, so [`regions_of`] resolves them and [`bridge`] writes them
//! back. Obstacles are approximated by **circumscribing** convex polygons
//! ([`circumscribed`]): they always contain the true keep-out region, so a difference never
//! leaves copper inside it (the new fill is a subset of the legal one). All vertices are
//! integers; results are deterministic.

use crate::{Coord, Hull, Point, Polygon, Segment, convex_hull, orient, segments_intersect};
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::{Overlay, ShapeType};
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::int::angle::Angle;
use i_overlay::i_float::int::point::IntPoint;
use i_overlay::mesh::int::outline::offset::IntOutlineOffset;
use i_overlay::mesh::int::style::{IntLineJoin, IntOutlineStyle};

type Ip = IntPoint<i64>;
type Shape = Vec<Vec<Ip>>;

/// Extra nanometres added to every obstacle so that vertex rounding of the circumscribing
/// polygon and of boolean intersection points can never reach into the true keep-out.
pub const SAFETY_NM: Coord = 3;

/// A connected copper region: outer ring and holes (no bridges).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Region {
    pub outer: Vec<Point>,
    pub holes: Vec<Vec<Point>>,
}

impl Region {
    /// Twice the net area (outer minus holes), in nm².
    #[must_use]
    pub fn area2(&self) -> i128 {
        ring_area2(&self.outer).abs() - self.holes.iter().map(|h| ring_area2(h).abs()).sum::<i128>()
    }

    /// Point-in-region (boundary counts as inside the outer ring and outside the holes).
    #[must_use]
    pub fn contains(&self, p: Point) -> bool {
        let inside = |r: &Vec<Point>| Polygon::new(r.clone()).contains(p);
        inside(&self.outer) && !self.holes.iter().any(inside)
    }

    /// Bounding box of the outer ring.
    #[must_use]
    pub fn bbox(&self) -> Option<crate::Rect> {
        crate::Rect::from_points(&self.outer)
    }
}

fn ring_area2(pts: &[Point]) -> i128 {
    let n = pts.len();
    (0..n).map(|i| pts[i].cross(pts[(i + 1) % n])).sum()
}

fn ip(p: Point) -> Ip {
    IntPoint::new(p.x, p.y)
}

fn pt(p: &Ip) -> Point {
    Point::new(p.x, p.y)
}

/// Ring as engine points with the requested winding (`ccw` = positive shoelace area).
fn ring(pts: &[Point], ccw: bool) -> Vec<Ip> {
    let mut v: Vec<Ip> = pts.iter().map(|&p| ip(p)).collect();
    if (ring_area2(pts) > 0) != ccw {
        v.reverse();
    }
    v
}

fn shape_of(r: &Region) -> Shape {
    let mut s = vec![ring(&r.outer, true)];
    s.extend(r.holes.iter().map(|h| ring(h, false)));
    s
}

fn regions_from(shapes: Vec<Shape>) -> Vec<Region> {
    shapes
        .into_iter()
        .filter_map(|s| {
            let mut it = s.into_iter();
            let outer: Vec<Point> = it.next()?.iter().map(pt).collect();
            (outer.len() >= 3)
                .then(|| Region { outer, holes: it.map(|h| h.iter().map(pt).collect()).collect() })
        })
        .collect()
}

fn run(subject: &[Shape], clip: &[Shape], rule: OverlayRule) -> Vec<Region> {
    let cap = subject.iter().chain(clip).flatten().map(Vec::len).sum();
    let mut ov = Overlay::<i64>::new(cap);
    for s in subject {
        ov.add_source(s, ShapeType::Subject);
    }
    for s in clip {
        ov.add_source(s, ShapeType::Clip);
    }
    regions_from(ov.overlay(rule, FillRule::NonZero))
}

/// Resolves (possibly bridged, self-touching, overlapping) polygons into disjoint regions
/// with explicit holes (their union).
#[must_use]
pub fn regions_of(polys: &[Polygon]) -> Vec<Region> {
    let shapes: Vec<Shape> =
        polys.iter().filter(|p| p.pts.len() >= 3).map(|p| vec![ring(&p.pts, true)]).collect();
    run(&shapes, &[], OverlayRule::Subject)
}

/// `subject` minus the union of `clips` (any winding).
#[must_use]
pub fn difference(subject: &[Region], clips: &[Polygon]) -> Vec<Region> {
    if clips.is_empty() {
        return subject.to_vec();
    }
    let s: Vec<Shape> = subject.iter().map(shape_of).collect();
    let c: Vec<Shape> =
        clips.iter().filter(|p| p.pts.len() >= 3).map(|p| vec![ring(&p.pts, true)]).collect();
    run(&s, &c, OverlayRule::Difference)
}

/// Intersection of two region sets.
#[must_use]
pub fn intersection(a: &[Region], b: &[Region]) -> Vec<Region> {
    let (a, b): (Vec<Shape>, Vec<Shape>) =
        (a.iter().map(shape_of).collect(), b.iter().map(shape_of).collect());
    run(&a, &b, OverlayRule::Intersect)
}

/// Union of two region sets.
#[must_use]
pub fn union(a: &[Region], b: &[Region]) -> Vec<Region> {
    let (a, b): (Vec<Shape>, Vec<Shape>) =
        (a.iter().map(shape_of).collect(), b.iter().map(shape_of).collect());
    run(&a, &b, OverlayRule::Union)
}

/// Offsets every region by `d` nm (positive grows copper, negative shrinks it). Convex
/// corners are mitred (clipped), so a grow after a shrink restores sharp corners.
#[must_use]
pub fn offset(regions: &[Region], d: Coord) -> Vec<Region> {
    if regions.is_empty() || d == 0 {
        return regions.to_vec();
    }
    let shapes: Vec<Shape> = regions.iter().map(shape_of).collect();
    let style =
        IntOutlineStyle::<i64>::new(d).line_join(IntLineJoin::Miter(Angle::from_bits(357_913_941)));
    shapes.outline(&style).map(regions_from).unwrap_or_default()
}

/// [`offset`] with bevelled convex corners: growing never reaches beyond the true (round)
/// offset, so `offset_bevel(offset(r, -d), d)` is a conservative morphological opening
/// (a mitred grow restores acute tips, e.g. the neck between two nearby holes).
#[must_use]
pub fn offset_bevel(regions: &[Region], d: Coord) -> Vec<Region> {
    if regions.is_empty() || d == 0 {
        return regions.to_vec();
    }
    let shapes: Vec<Shape> = regions.iter().map(shape_of).collect();
    let style = IntOutlineStyle::<i64>::new(d).line_join(IntLineJoin::Bevel);
    shapes.outline(&style).map(regions_from).unwrap_or_default()
}

/// Thins out near-coincident ring vertices (they make KiCad's fill triangulation, which its
/// DRC collides against, misreport overlaps). A vertex closer than `any` to a neighbour is
/// dropped whatever its turn (the boundary moves by less than `any`, so the result stays
/// inside `r ⊕ any`: erode first by more than that); one closer than `convex` is dropped
/// only where it is convex on the copper side (or collinear), which just cuts a corner off
/// the copper. An outer ring left with fewer than three vertices drops its region; holes
/// are dropped only when every point of the hole is provably within `fill` of its boundary
/// ([`thin_hole`]: boolean sliver artefacts), so the caller must erode by `fill` more.
/// Turn-independent drops happen in at most
/// [`ANY_SWEEPS`] sweeps, so the boundary moves by less than `ANY_SWEEPS * any` in total.
#[must_use]
pub fn simplify(regions: &[Region], any: Coord, convex: Coord, fill: Coord) -> Vec<Region> {
    let a2 = u128::from(any.unsigned_abs()).pow(2);
    let e2 = u128::from(convex.unsigned_abs()).pow(2);
    // `copper_left`: the copper lies left of the ring's direction of travel.
    let ring = |r: &[Point], copper_left: bool| -> Option<Vec<Point>> {
        let mut pts = r.to_vec();
        let mut sweep = 0usize;
        loop {
            let n = pts.len();
            if n < 3 {
                return None;
            }
            let mut keep = vec![true; n];
            let mut dropped = false;
            for i in 0..n {
                let (p, q, nx) = (pts[(i + n - 1) % n], pts[i], pts[(i + 1) % n]);
                // Never drop two neighbours in one sweep (the ring wraps: vertex n - 1 also
                // checks vertex 0): each decision sees its true neighbours.
                let (dp, dn) = ((q - p).norm2(), (nx - q).norm2());
                if !keep[(i + n - 1) % n] || !keep[(i + 1) % n] || dp >= e2 && dn >= e2 {
                    continue;
                }
                let o = orient(p, q, nx);
                let convex = if copper_left { o >= 0 } else { o <= 0 };
                // Turn-independent drops only in the first sweeps: within one sweep no two
                // neighbours go, so the boundary moves by less than `any` per sweep.
                if convex || sweep < ANY_SWEEPS && (dp < a2 || dn < a2) {
                    keep[i] = false;
                    dropped = true;
                }
            }
            if !dropped {
                return Some(pts);
            }
            let left = keep.iter().filter(|&&k| k).count();
            if left < 3 {
                return None;
            }
            pts = pts.into_iter().zip(keep).filter_map(|(p, k)| k.then_some(p)).collect();
            sweep += 1;
        }
    };
    regions
        .iter()
        .filter_map(|g| {
            let outer_ccw = ring_area2(&g.outer) > 0;
            let outer = ring(&g.outer, outer_ccw)?;
            let holes = g
                .holes
                .iter()
                .filter(|h| !thin_hole(h, fill))
                .map(|h| {
                    // Copper is outside a hole: left of travel when the hole runs clockwise.
                    // Dropping a hole would add copper: a hole that cannot be thinned stays.
                    let h_ccw = ring_area2(h) > 0;
                    ring(h, !h_ccw).unwrap_or_else(|| h.clone())
                })
                .collect();
            Some(Region { outer, holes })
        })
        .collect()
}

/// `true` when the inradius of hole ring `h` is provably at most `fill`, from exact integer
/// bounds: a convex ring has inradius `r <= 2A / P`, and its perimeter `P` is at least the
/// sum of the Chebyshev edge lengths; any simple ring contains its incircle, so
/// `pi * r^2 <= A` and `A <= 3 * fill^2` suffices.
fn thin_hole(h: &[Point], fill: Coord) -> bool {
    let n = h.len();
    if fill <= 0 || n < 3 {
        return n < 3 && fill > 0;
    }
    let area2 = ring_area2(h).unsigned_abs();
    let f = u128::from(fill.unsigned_abs());
    if area2 <= 6 * f * f {
        return true;
    }
    let turns = (0..n).map(|i| orient(h[i], h[(i + 1) % n], h[(i + 2) % n]));
    let convex = turns.clone().all(|o| o >= 0) || turns.into_iter().all(|o| o <= 0);
    let cheb: u128 = (0..n)
        .map(|i| {
            let d = h[(i + 1) % n] - h[i];
            u128::from(d.x.unsigned_abs().max(d.y.unsigned_abs()))
        })
        .sum();
    // 2A = area2 / 1 (ring_area2 is twice the area): r <= area2 / P <= area2 / cheb.
    convex && area2 <= f * cheb
}

/// Sweeps of [`simplify`] that may drop a vertex whatever its turn.
pub const ANY_SWEEPS: usize = 4;

const SEC_PI_32: f64 = 1.004_838_572_376_311_4;

#[rustfmt::skip]
#[allow(clippy::approx_constant)] // the unit-circle table is literal on purpose (frozen, libm-free)
const UNIT: [(f64, f64); 32] = [
    (1.0, 0.0), (0.980_785_280_403_230_4, 0.195_090_322_016_128_25),
    (0.923_879_532_511_286_7, 0.382_683_432_365_089_8), (0.831_469_612_302_545_2, 0.555_570_233_019_602_2),
    (0.707_106_781_186_547_6, 0.707_106_781_186_547_5), (0.555_570_233_019_602_3, 0.831_469_612_302_545_2),
    (0.382_683_432_365_089_84, 0.923_879_532_511_286_7), (0.195_090_322_016_128_33, 0.980_785_280_403_230_4),
    (6.123_233_995_736_766e-17, 1.0), (-0.195_090_322_016_128_2, 0.980_785_280_403_230_4),
    (-0.382_683_432_365_089_7, 0.923_879_532_511_286_7), (-0.555_570_233_019_602, 0.831_469_612_302_545_5),
    (-0.707_106_781_186_547_5, 0.707_106_781_186_547_6), (-0.831_469_612_302_545_3, 0.555_570_233_019_602_2),
    (-0.923_879_532_511_286_7, 0.382_683_432_365_089_9), (-0.980_785_280_403_230_4, 0.195_090_322_016_128_6),
    (-1.0, 1.224_646_799_147_353_2e-16), (-0.980_785_280_403_230_4, -0.195_090_322_016_128_36),
    (-0.923_879_532_511_286_8, -0.382_683_432_365_089_67), (-0.831_469_612_302_545_5, -0.555_570_233_019_602),
    (-0.707_106_781_186_547_7, -0.707_106_781_186_547_5), (-0.555_570_233_019_602_2, -0.831_469_612_302_545_2),
    (-0.382_683_432_365_090_34, -0.923_879_532_511_286_5), (-0.195_090_322_016_128_66, -0.980_785_280_403_230_3),
    (-1.836_970_198_721_029_7e-16, -1.0), (0.195_090_322_016_128_3, -0.980_785_280_403_230_4),
    (0.382_683_432_365_09, -0.923_879_532_511_286_6), (0.555_570_233_019_601_8, -0.831_469_612_302_545_5),
    (0.707_106_781_186_547_4, -0.707_106_781_186_547_7), (0.831_469_612_302_545_2, -0.555_570_233_019_602_2),
    (0.923_879_532_511_286_5, -0.382_683_432_365_090_4), (0.980_785_280_403_230_3, -0.195_090_322_016_128_72),
];

/// Convex polygon (CCW in a y-up frame) that **contains** `hull` grown by `extra`:
/// the hull core ⊕ a disk of radius `hull.radius + extra`, outer-approximated by 32-gons
/// around every core vertex plus [`SAFETY_NM`]. Never smaller than the true shape.
#[must_use]
pub fn circumscribed(hull: &Hull, extra: Coord) -> Polygon {
    #[allow(clippy::cast_precision_loss)]
    let rc = (hull.radius + extra.max(0)) as f64 * SEC_PI_32 + (2 * SAFETY_NM) as f64;
    let mut cloud: Vec<Point> = Vec::with_capacity(hull.pts.len() * UNIT.len());
    for c in &hull.pts {
        for &(ux, uy) in &UNIT {
            #[allow(clippy::cast_possible_truncation)]
            let (dx, dy) = ((ux * rc).round() as Coord, (uy * rc).round() as Coord);
            cloud.push(Point::new(c.x + dx, c.y + dy));
        }
    }
    Polygon::new(convex_hull(&cloud))
}

/// `true` when segment `s` (bridge candidate) cleanly crosses no edge of `rings` apart from
/// touching at its own endpoints.
fn bridge_clear(s: Segment, rings: &[&[Point]]) -> bool {
    for r in rings {
        let n = r.len();
        for i in 0..n {
            let e = Segment::new(r[i], r[(i + 1) % n]);
            let incident = [e.a, e.b].iter().filter(|&&q| q == s.a || q == s.b).count();
            if incident == 0 {
                if segments_intersect(s, e) {
                    return false;
                }
            } else if orient(e.a, e.b, s.a) == 0 && orient(e.a, e.b, s.b) == 0 {
                // collinear with an incident edge: the bridge would overlap it
                if e.a != e.b {
                    return false;
                }
            } else {
                // an incident edge touches only at the shared endpoint, except when the
                // *other* bridge endpoint lies on it
                let other_on_edge = [s.a, s.b].iter().any(|&q| {
                    q != e.a
                        && q != e.b
                        && orient(e.a, e.b, q) == 0
                        && segments_intersect(e, Segment::new(q, q))
                });
                if other_on_edge {
                    return false;
                }
            }
        }
    }
    true
}

/// KiCad-style single outline for `region`: every hole is joined to the outer ring (or to an
/// already joined hole) by a zero-width bridge. `None` when no valid bridge exists (the
/// caller must then drop the region, never emit it without its hole).
#[must_use]
pub fn bridge(region: &Region) -> Option<Polygon> {
    let mut outer = region.outer.clone();
    if ring_area2(&outer) < 0 {
        outer.reverse();
    }
    let mut holes: Vec<Vec<Point>> = region
        .holes
        .iter()
        .map(|h| {
            let mut h = h.clone();
            if ring_area2(&h) > 0 {
                h.reverse();
            }
            h
        })
        .collect();
    // Leftmost hole first (deterministic order).
    holes.sort_by_key(|h| h.iter().min().copied());
    let mut merged = outer;
    for k in 0..holes.len() {
        let h = &holes[k];
        let (ih, &hp) = h.iter().enumerate().min_by_key(|&(_, p)| *p)?;
        let rest: Vec<&[Point]> = std::iter::once(merged.as_slice())
            .chain(holes[k..].iter().map(Vec::as_slice))
            .collect();
        let mut cand: Vec<(u128, usize)> =
            merged.iter().enumerate().map(|(i, &q)| ((q - hp).norm2(), i)).collect();
        cand.sort_unstable();
        let iv = cand
            .iter()
            .find(|&&(_, i)| {
                // `rest` already contains hole `k` itself, so bridge crossings of its edges are caught
                bridge_clear(Segment::new(hp, merged[i]), &rest)
            })
            .map(|&(_, i)| i)?;
        let mut next = Vec::with_capacity(merged.len() + h.len() + 2);
        next.extend_from_slice(&merged[..=iv]);
        next.extend_from_slice(&h[ih..]);
        next.extend_from_slice(&h[..=ih]);
        next.push(merged[iv]);
        next.extend_from_slice(&merged[iv + 1..]);
        merged = next;
    }
    Some(Polygon::new(merged))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Rng;

    fn sq(x0: i64, y0: i64, x1: i64, y1: i64) -> Polygon {
        Polygon::new(vec![
            Point::new(x0, y0),
            Point::new(x1, y0),
            Point::new(x1, y1),
            Point::new(x0, y1),
        ])
    }

    fn area2(rs: &[Region]) -> i128 {
        rs.iter().map(Region::area2).sum()
    }

    /// Consecutive vertex pairs (closing pair included) closer than `eps`.
    fn near_pairs(rs: &[Region], eps: Coord) -> usize {
        let e2 = u128::from(eps.unsigned_abs()).pow(2);
        let count = |r: &[Point]| {
            (0..r.len()).filter(|&i| (r[(i + 1) % r.len()] - r[i]).norm2() < e2).count()
        };
        rs.iter().map(|g| count(&g.outer) + g.holes.iter().map(|h| count(h)).sum::<usize>()).sum()
    }

    #[test]
    fn simplify_cuts_near_coincident_convex_corners_and_keeps_dents_and_holes() {
        // Counter-clockwise square (copper on the left) with a doubled convex corner at
        // (1000, 0) and a near-coincident dent pair on the top edge.
        let r = Region {
            outer: vec![
                Point::new(0, 0),
                Point::new(998, 0),
                Point::new(1000, 2),
                Point::new(1000, 1000),
                Point::new(600, 1000),
                Point::new(599, 997),
                Point::new(598, 1000),
                Point::new(0, 1000),
            ],
            holes: vec![vec![Point::new(400, 400), Point::new(401, 400), Point::new(400, 401)]],
        };
        let s = simplify(std::slice::from_ref(&r), 0, 10, 0);
        assert_eq!(s.len(), 1);
        assert!(
            !s[0].outer.contains(&Point::new(998, 0)) || !s[0].outer.contains(&Point::new(1000, 2))
        );
        // The dent (599, 997) is reflex on the copper side: removing it would add copper.
        assert!(s[0].outer.contains(&Point::new(599, 997)));
        // ... unless it is within `any` of a neighbour (the caller eroded by more first).
        let t = simplify(std::slice::from_ref(&r), 5, 10, 0);
        let outer = Region { outer: t[0].outer.clone(), holes: Vec::new() };
        assert_eq!(near_pairs(&[outer], 5), 0, "{:?}", t[0].outer);
        assert_eq!(s[0].holes.len(), 1, "a hole is never dropped");
        assert_eq!(area2(&intersection(&s, &[r])), area2(&s), "never grows");
    }

    #[test]
    fn simplify_fills_sliver_holes_whose_inradius_is_provably_small() {
        let square = vec![
            Point::new(0, 0),
            Point::new(100_000, 0),
            Point::new(100_000, 100_000),
            Point::new(0, 100_000),
        ];
        // A 25 µm long, ~2 nm wide triangle (boolean artefact) and a real 10 µm hole.
        let sliver = vec![
            Point::new(20_000, 50_000),
            Point::new(45_000, 50_002),
            Point::new(20_001, 50_004),
        ];
        let real = vec![
            Point::new(60_000, 60_000),
            Point::new(70_000, 60_000),
            Point::new(70_000, 70_000),
            Point::new(60_000, 70_000),
        ];
        let r = Region { outer: square, holes: vec![sliver, real.clone()] };
        let s = simplify(std::slice::from_ref(&r), 20, 1_000, 20);
        assert_eq!(s[0].holes.len(), 1, "the sliver goes, the real hole stays");
        assert_eq!(ring_area2(&s[0].holes[0]).abs(), ring_area2(&real).abs());
        // Without hole filling both stay.
        assert_eq!(simplify(std::slice::from_ref(&r), 20, 1_000, 0)[0].holes.len(), 2);
    }

    #[test]
    fn opened_and_simplified_fill_stays_inside_the_region_with_few_near_vertices() {
        // Fill-like regions: a square minus random circumscribed disks (round obstacles),
        // opened like the refill does (bevelled grow, no final intersection).
        let eps = 1_000;
        let mut rng = Rng::new(0x51_4d_50);
        let (mut before, mut after) = (0usize, 0usize);
        for _ in 0..40 {
            let base = regions_of(&[sq(0, 0, 2_000_000, 2_000_000)]);
            let obs: Vec<Polygon> = (0..12)
                .map(|_| {
                    let c = Point::new(
                        i64::try_from(rng.below(2_000_000)).unwrap(),
                        i64::try_from(rng.below(2_000_000)).unwrap(),
                    );
                    let r = 50_000 + i64::try_from(rng.below(150_000)).unwrap();
                    circumscribed(&Hull::disk(c, r), 0)
                })
                .collect();
            let cut = difference(&base, &obs);
            let any = 20;
            #[allow(clippy::cast_possible_wrap)]
            let margin = ANY_SWEEPS as Coord * any + any + SAFETY_NM;
            let opened = offset_bevel(&offset(&cut, -(45_000 + margin)), 45_000);
            // The opening alone already stays inside the cut region.
            assert_eq!(area2(&intersection(&opened, &cut)), area2(&opened));
            let s = simplify(&opened, any, eps, any);
            // S ⊆ cut  ⇔  area(S ∩ cut) == area(S): the turn-independent drops move the
            // boundary by < ANY_SWEEPS * any <= margin.
            assert_eq!(area2(&intersection(&s, &cut)), area2(&s), "simplify left the region");
            assert_eq!(near_pairs(&s, 1), 0, "no duplicate vertices");
            assert!(area2(&s) > area2(&opened) * 999 / 1000, "simplify lost real copper");
            before += near_pairs(&opened, eps);
            after += near_pairs(&s, eps);
        }
        assert!(before > 0, "the test regions must contain near-coincident vertices");
        // Convex near pairs go (about 70 %); reflex ones stay, as removing them would add
        // copper.
        assert!(after * 2 <= before, "near pairs {before} -> {after}");
    }

    #[test]
    fn square_minus_inner_square_is_a_ring() {
        let base = regions_of(&[sq(0, 0, 100, 100)]);
        let r = difference(&base, &[sq(40, 40, 60, 60)]);
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].holes.len(), 1);
        assert_eq!(area2(&r), 2 * (100 * 100 - 20 * 20));
    }

    #[test]
    fn square_minus_capsule_cuts_the_square_in_two() {
        let base = regions_of(&[sq(0, 0, 1_000_000, 1_000_000)]);
        let cap = circumscribed(
            &Hull::capsule(Point::new(-10, 500_000), Point::new(1_000_010, 500_000), 50_000),
            100_000,
        );
        let r = difference(&base, &[cap]);
        assert_eq!(r.len(), 2, "{r:?}");
        // gap >= 2 * (50_000 + 100_000) between the halves
        for reg in &r {
            let bb = reg.bbox().unwrap();
            assert!(bb.max.y < 350_000 || bb.min.y > 650_000, "{bb:?}");
        }
    }

    #[test]
    fn bridged_input_is_resolved_and_bridge_round_trips() {
        let base = regions_of(&[sq(0, 0, 100, 100)]);
        let ring = difference(&base, &[sq(40, 40, 60, 60)]);
        let bridged = bridge(&ring[0]).expect("bridge");
        assert!(bridged.pts.len() >= 10);
        let back = regions_of(&[bridged]);
        assert_eq!(back.len(), 1);
        assert_eq!(back[0].holes.len(), 1);
        assert_eq!(area2(&back), area2(&ring));
    }

    #[test]
    fn multiple_holes_bridge_and_round_trip() {
        let base = regions_of(&[sq(0, 0, 1000, 1000)]);
        let holes: Vec<Polygon> = (0..4)
            .flat_map(|i| {
                (0..3).map(move |j| sq(100 + i * 200, 100 + j * 300, 200 + i * 200, 200 + j * 300))
            })
            .collect();
        let r = difference(&base, &holes);
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].holes.len(), 12);
        let b = bridge(&r[0]).expect("bridge");
        let back = regions_of(&[b]);
        assert_eq!(back.len(), 1);
        assert_eq!(back[0].holes.len(), 12);
        assert_eq!(area2(&back), area2(&r));
    }

    #[test]
    fn offset_opening_removes_thin_necks_and_keeps_bulk() {
        let wide = sq(0, 0, 1000, 1000);
        let thin = sq(1000, 495, 1500, 505);
        let blob = sq(1500, 0, 2500, 1000);
        let base = regions_of(&[wide, thin, blob]);
        assert_eq!(base.len(), 1);
        let opened = intersection(&offset(&offset(&base, -20), 20), &base);
        assert_eq!(opened.len(), 2, "{opened:?}");
        assert_eq!(area2(&opened), 2 * 2 * 1_000_000);
    }

    #[test]
    fn circumscribed_contains_the_exact_shape() {
        let h = Hull::capsule(Point::new(0, 0), Point::new(1_000_000, 300_000), 100_000);
        let c = circumscribed(&h, 200_000);
        let mut rng = Rng::new(3);
        for _ in 0..2000 {
            let p =
                Point::new(rng.range_i64(-600_000, 1_600_000), rng.range_i64(-600_000, 900_000));
            let near = h.clearance_violated(&Hull::disk(p, 0), 200_000);
            if near {
                assert!(c.contains(p), "{p:?} inside the exact keep-out but outside the polygon");
            }
        }
    }

    #[test]
    fn difference_result_never_enters_the_keepout_and_is_deterministic() {
        let mut rng = Rng::new(11);
        let hulls: Vec<Hull> = (0..12)
            .map(|_| {
                let a = Point::new(rng.range_i64(0, 4_000_000), rng.range_i64(0, 4_000_000));
                let b = Point::new(rng.range_i64(0, 4_000_000), rng.range_i64(0, 4_000_000));
                Hull::capsule(a, b, rng.range_i64(50_000, 200_000))
            })
            .collect();
        let clr = 250_000;
        let obstacles: Vec<Polygon> = hulls.iter().map(|h| circumscribed(h, clr)).collect();
        let base = regions_of(&[sq(0, 0, 4_000_000, 4_000_000)]);
        let a = difference(&base, &obstacles);
        assert_eq!(a, difference(&base, &obstacles));
        let mut inside = 0;
        for _ in 0..20_000 {
            let p = Point::new(rng.range_i64(1, 3_999_999), rng.range_i64(1, 3_999_999));
            if a.iter().any(|r| r.contains(p)) {
                inside += 1;
                for h in &hulls {
                    assert!(
                        !h.clearance_violated(&Hull::disk(p, 0), clr),
                        "{p:?} too close to {h:?}"
                    );
                }
            }
        }
        assert!(inside > 100, "test must exercise the result");
    }
}
