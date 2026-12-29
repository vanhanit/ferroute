// SPDX-License-Identifier: AGPL-3.0-only
//! Via pairs: where a coupled pair may change layer. Both vias sit side by side at the pair
//! pitch, perpendicular to the direction of travel, so each half gets exactly one via per
//! layer change (equal via counts, symmetric return path). Pure site enumeration; the
//! pair router builds and verifies the copper around a site.

use crate::legality::{ClassGeom, Obstacles, allows};
use ferroute_board::NetId;
use ferroute_geom::{Coord, Point, Rect};

/// Via geometry of a pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ViaSpec {
    pub diameter: Coord,
    pub drill: Coord,
    /// Centre-to-centre distance of the two vias (even).
    pub pitch: Coord,
}

/// A via pair: `p` and `n` are the via centres; `t` is the (axis) direction of travel the
/// pair is perpendicular to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ViaSite {
    pub p: Point,
    pub n: Point,
    pub t: Point,
}

/// Centre pitch of a via pair: diameter plus the larger of the clearance and the class
/// `diff_pair_via_gap`, rounded up to an even number.
#[must_use]
pub fn pitch(diameter: Coord, clearance: Coord, via_gap: Option<Coord>) -> Coord {
    let raw = diameter + clearance.max(via_gap.unwrap_or(0)).max(1);
    raw + raw % 2
}

/// Via-pair centres closer than this count as the same place (nm).
const SEPARATION: Coord = 1_500_000;
/// Shortest distance from a via pair to the nearer end (room for the break-out fans).
const MIN_END: Coord = 2_400_000;
/// Longest distance along an end's axis at which a via pair is offered (nm).
const MAX_AXIS: Coord = 16_000_000;
/// Search margin of the free lattice around the two ends (nm).
const MARGIN: Coord = 5_000_000;

/// One end of the section the via pair joins: the midpoint of its anchors and the axis
/// directions the pair may leave along.
#[derive(Clone, Copy, Debug)]
pub struct EndAxes<'a> {
    pub mid: Point,
    pub dirs: &'a [Point],
}

/// Legal via-pair sites between the two ends, best first. Places *in line with an end's
/// break-out axis* come first (the coupled run into the via is then straight), nearest the
/// end first but never closer than [`MIN_END`]; free lattice places follow, by least
/// detour. At most `limit` distinct places; every place yields each legal orientation and
/// polarity assignment. `step` is the lattice (absolute multiples) the centres snap to, so
/// the result is a pure function of the inputs.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn sites(
    obs: &Obstacles,
    cg: &ClassGeom,
    nets: [NetId; 2],
    ends: [EndAxes<'_>; 2],
    spec: ViaSpec,
    step: Coord,
    limit: usize,
) -> Vec<ViaSite> {
    let (a, b) = (ends[0].mid, ends[1].mid);
    let Some(area) = Rect::from_points(&[a, b]).map(|r| r.inflate(MARGIN)) else {
        return Vec::new();
    };
    let step = step.max(1);
    let h = spec.pitch / 2;
    let d0 = a.dist(b);
    // (rank, centre): axis places first, then the lattice.
    let mut cands: Vec<((i64, i64, i64, i64), Point)> = Vec::new();
    for e in ends {
        for &d in e.dirs {
            let mut l = MIN_END;
            while l <= MAX_AXIS {
                let c = e.mid + d * l;
                if area.contains(c) {
                    cands.push(((0, l, c.x, c.y), c));
                }
                l += step;
            }
        }
    }
    let (i0, i1) = (area.min.x.div_euclid(step), area.max.x.div_euclid(step) + 1);
    let (j0, j1) = (area.min.y.div_euclid(step), area.max.y.div_euclid(step) + 1);
    for i in i0..=i1 {
        for j in j0..=j1 {
            let c = Point::new(i * step, j * step);
            let (da, db) = (c.dist(a), c.dist(b));
            #[allow(clippy::cast_possible_truncation)]
            let near = da.min(db) as Coord;
            if near < MIN_END {
                continue;
            }
            #[allow(clippy::cast_possible_truncation)]
            let detour = ((da + db - d0) / (4.0 * step as f64)).floor() as i64;
            cands.push(((1, detour, near, c.x * 1_000_000 + c.y), c));
        }
    }
    cands.sort_by_key(|c| c.0);
    let via_ok = |p: Point, net: NetId| allows(obs.classify_via(p, cg), net);
    let mut chosen: Vec<Point> = Vec::new();
    let mut out = Vec::new();
    for (_, c) in cands {
        if chosen.len() >= limit {
            break;
        }
        if chosen.iter().any(|&q| q.dist(c) < SEPARATION as f64) {
            continue;
        }
        let mut variants = Vec::new();
        for t in [Point::new(1, 0), Point::new(0, 1)] {
            let e = Point::new(-t.y, t.x);
            for sign in [1, -1] {
                let (p, n) = (c + e * (h * sign), c - e * (h * sign));
                if via_ok(p, nets[0]) && via_ok(n, nets[1]) {
                    variants.push(ViaSite { p, n, t });
                }
            }
        }
        if !variants.is_empty() {
            chosen.push(c);
            out.extend(variants);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm};

    #[test]
    fn pitch_is_even_and_honours_the_via_gap() {
        assert_eq!(pitch(600_000, 200_000, None), 800_000);
        assert_eq!(pitch(600_000, 200_000, Some(300_000)), 900_000);
        assert_eq!(pitch(600_001, 200_000, None) % 2, 0);
    }

    #[test]
    fn sites_are_perpendicular_pairs_at_the_pitch_sorted_by_detour() {
        let mut b = BoardBuilder::new(mm(40), mm(20), 2);
        let (p, n) = (b.net("P"), b.net("N"));
        let board = b.build();
        let obs = Obstacles::from_board(&board);
        let class = board.rules.class_of(&board, p);
        let cg = ClassGeom {
            on: ferroute_board::LayerSet(u64::MAX),
            narrower: Default::default(),
            track_width: 150_000,
            track_radius: 75_000,
            clearance: class.clearance,
            via_diameter: class.via_diameter,
            via_radius: class.via_diameter / 2,
            via_drill: class.via_drill,
            micro_diameter: class.microvia_diameter,
            micro_drill: class.microvia_drill,
            class: 0,
        };
        let spec = ViaSpec {
            diameter: class.via_diameter,
            drill: class.via_drill,
            pitch: pitch(class.via_diameter, class.clearance, None),
        };
        let (a, c) = (Point::new(mm(8), mm(10)), Point::new(mm(30), mm(10)));
        let (dirs_a, dirs_c) = ([Point::new(1, 0)], [Point::new(-1, 0)]);
        let ends = [EndAxes { mid: a, dirs: &dirs_a }, EndAxes { mid: c, dirs: &dirs_c }];
        let s = sites(&obs, &cg, [p, n], ends, spec, 250_000, 4);
        assert!(!s.is_empty());
        for v in &s {
            let d = v.n - v.p;
            assert_eq!(d.dot(d), i128::from(spec.pitch) * i128::from(spec.pitch));
            assert_eq!(d.dot(v.t), 0, "vias side by side across the travel axis");
            assert!(v.p.y > mm(2) && v.p.y < mm(18));
        }
        // Both polarity assignments are offered at the best place.
        assert!(s.iter().any(|v| v.p.y < v.n.y || v.p.x < v.n.x));
        assert!(s.iter().any(|v| v.p.y > v.n.y || v.p.x > v.n.x));
        // The best place is in line with an end's axis, at least MIN_END away from it.
        let mid = Point::new((s[0].p.x + s[0].n.x) / 2, (s[0].p.y + s[0].n.y) / 2);
        assert_eq!(mid.y, mm(10));
        assert!(mid.x >= a.x + MIN_END && mid.x <= c.x - MIN_END || mid.x >= c.x - MAX_AXIS);
        assert_eq!(sites(&obs, &cg, [p, n], ends, spec, 250_000, 4), s, "deterministic");
    }
}
