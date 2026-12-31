// SPDX-License-Identifier: AGPL-3.0-only
//! Occupancy planning: which lattice nodes each kind of routed copper must keep other nets
//! off so that **disjoint reservations imply DRC-clean geometry**.
//!
//! ## Rule (lattice separation)
//! Every net has *base* nodes, where its copper is, and *rings*, the nodes it keeps others off:
//! those of its tracks count for tracks, those of its vias for vias. **No base node of one net
//! may lie in a ring of another.** As [`crate::ring`] shows, two nets then keep a distance `D` if
//! one of these holds for each kind of copper:
//!
//! * both hold rings of radius `D` round their nodes and beside the middles of their diagonal
//!   steps ([`Rings::track`], [`Rings::beside_track`]);
//! * one of them does, and its rings round nodes are [guarded](crate::ring::disc_guarded)
//!   against the middles of the other's diagonal steps.
//!
//! Nets of the same width take the first way, which wastes nothing: they come as close as the
//! lattice and the clearance allow. Beside a fatter class the second way applies, so thin nets
//! need not spread out for its sake. Vias are nodes only, so one ring of either net does; hole
//! to hole counts between all vias, also those of one net ([`Plan::holes`]).
//!
//! The rule may be relaxed for two groups of nets that keep farther from each other than from
//! their own kind ([`Apart`]): their larger rings only have to be free of the other group's
//! base nodes. Those rings are plain squares (Chebyshev balls), with the nodes beside a diagonal
//! step counted as base nodes too: then a step lies in a cell whose corners are all base nodes,
//! and the distance between two cells is at least that between their corners.

use crate::legality::ClassGeom;
use crate::ring::{Offset, beside_count, disc, disc_guarded};
use ferroute_board::{DesignRules, LayerSet};
use ferroute_geom::Coord;

/// The nodes a net class keeps other nets off.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Rings {
    /// Round a node of a track: off limits for tracks, and for vias (only what the via's own
    /// ring does not see to).
    pub track: Vec<Offset>,
    pub track_via: Vec<Offset>,
    /// Round a via, on all its layers: off limits for tracks and for vias.
    pub via_track: Vec<Offset>,
    pub via: Vec<Offset>,
    /// On either side of a diagonal step ([`crate::ring::beside`]).
    pub beside_track: u32,
    pub beside_via: u32,
}

/// Largest coordinate of `offs`.
fn extent(offs: &[Offset]) -> u32 {
    offs.iter().map(|&(i, j)| i.unsigned_abs().max(j.unsigned_abs())).max().unwrap_or(0)
}

/// Geometry and reservations of one net class.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ClassPlan {
    pub geom: ClassGeom,
    pub rings: Rings,
}

impl ClassPlan {
    /// How many lattice steps its tracks and its vias keep others off.
    #[must_use]
    pub fn extents(&self) -> (u32, u32) {
        let r = &self.rings;
        (extent(&r.track), extent(&r.via_track).max(extent(&r.via)))
    }
}

/// Two groups of classes that keep farther from each other than from their own kind
/// (isolation: 1.5 mm between USB and all else). The rings for that distance count only
/// against bases of the other side, so neither group spreads out by itself.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Apart {
    /// Per class: its side (0 or 1), if it is on one.
    pub side: Vec<Option<u8>>,
    /// Per class: ring radius of tracks and of vias against the other side (0: none, the rings
    /// of the other side do).
    pub k: Vec<u32>,
    pub rv: Vec<u32>,
}

impl Apart {
    /// Whether the classes `a` and `b` are on different sides.
    #[must_use]
    pub fn parts(&self, a: usize, b: usize) -> bool {
        matches!((self.side[a], self.side[b]), (Some(x), Some(y)) if x != y)
    }
}

/// Most groups kept apart by rings of their own; the others take the larger clearance.
const MAX_APART: usize = 4;

/// Reservation plan for all classes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Plan {
    pub pitch: Coord,
    pub classes: Vec<ClassPlan>,
    /// Groups that keep apart ([`Apart`]).
    pub apart: Vec<Apart>,
    /// Clearance between any two classes (row by row).
    between: Vec<Coord>,
    /// The nodes round a via where the hole of any other via would be too close.
    pub holes: Vec<Offset>,
    /// Steps along an axis or a diagonal that are always far enough for that.
    pub via_gap: u32,
}

/// Geometry of every class of `rules`.
#[must_use]
pub fn class_geoms(rules: &DesignRules) -> Vec<ClassGeom> {
    rules
        .classes
        .iter()
        .zip(0..)
        .map(|(c, class)| ClassGeom {
            track_width: c.track_width,
            track_radius: c.track_width / 2,
            clearance: c.clearance,
            via_diameter: c.via_diameter,
            via_radius: c.via_diameter / 2,
            via_drill: c.via_drill,
            micro_diameter: c.microvia_diameter,
            micro_drill: c.microvia_drill,
            class,
            on: LayerSet(u64::MAX),
            narrower: std::array::from_fn(|k| c.narrower.get(k).copied().unwrap_or_default()),
        })
        .collect()
}

fn steps_needed(dist: Coord, pitch: Coord) -> u32 {
    // smallest s with s * pitch >= dist
    u32::try_from(((dist + pitch - 1) / pitch).max(0)).unwrap_or(u32::MAX)
}

/// The groups of classes that keep at least half a pitch more from each other than one side
/// needs otherwise. `between` is the clearance of each two of the `n` classes.
fn groups_apart(n: usize, between: &[Coord], pitch: Coord) -> Vec<Apart> {
    let c = |a: usize, b: usize| between[a * n + b];
    let near: Vec<Coord> = (0..n).map(|a| (0..n).map(|b| c(a, b)).min().unwrap_or(0)).collect();
    let mut far: Vec<Vec<usize>> = (0..n)
        .map(|a| {
            let more = |&b: &usize| b != a && c(a, b) - near[a].min(near[b]) >= pitch / 2;
            (0..n).filter(more).collect()
        })
        .collect();
    let mut out = Vec::new();
    while out.len() < MAX_APART {
        let Some(a) = (0..n).max_by_key(|&a| (far[a].len(), std::cmp::Reverse(a))) else { break };
        if far[a].is_empty() {
            break;
        }
        let others = far[a].clone();
        let group: Vec<usize> = (0..n).filter(|&x| far[x] == others).collect();
        let mut side = vec![None; n];
        group.iter().for_each(|&x| side[x] = Some(0));
        others.iter().for_each(|&x| side[x] = Some(1));
        for &x in &group {
            far[x].clear();
        }
        for &x in &others {
            far[x].retain(|y| !group.contains(y));
        }
        out.push(Apart { side, k: vec![0; n], rv: vec![0; n] });
    }
    out
}

impl Plan {
    /// Smallest reservation radii satisfying every pairwise separation requirement.
    #[must_use]
    pub fn new(rules: &DesignRules, pitch: Coord) -> Self {
        Self::with_micro(rules, pitch, false, true)
    }

    /// The clearance between copper of the classes `a` and `b`.
    #[must_use]
    pub fn clearance(&self, a: usize, b: usize) -> Coord {
        self.between[a * self.classes.len() + b]
    }

    /// Whether rings of their own keep the classes `a` and `b` apart.
    #[must_use]
    pub fn apart(&self, a: usize, b: usize) -> bool {
        self.apart.iter().any(|g| g.parts(a, b))
    }

    /// Like [`Plan::new`]; with `micro` the via reservations also cover the microvia size
    /// of every class (microvias are placed under the same rings, so the larger of the two
    /// sizes must be separated). Without `apart` every class takes the largest clearance it
    /// needs towards any other.
    #[must_use]
    pub fn with_micro(rules: &DesignRules, pitch: Coord, micro: bool, apart: bool) -> Self {
        let geoms = class_geoms(rules);
        let reach: Vec<ClassGeom> = geoms
            .iter()
            .map(|g| {
                if micro {
                    let d = g.via_diameter.max(g.micro_diameter);
                    ClassGeom {
                        via_diameter: d,
                        via_radius: d / 2,
                        via_drill: g.via_drill.max(g.micro_drill),
                        ..*g
                    }
                } else {
                    *g
                }
            })
            .collect();
        let n = geoms.len();
        let between: Vec<Coord> = geoms
            .iter()
            .flat_map(|a| geoms.iter().map(|b| rules.class_clearance(a.class, b.class)))
            .collect();
        let clear = |a: usize, b: usize| between[a * n + b];
        let mut groups = if apart { groups_apart(n, &between, pitch) } else { Vec::new() };
        // Centre distances: track to track, via to track, via to via.
        let tt = |a: usize, b: usize| geoms[a].track_radius + geoms[b].track_radius + clear(a, b);
        let vt = |a: usize, b: usize| {
            // The trace that ends at the via may be wider than it.
            let (v, r) = (&reach[a], geoms[b].track_radius);
            (v.via_radius.max(geoms[a].track_radius) + r + clear(a, b))
                .max(v.via_drill / 2 + r + rules.hole_clearance)
        };
        let vv = |a: usize, b: usize| {
            let (a_, b_) = (&reach[a], &reach[b]);
            (a_.via_radius + b_.via_radius + clear(a, b))
                .max(a_.via_drill / 2 + b_.via_radius + rules.hole_clearance)
                .max(a_.via_radius + b_.via_drill / 2 + rules.hole_clearance)
        };
        let parted = |a: usize, b: usize| groups.iter().any(|g| g.parts(a, b));
        let with = |a: usize| (0..n).filter(move |&b| !parted(a, b));
        let fat = |c: usize| geoms[c].track_radius + geoms[c].clearance;
        let track = radii(n, &|a, b| if parted(a, b) { 0 } else { tt(a, b) }, &fat);
        let wide = |c: usize| reach[c].via_radius;
        let via = radii(n, &|a, b| if parted(a, b) { 0 } else { vv(a, b) }, &wide);
        // The largest of the needed distances that what is there does not reach.
        let rest = |of: &mut dyn Iterator<Item = (Coord, Coord)>| {
            of.filter(|(have, need)| have < need).map(|(_, need)| need).max().unwrap_or(0)
        };
        // Tracks look after the smallest vias, larger vias after themselves, and vias after the
        // thinnest tracks. What wider tracks need beyond that is up to those.
        let least = |of: &mut dyn Iterator<Item = Coord>| of.min().unwrap_or(0);
        let beside: Vec<Coord> = (0..n).map(|b| least(&mut with(b).map(|a| vt(a, b)))).collect();
        let via_steps: Vec<Coord> =
            (0..n).map(|a| rest(&mut with(a).map(|b| (beside[b], vt(a, b))))).collect();
        let via_track: Vec<Coord> =
            (0..n).map(|a| least(&mut with(a).map(|b| vt(a, b))).max(via_steps[a])).collect();
        let classes = (0..n)
            .map(|c| {
                let steps = rest(&mut with(c).map(|b| (track[b], tt(c, b))));
                let track_via = rest(&mut with(c).map(|a| (via_track[a], vt(a, c))));
                let rings = Rings {
                    track: disc_guarded(pitch, track[c], steps),
                    track_via: disc(pitch, track_via),
                    via_track: disc_guarded(pitch, via_track[c], via_steps[c]),
                    via: disc(pitch, via[c]),
                    // The first one also finds steps that cross.
                    beside_track: beside_count(pitch, track[c]).max(1),
                    beside_via: beside_count(pitch, beside[c]),
                };
                ClassPlan { geom: geoms[c], rings }
            })
            .collect();
        let steps = |d: Coord| steps_needed(d, pitch).saturating_sub(1).max(1);
        for g in &mut groups {
            let of = |s: u8| (0..n).filter(|&c| g.side[c] == Some(s)).collect::<Vec<_>>();
            let (group, others) = (of(0), of(1));
            let pairs = || group.iter().flat_map(|&a| others.iter().map(move |&b| (a, b)));
            // Tracks of the group first, then whatever vias need beyond that.
            for (a, b) in pairs() {
                g.k[a] = g.k[a].max(steps(tt(a, b)));
                g.rv[a] = g.rv[a].max(steps(vt(a, b)));
            }
            for (a, b) in pairs() {
                let need = steps(vt(b, a));
                if g.k[a] < need {
                    g.rv[b] = g.rv[b].max(need);
                }
            }
            for (a, b) in pairs() {
                let need = steps(vv(a, b));
                if g.rv[a].max(g.rv[b]) < need {
                    g.rv[a] = need;
                }
            }
        }
        let max_drill = reach.iter().map(|g| g.via_drill).max().unwrap_or(0);
        let hole_dist = max_drill + rules.effective_hole_to_hole();
        let (holes, via_gap) = (disc(pitch, hole_dist), steps_needed(hole_dist, pitch));
        Self { pitch, classes, apart: groups, between, holes, via_gap }
    }

    /// Largest reservation radius of any element (lattice steps).
    #[must_use]
    pub fn max_radius(&self) -> u32 {
        let own = self.classes.iter().map(|c| {
            let r = &c.rings;
            let round = [&r.track, &r.track_via, &r.via_track, &r.via].map(|o| extent(o));
            round.into_iter().fold(r.beside_track.max(r.beside_via), u32::max)
        });
        let apart = self.apart.iter().flat_map(|g| g.k.iter().chain(&g.rv).copied());
        own.chain(apart).max().unwrap_or(0).max(extent(&self.holes))
    }
}

/// Ring radii of `n` classes such that of any two one reaches as far as they need. The fatter
/// one grows.
fn radii(
    n: usize,
    need: &dyn Fn(usize, usize) -> Coord,
    fat: &dyn Fn(usize) -> Coord,
) -> Vec<Coord> {
    // What a class needs among its own kind comes first: it takes that anyway.
    let mut out: Vec<Coord> = (0..n).map(|c| need(c, c)).collect();
    loop {
        let mut changed = false;
        for a in 0..n {
            for b in a + 1..n {
                if out[a].max(out[b]) < need(a, b) {
                    out[if fat(a) >= fat(b) { a } else { b }] = need(a, b);
                    changed = true;
                }
            }
        }
        if !changed {
            return out;
        }
    }
}

/// Default lattice pitch: default-class track width + clearance (the tightest pitch at
/// which adjacent default-class tracks need no extra reservation).
#[must_use]
pub fn default_pitch(rules: &DesignRules) -> Coord {
    let c = &rules.classes[0];
    (c.track_width / 2 * 2 + c.clearance).max(1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::Grid;
    use crate::ring::beside;
    use ferroute_board::NetClass;
    use ferroute_geom::{Point, Rect, Segment, segment_segment_dist_lt};

    #[test]
    fn kicad_defaults_give_minimal_reservations() {
        let rules = DesignRules::default();
        let p = default_pitch(&rules);
        assert_eq!(p, 450_000);
        let plan = Plan::new(&rules, p);
        let r = &plan.classes[0].rings;
        assert_eq!((&r.track[..], &r.track_via[..]), (&[(0, 0)][..], &[][..]));
        assert_eq!((r.beside_track, r.beside_via), (1, 1));
        // Vias keep 0.625 mm from tracks and 0.8 mm from each other: 2 steps, 1 diagonal.
        assert_eq!(plan.classes[0].extents(), (0, 1));
        assert_eq!((r.via_track.len(), r.via.len()), (5, 9));
        // Drills keep 0.55 mm: a diagonal step (0.636 mm) is enough.
        assert_eq!((plan.holes.len(), plan.via_gap), (5, 2));
    }

    #[test]
    fn an_isolated_group_spreads_only_from_the_others() {
        let mut rules = DesignRules::default();
        rules.classes.push(NetClass { clearance: 1_500_000, ..Default::default() });
        rules.closer.entry(1).or_default().insert(1, 200_000);
        let pitch = default_pitch(&rules);
        let plan = Plan::new(&rules, pitch);
        let usual = Plan::new(&DesignRules::default(), pitch);
        for c in &plan.classes {
            assert_eq!(c.rings, usual.classes[0].rings);
        }
        let [g] = &plan.apart[..] else { panic!("{:?}", plan.apart) };
        assert!(g.parts(0, 1) && !g.parts(0, 0) && !g.parts(1, 1));
        let c = &plan.classes[0].geom;
        let far = |a: u32, b: u32| i64::from(a.max(b) + 1) * pitch;
        assert!(far(g.k[0], g.k[1]) >= 2 * c.track_radius + 1_500_000);
        assert!(far(g.rv[0], g.k[1]) >= c.via_radius + c.track_radius + 1_500_000);
        assert!(far(g.k[0], g.rv[1]) >= c.via_radius + c.track_radius + 1_500_000);
        assert!(far(g.rv[0], g.rv[1]) >= 2 * c.via_radius + 1_500_000);
        // Without rings of their own both sides keep the larger distance from everyone.
        let plain = Plan::with_micro(&rules, pitch, false, false);
        assert!(plain.apart.is_empty());
        assert!(plain.classes[1].extents().0 > usual.classes[0].extents().0);
    }

    /// A piece of lattice copper: a node, a step, or a via.
    #[derive(Clone, Copy, Debug)]
    struct Piece {
        class: usize,
        at: (u32, u32),
        to: (u32, u32),
        via: bool,
    }

    /// Whether copper of one lies in a ring of the other.
    fn clash(plan: &Plan, a: Piece, b: Piece) -> bool {
        let grid = Grid::covering(
            Rect::new(Point::ORIGIN, Point::new(20 * plan.pitch, 20 * plan.pitch)),
            plan.pitch,
            vec![ferroute_board::LayerId(0)],
        );
        let holds = |x: Piece, y: Piece| {
            let r = &plan.classes[x.class].rings;
            let (round, count) = match (x.via, y.via) {
                (false, false) => (&r.track, r.beside_track),
                (false, true) => (&r.track_via, r.beside_via),
                (true, false) => (&r.via_track, 0),
                (true, true) => (&r.via, 0),
            };
            let of = |n: (u32, u32), m: (u32, u32)| {
                let d = [(n.0, m.0), (n.1, m.1)].map(|(a, b)| i64::from(b) - i64::from(a));
                round.iter().any(|&(i, j)| [i64::from(i), i64::from(j)] == d)
            };
            let slant = x.at.0 != x.to.0 && x.at.1 != x.to.1;
            [y.at, y.to].into_iter().any(|m| {
                of(x.at, m)
                    || of(x.to, m)
                    || slant && beside(&grid, x.at, x.to, count).any(|k| k == m)
            })
        };
        holds(a, b) || holds(b, a)
    }

    /// Copper that is in no ring of the other net keeps the clearance; among nets of one class
    /// nothing else is refused.
    #[test]
    fn rings_are_safe_and_waste_nothing() {
        let mut rng = ferroute_geom::rng::Rng::new(7);
        let mut draw = |lo: i64, n: u64| lo + i64::try_from(rng.below(n)).unwrap();
        for round in 0..400 {
            let mut rules = DesignRules::default();
            rules.classes.clear();
            for _ in 0..1 + round % 3 {
                let via_drill = draw(200, 300) * 1000;
                let track_width = draw(50, 300) * 2000;
                rules.classes.push(NetClass {
                    clearance: draw(100, if round % 5 == 0 { 900 } else { 200 }) * 1000,
                    track_width,
                    via_diameter: track_width.max(via_drill + draw(50, 200) * 2000),
                    via_drill,
                    ..Default::default()
                });
            }
            let part = i64::from(1 + round % 4);
            let pitch = default_pitch(&rules) * draw(80, 60) / 100 / part;
            let plan = Plan::with_micro(&rules, pitch, false, false);
            let n = u64::try_from(plan.classes.len()).unwrap();
            for _ in 0..400 {
                let mut piece = |lo: i64, span: u64| {
                    let at = [draw(lo, span), draw(lo, span)];
                    let via = draw(0, 3) == 0;
                    let to = if via { at } else { at.map(|x| x + draw(-1, 3)) };
                    let [at, to] = [at, to].map(|p| p.map(|x| u32::try_from(x).unwrap()));
                    let class = usize::try_from(draw(0, n)).unwrap();
                    Piece { class, at: at.into(), to: to.into(), via }
                };
                let (a, b) = (piece(9, 2), piece(1, 18));
                let line = |x: Piece| {
                    let at =
                        |p: (u32, u32)| Point::new(i64::from(p.0) * pitch, i64::from(p.1) * pitch);
                    Segment::new(at(x.at), at(x.to))
                };
                let (ga, gb) = (&plan.classes[a.class].geom, &plan.classes[b.class].geom);
                let clear = plan.clearance(a.class, b.class);
                let r = |g: &ClassGeom, via: bool| if via { g.via_radius } else { g.track_radius };
                let hole = |g: &ClassGeom, via: bool| if via { g.via_drill / 2 } else { 0 };
                let copper = r(ga, a.via) + r(gb, b.via) + clear;
                let holes = [(a, ga, b, gb), (b, gb, a, ga)]
                    .into_iter()
                    .filter(|x| x.0.via)
                    .map(|(x, g, y, o)| hole(g, x.via) + r(o, y.via) + rules.hole_clearance);
                let need = holes.fold(copper, Coord::max);
                let close = segment_segment_dist_lt(line(a), line(b), need);
                let clash = clash(&plan, a, b);
                assert!(clash || !close, "{a:?} {b:?} pitch {pitch} {rules:?}");
                assert!(close || !clash || n > 1, "{a:?} {b:?} pitch {pitch} {rules:?}");
                if a.via && b.via {
                    let [x, y] = [(a.at.0, b.at.0), (a.at.1, b.at.1)]
                        .map(|(a, b)| i32::try_from(i64::from(b) - i64::from(a)).unwrap());
                    let drills = hole(ga, true) + hole(gb, true) + rules.effective_hole_to_hole();
                    let close = segment_segment_dist_lt(line(a), line(b), drills);
                    assert!(plan.holes.contains(&(x, y)) || !close);
                }
            }
        }
    }
}
