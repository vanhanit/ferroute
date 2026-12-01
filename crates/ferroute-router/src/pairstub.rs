// SPDX-License-Identifier: AGPL-3.0-only
//! Short stubs for the *extra* pads of a coupled differential pair (staggered termination
//! resistors, duplicated connector pins, ESD diodes): pads that match no pad of the partner net
//! and so lie outside every coupled section.
//!
//! [`paths`] enumerates octilinear stubs of one to three legs from the pad centre to the
//! coupled copper of the pad's own net, cheapest first. The first leg leaves the pad along an
//! entry axis, every bend is 45°, and the last leg meets a straight run of the coupled copper
//! at exactly 90° (so the junction is never an acid trap) or ends in the centre of another
//! pad of the net. [`route_stubs`] verifies the candidates with the exact DRC oracle and the
//! quality predicates and keeps the shortest that passes; pads without a passing stub are
//! reported and left to the ordinary router.

use crate::diffpair::{Copper, admissible, defects};
use crate::legality::{ClassGeom, Obstacles, allows};
use ferroute_board::pairs::DiffPair;
use ferroute_board::{Board, LayerId, NetId, Origin, PadId, Track};
use ferroute_drc::pairs::pair_metrics;
use ferroute_geom::{Coord, Dir8, Hull, Point, detmath};

/// Granularity of the leg lengths tried (nm).
pub const STEP: Coord = 100_000;
/// Longest stub considered (nm), whatever the pair's uncoupled-length limit.
pub const MAX_REACH: Coord = 6_000_000;
/// Most candidates verified by the oracle per pad and leg count.
const MAX_VERIFIED: usize = 24;
/// Most steps of the first / middle leg beyond the pad edge.
const STEPS_2: i64 = 20;
const STEPS_3: i64 = 8;

/// An axis or diagonal unit step.
pub type Step = (i64, i64);

/// Another pad of the net a stub may end at.
#[derive(Clone, Debug)]
pub struct PadTarget {
    pub at: Point,
    pub entry: Vec<Step>,
}

/// What a stub from `from` may connect to.
#[derive(Clone, Debug)]
pub struct Query<'a> {
    pub from: Point,
    /// Directions the pad may be left along.
    pub entry: &'a [Step],
    /// Same-net copper runs (segment end points) on the stub's layer.
    pub segments: &'a [(Point, Point)],
    pub pads: &'a [PadTarget],
    /// Longest stub (nm).
    pub reach: Coord,
    /// Shortest final leg (nm per axis step) before a tap: keeps the last bend clear of the
    /// copper it joins.
    pub min_final: Coord,
    /// Most legs (1..=3).
    pub max_legs: usize,
}

fn pt(d: Step) -> Point {
    Point::new(d.0, d.1)
}

/// Whole 45° steps between two directions.
fn turn(a: Step, b: Step) -> Option<u8> {
    Some(Dir8::from_delta(a.0, a.1)?.turn(Dir8::from_delta(b.0, b.1)?))
}

/// Where the ray from `m` along `u` meets the interior of the octilinear segment `a`–`b` at a
/// right angle: `(tap point, steps along u)`. Exact integer arithmetic.
fn tap(m: Point, u: Step, a: Point, b: Point) -> Option<(Point, i64)> {
    let dv = b - a;
    if dv == Point::ORIGIN || !dv.is_octilinear() {
        return None;
    }
    let dd = Point::new(dv.x.signum(), dv.y.signum());
    let uu = pt(u);
    let det = uu.cross(dd);
    if uu.dot(dd) != 0 || det == 0 {
        return None;
    }
    let w = a - m;
    let (kn, sn) = (w.cross(dd), w.cross(uu));
    if kn % det != 0 || sn % det != 0 {
        return None;
    }
    let (k, s) = (i64::try_from(kn / det).ok()?, i64::try_from(sn / det).ok()?);
    let len = dv.x.abs().max(dv.y.abs());
    (k > 0 && s > 0 && s < len).then(|| (a + dd * s, k))
}

/// Straight leg of `steps` steps along `d` from `p`.
fn go(p: Point, d: Step, steps: i64) -> Point {
    p + pt(d) * steps
}

fn length(p: &[Point]) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    p.windows(2).map(|s| detmath::hypot((s[1].x - s[0].x) as f64, (s[1].y - s[0].y) as f64)).sum()
}

const DIRS: [Step; 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];

/// Candidate stubs, shortest first (ties by coordinates); every one is octilinear, has 45°
/// bends only and is at most `q.reach` long. `edge(d)` is the distance from the pad centre to
/// its copper edge along `d` (per axis step).
#[must_use]
pub fn paths(q: &Query<'_>, edge: impl Fn(Step) -> Coord) -> Vec<Vec<Point>> {
    let mut out: Vec<Vec<Point>> = Vec::new();
    let near = |a: Point, b: Point| {
        let r = q.reach;
        q.from.x >= a.x.min(b.x) - r
            && q.from.x <= a.x.max(b.x) + r
            && q.from.y >= a.y.min(b.y) - r
            && q.from.y <= a.y.max(b.y) + r
    };
    let first = |d: Step, j: i64| edge(d) + j * STEP;
    for &(a, b) in q.segments.iter().filter(|&&(a, b)| near(a, b)) {
        let dv = b - a;
        let dd = (dv.x.signum(), dv.y.signum());
        for u in [(-dd.1, dd.0), (dd.1, -dd.0)] {
            if q.entry.contains(&u)
                && let Some((t, k)) = tap(q.from, u, a, b)
                && k > edge(u)
            {
                out.push(vec![q.from, t]);
            }
            if q.max_legs < 2 {
                continue;
            }
            for &d1 in q.entry.iter().filter(|&&d| turn(d, u) == Some(1)) {
                for j in 1..=STEPS_2 {
                    let m = go(q.from, d1, first(d1, j));
                    if let Some((t, k)) = tap(m, u, a, b)
                        && k >= q.min_final
                    {
                        out.push(vec![q.from, m, t]);
                    }
                }
            }
            if q.max_legs < 3 {
                continue;
            }
            for &d1 in q.entry {
                for d2 in DIRS
                    .iter()
                    .copied()
                    .filter(|&d| turn(d1, d) == Some(1) && turn(d, u) == Some(1))
                {
                    for j1 in 1..=STEPS_3 {
                        let m1 = go(q.from, d1, first(d1, j1));
                        for j2 in 1..=STEPS_3 {
                            let m2 = go(m1, d2, j2 * STEP);
                            if let Some((t, k)) = tap(m2, u, a, b)
                                && k >= q.min_final
                            {
                                out.push(vec![q.from, m1, m2, t]);
                            }
                        }
                    }
                }
            }
        }
    }
    for t in q.pads {
        let w = t.at - q.from;
        for &d1 in q.entry {
            if pt(d1).cross(w) == 0 && pt(d1).dot(w) > 0 && t.entry.contains(&(-d1.0, -d1.1)) {
                out.push(vec![q.from, t.at]);
            }
            if q.max_legs < 2 {
                continue;
            }
            for d2 in DIRS.iter().copied().filter(|&d| turn(d1, d) == Some(1)) {
                let det = pt(d1).cross(pt(d2));
                let (kn, jn) = (w.cross(pt(d2)), pt(d1).cross(w));
                if det == 0 || kn % det != 0 || jn % det != 0 || !t.entry.contains(&(-d2.0, -d2.1))
                {
                    continue;
                }
                let (Ok(k), Ok(j)) = (i64::try_from(kn / det), i64::try_from(jn / det)) else {
                    continue;
                };
                if k > edge(d1) && j >= 1 {
                    out.push(vec![q.from, go(q.from, d1, k), t.at]);
                }
            }
        }
    }
    #[allow(clippy::cast_precision_loss)]
    let reach = q.reach as f64;
    let mut keyed: Vec<(f64, Vec<Point>)> =
        out.into_iter().map(|p| (length(&p), p)).filter(|(l, _)| *l <= reach).collect();
    let key = |v: &[Point]| v.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>();
    keyed.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| key(&a.1).cmp(&key(&b.1))));
    keyed.dedup_by(|a, b| a.1 == b.1);
    keyed.into_iter().map(|(_, p)| p).collect()
}

/// Result of the stub stage of one pair.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Stubs {
    pub tracks: Vec<Track>,
    /// Pads joined to the coupled copper.
    pub routed: usize,
    /// Pads no verified stub reaches (left to the ordinary router).
    pub left: Vec<PadId>,
    /// Total stub length (nm, rounded per stub).
    pub len: Coord,
}

/// Distance from the pad centre to its copper edge along `d` (per axis step; the larger
/// bounding-box extent for diagonals, a safe over-estimate).
fn pad_edge(board: &Board, pad: PadId, d: Step) -> Coord {
    let (c, b) = (board.pad_position(pad), board.pad_hull(pad).bbox());
    let ex = if d.0 > 0 {
        b.max.x - c.x
    } else if d.0 < 0 {
        c.x - b.min.x
    } else {
        0
    };
    let ey = if d.1 > 0 {
        b.max.y - c.y
    } else if d.1 < 0 {
        c.y - b.min.y
    } else {
        0
    };
    ex.max(ey)
}

/// Everything a stub search needs besides the pad.
struct Env<'a> {
    pair: &'a DiffPair,
    cg: &'a ClassGeom,
    w: Coord,
    layers: &'a [LayerId],
    reach: Coord,
}

/// Joins every pad of `extras` to the copper of its net in `trunk` (plus the stubs routed
/// before it) with the shortest verified stub of width `w`. `pair` supplies the
/// uncoupled-length limit: a stub that keeps the pair within it is preferred over one that
/// does not. `cg` is the class geometry of a width-`w` track.
#[must_use]
pub fn route_stubs(
    work: &Board,
    pair: &DiffPair,
    cg: &ClassGeom,
    w: Coord,
    layers: &[LayerId],
    trunk: &Copper,
    extras: &[PadId],
) -> Stubs {
    let mut board = trunk.on(work);
    let mut out = Stubs::default();
    let reach = pair.max_uncoupled.map_or(MAX_REACH, |m| m.min(MAX_REACH));
    let env = Env { pair, cg, w, layers, reach };
    for &pad in extras {
        let Some(stub) = best_stub(&board, &env, pad) else {
            out.left.push(pad);
            continue;
        };
        #[allow(clippy::cast_possible_truncation)]
        let len = stub.iter().map(|t| t.start.dist(t.end)).sum::<f64>().round() as Coord;
        board = Copper { tracks: stub.clone(), ..Copper::default() }.on(&board);
        out.len += len;
        out.routed += 1;
        out.tracks.extend(stub);
    }
    out
}

fn tracks_of(p: &[Point], layer: LayerId, net: NetId, w: Coord) -> Vec<Track> {
    p.windows(2)
        .map(|s| Track {
            start: s[0],
            end: s[1],
            width: w,
            layer,
            net,
            locked: false,
            origin: Origin::Routed,
        })
        .collect()
}

fn best_stub(board: &Board, env: &Env<'_>, pad: PadId) -> Option<Vec<Track>> {
    let (cg, w) = (env.cg, env.w);
    let net = board.pad(pad).net;
    let from = board.pad_position(pad);
    let entry = board.pad_entry_dirs(pad);
    // Other pads of the net that the coupled copper already ends at.
    let pads: Vec<PadTarget> = board
        .pad_ids()
        .filter(|&p| p != pad && board.pad(p).net == net)
        .filter(|&p| {
            let c = board.pad_position(p);
            board.tracks.iter().any(|t| t.net == net && (t.start == c || t.end == c))
        })
        .map(|p| PadTarget { at: board.pad_position(p), entry: board.pad_entry_dirs(p) })
        .collect();
    let obs = Obstacles::from_board(board);
    let base = defects(board);
    for max_legs in [2, 3] {
        let mut cands: Vec<(LayerId, Vec<Point>)> = Vec::new();
        for &layer in env.layers.iter().filter(|&&l| board.pad(pad).layers.contains(l)) {
            let segments: Vec<(Point, Point)> = board
                .tracks
                .iter()
                .filter(|t| t.net == net && t.layer == layer)
                .map(|t| (t.start, t.end))
                .collect();
            let q = Query {
                from,
                entry: &entry,
                segments: &segments,
                pads: &pads,
                reach: env.reach,
                min_final: w + cg.clearance,
                max_legs,
            };
            for p in paths(&q, |d| pad_edge(board, pad, d)) {
                let legal = p.windows(2).all(|s| {
                    let h = Hull::capsule(s[0], s[1], cg.track_radius);
                    allows(obs.classify_track(&h, layer, cg), net)
                });
                if legal {
                    cands.push((layer, p));
                }
            }
        }
        cands.sort_by(|a, b| length(&a.1).total_cmp(&length(&b.1)));
        let mut fallback = None;
        for (layer, p) in cands.iter().take(MAX_VERIFIED) {
            let probe = Copper { tracks: tracks_of(p, *layer, net, w), ..Copper::default() };
            if !admissible(board, &probe, base) {
                continue;
            }
            let meets = env.pair.max_uncoupled.is_none_or(|max| {
                pair_metrics(&probe.on(board), env.pair).is_some_and(|m| m.uncoupled() <= max)
            });
            if meets {
                return Some(probe.tracks);
            }
            fallback.get_or_insert(probe.tracks);
        }
        if fallback.is_some() {
            return fallback;
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn q<'a>(entry: &'a [Step], segs: &'a [(Point, Point)], legs: usize) -> Query<'a> {
        Query {
            from: Point::new(0, 0),
            entry,
            segments: segs,
            pads: &[],
            reach: 5_000_000,
            min_final: 300_000,
            max_legs: legs,
        }
    }

    #[test]
    fn tap_is_perpendicular_and_interior_only() {
        let (a, b) = (Point::new(-1_000_000, 2_000_000), Point::new(1_000_000, 2_000_000));
        let o = Point::new(0, 0);
        assert_eq!(tap(o, (0, 1), a, b), Some((Point::new(0, 2_000_000), 2_000_000)));
        assert_eq!(tap(o, (1, 1), a, b), None, "45° would be acute");
        assert_eq!(tap(Point::new(2_000_000, 0), (0, 1), a, b), None, "beyond the end");
    }

    #[test]
    fn straight_drop_is_the_shortest_stub_and_all_paths_are_octilinear() {
        let segs = [(Point::new(-4_000_000, 1_500_000), Point::new(4_000_000, 1_500_000))];
        let entry = [(0, 1), (0, -1), (1, 0), (-1, 0)];
        let all = paths(&q(&entry, &segs, 3), |_| 300_000);
        assert_eq!(all[0], vec![Point::new(0, 0), Point::new(0, 1_500_000)]);
        for p in &all {
            assert!(p.len() <= 4);
            assert!(p.windows(2).all(|s| (s[1] - s[0]).is_octilinear()), "{p:?}");
        }
        assert_eq!(all, paths(&q(&entry, &segs, 3), |_| 300_000), "deterministic");
    }

    #[test]
    fn sideways_pad_axis_reaches_a_horizontal_run_in_three_legs() {
        let segs = [(Point::new(-4_000_000, 1_500_000), Point::new(4_000_000, 1_500_000))];
        let entry = [(1, 0)];
        let all = paths(&q(&entry, &segs, 3), |_| 300_000);
        assert!(!all.is_empty());
        assert!(all.iter().all(|p| p.len() == 4 && p[1].y == 0), "{all:?}");
    }

    #[test]
    fn nothing_beyond_the_reach() {
        let segs = [(Point::new(-4_000_000, 9_000_000), Point::new(4_000_000, 9_000_000))];
        let entry = [(0, 1)];
        assert!(paths(&q(&entry, &segs, 3), |_| 300_000).is_empty());
    }
}
