// SPDX-License-Identifier: AGPL-3.0-only
//! Curves in place of 45° and 90° bends (opt-in).
//!
//! A bend between two routed segments becomes an arc that touches both. Its radius is the
//! largest the segments leave room for, up to a limit: it stops before copper of its own net
//! that joins them (pads, vias, branches), and two bends share the segment between them. The
//! bends of a pair's halves that lie side by side get one centre, so the gap stays the same.
//! Whether other copper leaves room is for the caller to ask the oracle ([`Bend::shrink`]).

use ferroute_board::{ArcTrack, Board, LayerSet, NetId, Origin, Track};
use ferroute_geom::{Coord, Hull, Point};
use std::collections::BTreeMap;

/// Each try after a clash keeps this share of the radius.
const SHRINK: f64 = 0.6;
/// How much smaller the outer radius of a pair is than the concentric one, per square root of
/// the inner radius (nm). The inner curve then begins first and the gap opens by some µm in
/// the bend, which makes up for the oracle's covers: they are up to 0.5 µm larger than an arc.
const OPEN: f64 = 65.0;
/// The middle of an arc lies this share of the radius farther in: rounding then never puts it
/// outside the lines it touches.
const FLATTER: f64 = 5e-6;

/// A bend that can become a curve.
#[derive(Clone, Debug, PartialEq)]
pub struct Bend {
    /// The two segments (indices into the board's tracks).
    pub tracks: [usize; 2],
    pub at: Point,
    /// Unit steps from `at` along the two segments.
    dirs: [Point; 2],
    /// Radius of the arc (nm); 0 leaves the bend as it is.
    pub radius: f64,
    /// The bend of the pair's other half beside this one, and how far this one lies outside it.
    partner: Option<(usize, f64)>,
    least: f64,
}

/// How much larger the radius of a curve is that lies `outside` (nm, < 0: inside) its partner.
fn difference(outside: f64, radius: f64) -> f64 {
    outside - (OPEN * radius.max(0.0).sqrt()).min(outside.abs()) * outside.signum()
}

fn unit(d: Point) -> (f64, f64) {
    let len = ferroute_geom::detmath::hypot(d.x as f64, d.y as f64);
    (d.x as f64 / len, d.y as f64 / len)
}

impl Bend {
    /// `(tan, cos)` of half the angle the trace turns by.
    fn half_turn(&self) -> (f64, f64) {
        let ((ax, ay), (bx, by)) = (unit(self.dirs[0]), unit(self.dirs[1]));
        // The segments enclose 180° less the turn.
        let cos = -(ax * bx + ay * by);
        (((1.0 - cos) / (1.0 + cos)).sqrt(), f64::midpoint(1.0, cos).sqrt())
    }

    /// Unit vector to the inside of the bend.
    fn inwards(&self) -> (f64, f64) {
        let ((ax, ay), (bx, by)) = (unit(self.dirs[0]), unit(self.dirs[1]));
        let (x, y) = (ax + bx, ay + by);
        let len = ferroute_geom::detmath::hypot(x, y);
        (x / len, y / len)
    }

    /// Where the arc touches the two segments, and its middle.
    #[allow(clippy::cast_possible_truncation)]
    fn arc(&self) -> [Point; 3] {
        let (tan, cos) = self.half_turn();
        let touch = |d: Point| {
            let steps = self.radius * tan / ferroute_geom::detmath::hypot(d.x as f64, d.y as f64);
            self.at + d * (steps.round() as Coord)
        };
        let (x, y) = self.inwards();
        let depth = self.radius * (1.0 / cos - 1.0 + FLATTER);
        let mid = self.at + Point::new((x * depth).round() as Coord, (y * depth).round() as Coord);
        [touch(self.dirs[0]), mid, touch(self.dirs[1])]
    }

    /// Makes bend `k` tighter, with the one beside it in a pair; past the least radius both stay
    /// as they were routed.
    pub fn shrink(bends: &mut [Self], k: usize) {
        let radius = bends[k].radius * SHRINK;
        Self::set(bends, k, radius);
    }

    /// Leaves bend `k` as it was routed.
    pub fn keep(bends: &mut [Self], k: usize) {
        Self::set(bends, k, 0.0);
    }

    fn set(bends: &mut [Self], k: usize, radius: f64) {
        let other = bends[k].partner;
        let (mine, its) = (radius, other.map(|(j, out)| (j, radius - difference(out, radius))));
        let fits = mine >= bends[k].least && its.is_none_or(|(j, r)| r >= bends[j].least);
        bends[k].radius = if fits { mine } else { 0.0 };
        if let Some((j, r)) = its {
            bends[j].radius = if fits { r } else { 0.0 };
        }
    }
}

/// How far a segment of half-width `r` can run from `from` along `d` (at most `steps` unit
/// steps) before it touches one of `hulls`.
fn room(from: Point, d: Point, steps: Coord, r: Coord, hulls: &[&Hull]) -> Coord {
    let free = |k: Coord| {
        let run = Hull::capsule(from, from + d * k, r);
        !hulls.iter().any(|h| run.clearance_violated(h, 0))
    };
    if free(steps) {
        return steps;
    }
    let (mut lo, mut hi) = (0, steps);
    while hi - lo > 1 {
        let mid = lo + (hi - lo) / 2;
        if free(mid) { lo = mid } else { hi = mid }
    }
    lo
}

/// The bends of the routed, unlocked copper of `board` that can be curved, each with the
/// largest radius up to `max_radius` that its own net leaves room for.
#[must_use]
#[allow(clippy::cast_precision_loss)]
pub fn bends(board: &Board, max_radius: Coord) -> Vec<Bend> {
    let mut nets: BTreeMap<NetId, Vec<usize>> = BTreeMap::new();
    for (i, t) in board.tracks.iter().enumerate() {
        nets.entry(t.net).or_default().push(i);
    }
    let mut out: Vec<Bend> = Vec::new();
    for (&net, tracks) in nets.iter().filter(|(n, _)| **n != NetId::NONE) {
        let shapes = own_shapes(board, net, tracks);
        let first = out.len();
        let mut ends: BTreeMap<(u8, Point), Vec<usize>> = BTreeMap::new();
        for &i in tracks {
            let t = &board.tracks[i];
            ends.entry((t.layer.0, t.start)).or_default().push(i);
            ends.entry((t.layer.0, t.end)).or_default().push(i);
        }
        // Per bend: the steps free along each segment.
        let mut free: Vec<[Coord; 2]> = Vec::new();
        let mut bent: BTreeMap<(usize, Point), usize> = BTreeMap::new();
        for ((_, at), pair) in &ends {
            let &[i, j] = &pair[..] else { continue };
            let Some(b) = bend(board, [i, j], *at) else { continue };
            let t = &board.tracks[i];
            let near: Vec<&Hull> = shapes
                .iter()
                .filter(|(k, on, _)| on.contains(t.layer) && *k != Some(i) && *k != Some(j))
                .map(|s| &s.2)
                .collect();
            let runs = [0, 1].map(|s| {
                let far = far_end(&board.tracks[b.tracks[s]], *at);
                let v = far - *at;
                let steps = v.x.abs().max(v.y.abs());
                // The segment beyond the far end touches there, whatever it is.
                let beyond: Vec<&Hull> = near.iter().copied().filter(|h| !joins(h, far)).collect();
                let stop: Vec<&Hull> = near.iter().copied().filter(|h| joins(h, far)).collect();
                let steps = room(*at, b.dirs[s], steps, t.width / 2, &beyond);
                // Pads and vias at the far end keep the trace straight up to their edge.
                let round = |h: &&Hull| h.pts.len() != 2 || h.radius > t.width / 2;
                let stop: Vec<&Hull> = stop.into_iter().filter(round).collect();
                room(*at, b.dirs[s], steps, t.width / 2, &stop)
            });
            for s in [0, 1] {
                bent.insert((b.tracks[s], *at), out.len() - first);
            }
            free.push(runs);
            out.push(b);
        }
        for (k, runs) in free.iter().enumerate() {
            let b = &out[first + k];
            let (tan, _) = b.half_turn();
            let mut most = max_radius as f64;
            for s in [0, 1] {
                let t = &board.tracks[b.tracks[s]];
                let far = far_end(t, b.at);
                let len = t.start.dist(t.end);
                let step = ferroute_geom::detmath::hypot(b.dirs[s].x as f64, b.dirs[s].y as f64);
                let mut run = runs[s] as f64 * step;
                // A straight piece stays: between two bends, and before a branch or an end.
                let straight = t.width as f64;
                run = run.min(if bent.contains_key(&(b.tracks[s], far)) {
                    len / 2.0 - straight / 4.0
                } else {
                    len - straight
                });
                most = most.min((run - 1.0) / tan);
            }
            out[first + k].radius = if most >= out[first + k].least { most } else { 0.0 };
        }
    }
    join_pairs(board, &mut out);
    out
}

fn far_end(t: &Track, at: Point) -> Point {
    if t.start == at { t.end } else { t.start }
}

fn joins(h: &Hull, at: Point) -> bool {
    h.clearance_violated(&Hull::disk(at, 0), 1)
}

/// The copper of `net`: its track, if it is one, its layers and shape.
fn own_shapes(board: &Board, net: NetId, tracks: &[usize]) -> Vec<(Option<usize>, LayerSet, Hull)> {
    let mut out: Vec<_> = tracks
        .iter()
        .map(|&i| (Some(i), LayerSet::single(board.tracks[i].layer), board.tracks[i].hull()))
        .collect();
    let vias = board.vias.iter().filter(|v| v.net == net);
    out.extend(vias.map(|v| (None, v.layers, v.hull())));
    let pads = board.pad_ids().filter(|&p| board.pad(p).net == net);
    out.extend(pads.map(|p| (None, board.pad(p).layers, board.pad_hull(p))));
    for a in board.arcs.iter().filter(|a| a.net == net) {
        let cover = a.geom().cover(a.width, 1_000.0);
        out.extend(cover.into_iter().map(|h| (None, LayerSet::single(a.layer), h)));
    }
    out
}

/// The bend between two segments that meet at `at`, if it can be a curve.
#[allow(clippy::cast_precision_loss)]
fn bend(board: &Board, tracks: [usize; 2], at: Point) -> Option<Bend> {
    let [a, b] = tracks.map(|i| &board.tracks[i]);
    let ours = |t: &Track| t.origin == Origin::Routed && !t.locked && t.start != t.end;
    if !ours(a) || !ours(b) || a.width != b.width {
        return None;
    }
    let dir = |t: &Track| {
        let v = far_end(t, at) - at;
        v.is_octilinear().then(|| Point::new(v.x.signum(), v.y.signum()))
    };
    let dirs = [dir(a)?, dir(b)?];
    // A turn by 45° or 90°, no straight line and no sharper one.
    let straight = dirs[0] == -dirs[1];
    if straight || dirs[0].dot(dirs[1]) > 0 {
        return None;
    }
    Some(Bend { tracks, at, dirs, radius: 0.0, partner: None, least: a.width as f64 })
}

/// Gives the bends that the halves of a pair make side by side a common centre.
#[allow(clippy::cast_precision_loss)]
fn join_pairs(board: &Board, bends: &mut [Bend]) {
    let mut of: BTreeMap<NetId, Vec<usize>> = BTreeMap::new();
    for (k, b) in bends.iter().enumerate() {
        of.entry(board.tracks[b.tracks[0]].net).or_default().push(k);
    }
    for pair in ferroute_board::autopair::all_pairs(board) {
        let (Some(ps), Some(ns)) = (of.get(&pair.p), of.get(&pair.n)) else { continue };
        for &i in ps {
            let near = ns.iter().copied().filter_map(|j| beside(board, bends, [i, j], pair.gap));
            let Some((j, spacing)) = near.min_by(|a, b| a.1.abs().total_cmp(&b.1.abs())) else {
                continue;
            };
            if bends[j].partner.is_some() {
                continue;
            }
            // `spacing` > 0: `i` is the outer one.
            bends[i].partner = Some((j, spacing));
            bends[j].partner = Some((i, -spacing));
            let its = bends[j].radius;
            let radius = bends[i].radius.min(its - difference(-spacing, its));
            Bend::set(bends, i, radius);
        }
    }
}

/// `j` and how far the trace of bend `i` lies outside that of `j`, where both turn side by
/// side at about `gap`.
#[allow(clippy::cast_precision_loss)]
fn beside(board: &Board, bends: &[Bend], [i, j]: [usize; 2], gap: Coord) -> Option<(usize, f64)> {
    let (a, b) = (&bends[i], &bends[j]);
    let (ta, tb) = (&board.tracks[a.tracks[0]], &board.tracks[b.tracks[0]]);
    let same = a.dirs == b.dirs || a.dirs == [b.dirs[1], b.dirs[0]];
    if ta.layer != tb.layer || !same {
        return None;
    }
    let d = b.at - a.at;
    let ((x, y), (_, cos)) = (a.inwards(), a.half_turn());
    let (along, off) = (d.x as f64 * x + d.y as f64 * y, d.x as f64 * y - d.y as f64 * x);
    let spacing = along * cos;
    let most = 1.5 * (gap + ta.width.max(tb.width)) as f64;
    // The offsets of a pair are rounded to the nanometre.
    (off.abs() <= 10.0 && spacing.abs() <= most).then_some((j, spacing))
}

/// `board` with its `bends` curved, and per arc added the bend it stands for. The new arcs
/// follow the board's own.
#[must_use]
pub fn curved(board: &Board, bends: &[Bend]) -> (Board, Vec<usize>) {
    let mut b = board.clone();
    let mut of = Vec::new();
    for (k, bend) in bends.iter().enumerate().filter(|(_, b)| b.radius > 0.0) {
        let [start, mid, end] = bend.arc();
        for (i, to) in bend.tracks.into_iter().zip([start, end]) {
            let t = &mut b.tracks[i];
            if t.start == bend.at { t.start = to } else { t.end = to }
        }
        let t = &board.tracks[bend.tracks[0]];
        b.arcs.push(ArcTrack {
            start,
            mid,
            end,
            width: t.width,
            layer: t.layer,
            net: t.net,
            locked: false,
            origin: Origin::Routed,
        });
        of.push(k);
    }
    b.tracks.retain(|t| t.start != t.end);
    (b, of)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::LayerId;
    use ferroute_board::builder::{BoardBuilder, mm};
    use ferroute_board::pairs::DiffPair;
    use ferroute_drc::{DrcConfig, check};

    fn lay(b: &mut Board, net: NetId, pts: &[(i64, i64)]) {
        for w in pts.windows(2) {
            b.tracks.push(Track {
                start: Point::new(w[0].0, w[0].1),
                end: Point::new(w[1].0, w[1].1),
                width: 200_000,
                layer: LayerId(0),
                net,
                locked: false,
                origin: Origin::Routed,
            });
        }
    }

    fn empty() -> (Board, NetId, NetId) {
        let mut b = BoardBuilder::new(mm(40), mm(40), 1);
        let nets = (b.net("A"), b.net("B"));
        (b.build(), nets.0, nets.1)
    }

    #[test]
    fn bends_become_arcs_that_touch_both_segments() {
        let (mut b, a, _) = empty();
        lay(&mut b, a, &[(mm(5), mm(5)), (mm(15), mm(5)), (mm(20), mm(10)), (mm(20), mm(20))]);
        let found = bends(&b, mm(3));
        assert_eq!(found.len(), 2);
        assert!(found.iter().all(|b| (b.radius - 3e6).abs() < 10.0), "{found:?}");
        let (c, of) = curved(&b, &found);
        assert_eq!((c.tracks.len(), c.arcs.len(), of.len()), (3, 2, 2));
        for arc in &c.arcs {
            let circle = arc.geom().circle().unwrap();
            assert!((circle.r - 3e6).abs() < 200.0, "{circle:?}");
            let sweep = arc.geom().sweep().unwrap().abs();
            assert!((sweep - std::f64::consts::FRAC_PI_4).abs() < 1e-4, "{sweep}");
        }
        assert_eq!(check(&c, &DrcConfig::default()).introduced().count(), 0);
        assert!(c.tracks.iter().all(|t| t.start.dist(t.end) > 50_000.0));
        // Two bends share the segment between them.
        let wide = bends(&b, mm(30));
        assert!(wide.iter().all(|b| b.radius > 8e6 && b.radius < 9e6), "{wide:?}");
    }

    #[test]
    fn a_branch_and_locked_copper_stay_as_they_are() {
        let (mut b, a, _) = empty();
        lay(&mut b, a, &[(mm(5), mm(5)), (mm(15), mm(5)), (mm(25), mm(15))]);
        lay(&mut b, a, &[(mm(14), mm(5)), (mm(14), mm(12))]);
        let found = bends(&b, mm(5));
        // The branch leaves 1 mm less its width.
        assert_eq!(found.len(), 1);
        assert!(found[0].radius > 1.5e6 && found[0].radius < 2.0e6, "{found:?}");
        // A trace that ends in a branch keeps a straight foot on it.
        let (mut e, n, _) = empty();
        lay(&mut e, n, &[(mm(5), mm(5)), (mm(25), mm(5))]);
        lay(&mut e, n, &[(mm(15), mm(5)), (mm(15), mm(7)), (mm(20), mm(12))]);
        let (c, _) = curved(&e, &bends(&e, mm(30)));
        assert_eq!(c.arcs.len(), 1);
        assert!(c.tracks.iter().all(|t| t.start.dist(t.end) > 150_000.0), "{:?}", c.tracks);
        b.tracks[0].locked = true;
        assert!(bends(&b, mm(5)).is_empty());
    }

    #[test]
    fn the_halves_of_a_pair_turn_round_one_centre() {
        let (mut b, p, n) = empty();
        let diag = crate::pairgeom::offset_polyline;
        let centre =
            [Point::new(mm(5), mm(5)), Point::new(mm(15), mm(5)), Point::new(mm(25), mm(15))];
        for (net, left) in [(p, true), (n, false)] {
            let pts = diag(&centre, 200_000, left).unwrap();
            lay(&mut b, net, &pts.iter().map(|q| (q.x, q.y)).collect::<Vec<_>>());
        }
        b.diff_pairs.push(DiffPair {
            p,
            n,
            gap: 200_000,
            width: None,
            max_uncoupled: None,
            skew_max: None,
            route_uncoupled: false,
            zdiff_mohm: None,
        });
        for radius in [1_000_000, 1_700_000, 2_345_678, 3_100_000, mm(4), 9_876_543] {
            let found = bends(&b, radius);
            let (c, _) = curved(&b, &found);
            let [x, y] = [0, 1].map(|k| c.arcs[k].geom().circle().unwrap());
            // One centre but for the gap that opens in the bend.
            let opened = 65.0 * x.r.min(y.r).sqrt();
            assert!(((x.r - y.r).abs() - 400_000.0 + opened).abs() < 9_000.0, "{x:?} {y:?}");
            assert_eq!(check(&c, &DrcConfig::default()).violations, vec![], "{radius}");
        }
        let mut found = bends(&b, mm(4));
        Bend::shrink(&mut found, 0);
        assert!((found[0].radius - found[1].radius).abs() > 250_000.0);
        Bend::keep(&mut found, 1);
        assert_eq!((found[0].radius, found[1].radius), (0.0, 0.0));
    }
}
