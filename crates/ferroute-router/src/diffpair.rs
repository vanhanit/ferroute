// SPDX-License-Identifier: AGPL-3.0-only
//! Differential-pair routing: each pair is routed *before* the single nets as one coupled
//! unit.
//!
//! 1. A **centre-line** is searched on a private octilinear lattice anchored at the pair's
//!    start (A*, ≤ 45° turns, fat-track legality: the capsule that covers both traces plus
//!    the mitre overshoot, checked exactly against every fixed obstacle).
//! 2. The centre-line is split into two **exact integer offsets** ([`pairgeom`]) joined to
//!    their pads by symmetric **fans** (straight lead along the pad axis, then a 45° jog).
//! 3. Every candidate is verified by the exact DRC oracle (and the routing-quality
//!    predicates) before it is accepted; the cheapest passing candidate wins.
//!
//! Real pairs have more than two pads per net: P/N pads that sit side by side across a shared
//! axis form *matching pad pairs* ([`crate::pairsec`]); the coupled **sections** run between
//! them (chain order from a minimum spanning tree), every other pad is left to the ordinary
//! router as a short single-ended stub. A section that cannot stay on one layer changes layer
//! through a symmetric **via pair** ([`crate::pairvia`]): one via per half, side by side
//! perpendicular to the travel direction, so both halves always have the same via count.
//! The length difference of the halves is brought within the skew limit by a small rounded
//! meander on the shorter half ([`crate::pairskew`]). A pair that cannot be coupled is left to
//! the ordinary router (two independent nets) and reported.

use crate::access::entry_dirs;
use crate::deadline::Deadline;
use crate::legality::{ClassGeom, Obstacles, allows};
use crate::pairgeom::{Fan, MAX_STAGGER, fan, offset_polyline, simplify};
use crate::pairsec::{self, PadNode};
use crate::pairskew;
use crate::pairstub;
use crate::pairvia::{self, ViaSite, ViaSpec};
use ferroute_board::pairs::{DiffPair, pair_width};
use ferroute_board::{
    ArcTrack, Board, LayerId, LayerSet, NetId, Origin, PadId, Track, Via, ViaKind,
};
use ferroute_drc::pairs::pair_metrics;
use ferroute_drc::{DrcConfig, quality};
use ferroute_geom::{Coord, Dir8, Hull, Point, Rect};
use rayon::prelude::*;
use std::cmp::Reverse;
use std::collections::{BinaryHeap, VecDeque};
use std::sync::{Arc, Mutex, PoisonError};

/// Lattice steps of margin around the two ends in which the centre-line may wander: tried
/// in turn, a wider window only when the narrower one finds no route.
const WINDOW_STEPS: [i64; 2] = [10, 48];
/// Extra track a pair takes to save one via (nm): the quality cost's 4 mm at the price fast
/// nets pay for vias ([`crate::crit`]).
const VIA_LENGTH: f64 = 12_000_000.0;
/// Most lattice states a pair search may allocate.
const MAX_STATES: usize = 6_000_000;
/// Most candidates verified by the oracle per pair.
const MAX_VERIFIED: usize = 8;
/// Cost units: a lattice step is `100` (axis) or `141` (diagonal); a 45° bend costs this.
const BEND_COST: u32 = 60;
const TERMINAL: u32 = 1 << 31;

/// A coupled pair accepted by the router.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CoupledPair {
    /// Index into [`pair_list`].
    pub pair: usize,
    /// Copper of both nets (`Origin::Routed`).
    pub tracks: Vec<Track>,
    /// Via pairs (equal count per half) and skew-compensation arcs.
    pub vias: Vec<Via>,
    pub arcs: Vec<ArcTrack>,
    pub report: PairReport,
}

/// Result of the pair stage.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PairStage {
    pub coupled: Vec<CoupledPair>,
    /// `(index into [`pair_list`], reason)` for pairs left to the ordinary router.
    pub uncoupled: Vec<(usize, String)>,
}

impl PairStage {
    /// All coupled copper.
    #[must_use]
    pub fn tracks(&self) -> Vec<Track> {
        self.coupled.iter().flat_map(|c| c.tracks.iter().cloned()).collect()
    }

    /// All coupled vias.
    #[must_use]
    pub fn vias(&self) -> Vec<Via> {
        self.coupled.iter().flat_map(|c| c.vias.iter().cloned()).collect()
    }

    /// All coupled arcs (skew meanders).
    #[must_use]
    pub fn arcs(&self) -> Vec<ArcTrack> {
        self.coupled.iter().flat_map(|c| c.arcs.iter().cloned()).collect()
    }

    /// Sections pair `k` lacks (`usize::MAX`: not coupled at all), or 0 if it has them all but
    /// changes layers.
    fn missing(&self, k: usize) -> Option<usize> {
        if self.uncoupled.iter().any(|u| u.0 == k) {
            return Some(usize::MAX);
        }
        let c = self.coupled.iter().find(|c| c.pair == k)?;
        (c.report.gaps > 0 || !c.vias.is_empty()).then_some(c.report.gaps)
    }

    /// How much is coupled: pairs, sections (fewest missing), vias (fewest), then length.
    fn score(&self) -> (usize, Reverse<usize>, Reverse<usize>, Coord) {
        let sum = |f: fn(&PairReport) -> Coord| self.coupled.iter().map(|c| f(&c.report)).sum();
        let gaps = self.coupled.iter().map(|c| c.report.gaps).sum();
        let vias = self.coupled.iter().map(|c| c.vias.len()).sum();
        (self.coupled.len(), Reverse(gaps), Reverse(vias), sum(|r| r.coupled))
    }

    /// Nets whose copper is owned by the pair stage.
    #[must_use]
    pub fn nets(&self, board: &Board) -> Vec<NetId> {
        let pairs = pair_list(board);
        self.coupled.iter().flat_map(|c| [pairs[c.pair].p, pairs[c.pair].n]).collect()
    }
}

/// Every pair the router couples: explicit pairs, then auto-discovered ones.
#[must_use]
pub fn pair_list(board: &Board) -> Vec<&DiffPair> {
    ferroute_board::autopair::all_pairs(board).collect()
}

/// Exact legality of copper of the pair on one layer against fixed obstacles.
struct Probe<'a> {
    obs: &'a Obstacles,
    /// Via pair of the pair's own nets that the centre-line must keep clear of.
    avoid: &'a [Hull],
    cg: ClassGeom,
    layer: LayerId,
    nets: [NetId; 2],
}

impl Probe<'_> {
    fn ok(&self, a: Point, b: Point) -> bool {
        let h = Hull::capsule(a, b, self.cg.track_radius);
        let st = self.obs.classify_track(&h, self.layer, &self.cg);
        (allows(st, self.nets[0]) || allows(st, self.nets[1]))
            && !self.avoid.iter().any(|v| h.clearance_violated(v, self.cg.clearance))
    }
}

fn vec_of(d: Dir8) -> Point {
    let (x, y) = d.delta();
    Point::new(i64::from(x), i64::from(y))
}

/// Cost of a straight run of `len` nm along an axis (`diag = false`) or a diagonal.
fn run_cost(len: Coord, diag: bool, pitch: Coord) -> u32 {
    let unit = if diag { 141 } else { 100 };
    u32::try_from(len.max(0) * unit / pitch.max(1)).unwrap_or(u32::MAX / 4)
}

/// Octile lower bound of the remaining cost from `q` to `goal`.
fn heuristic(q: Point, goal: Point, pitch: Coord) -> u32 {
    let (dx, dy) = ((goal.x - q.x).abs(), (goal.y - q.y).abs());
    run_cost(dx.min(dy), true, pitch) + run_cost(dx.max(dy) - dx.min(dy), false, pitch)
}

/// What the centre-line search needs about the two ends.
struct Ends {
    /// Start of the coupled section at end A and the outward direction there.
    start: (Point, Dir8),
    /// End of the coupled section at end B and the direction of travel arriving there.
    goal: (Point, Dir8),
    pitch: Coord,
    /// Shortest straight run into `goal`.
    lmin: Coord,
    window: Rect,
}

/// Bridge from lattice node `q` (arrived with heading `u`) to the goal: an optional leg 45°
/// off the goal's direction that absorbs the lateral offset, then a straight run of at least
/// `lmin`.
fn finish(probe: &Probe<'_>, e: &Ends, q: Point, u: Dir8) -> Option<(u32, Vec<Point>)> {
    let (mb, tb) = e.goal;
    let t = vec_of(tb);
    let rel = mb - q;
    // `rel` = `side` steps of `g` (`tb` or one of its neighbours), then `along` steps of `t`.
    let (g, side, along) = if tb.is_diagonal() {
        let (x, y) = (rel.x * t.x, rel.y * t.y);
        let g = if x >= y { Point::new(t.x, 0) } else { Point::new(0, t.y) };
        (g, (x - y).abs(), x.min(y))
    } else {
        let n = Point::new(-t.y, t.x);
        let (w, v) = (Coord::try_from(rel.dot(t)).ok()?, Coord::try_from(rel.dot(n)).ok()?);
        (t + n * v.signum(), v.abs(), w - v.abs())
    };
    let lmin = if tb.is_diagonal() { e.lmin * 7072 / 10_000 + 1 } else { e.lmin };
    let run = run_cost(along, tb.is_diagonal(), e.pitch);
    // The first run out of the fan is straight, so no bend may sit at the start itself.
    if along < lmin || (side == 0 && u.turn(tb) > 1) || (side != 0 && q == e.start.0) {
        return None;
    }
    if side == 0 {
        let bend = if u == tb { 0 } else { BEND_COST };
        return probe.ok(q, mb).then(|| (run + bend, vec![mb]));
    }
    let g = Dir8::from_vector(g)?;
    if u.turn(g) > 1 {
        return None;
    }
    let r = q + vec_of(g) * side;
    if !probe.ok(q, r) || !probe.ok(r, mb) {
        return None;
    }
    let bends = BEND_COST * (u32::from(u != g) + 1);
    Some((run_cost(side, g.is_diagonal(), e.pitch) + run + bends, vec![r, mb]))
}

/// A* centre-line from the start to the goal of `e`; `None` if no legal route exists.
fn centre_line(probe: &Probe<'_>, e: &Ends) -> Option<(u32, Vec<Point>)> {
    let (ma, da) = e.start;
    let p = e.pitch;
    let lo = |v: Coord, o: Coord| (v - o).div_euclid(p) - 1;
    let hi = |v: Coord, o: Coord| (v - o).div_euclid(p) + 2;
    let (i0, i1) = (lo(e.window.min.x, ma.x), hi(e.window.max.x, ma.x));
    let (j0, j1) = (lo(e.window.min.y, ma.y), hi(e.window.max.y, ma.y));
    let (w, h) = (usize::try_from(i1 - i0 + 1).ok()?, usize::try_from(j1 - j0 + 1).ok()?);
    let nodes = w.checked_mul(h)?;
    if nodes.checked_mul(8)? > MAX_STATES {
        return None;
    }
    let pos = |id: usize| {
        let (i, j) =
            (i64::try_from(id % w).unwrap_or(0) + i0, i64::try_from(id / w).unwrap_or(0) + j0);
        ma + Point::new(i * p, j * p)
    };
    let node_of = |i: i64, j: i64| -> Option<usize> {
        ((i0..=i1).contains(&i) && (j0..=j1).contains(&j)).then(|| {
            usize::try_from((j - j0) * i64::try_from(w).unwrap_or(0) + (i - i0)).unwrap_or(0)
        })
    };
    let start_node = node_of(0, 0)?;
    let start = u32::try_from(start_node * 8 + da.index()).ok()?;
    let mut dist = vec![u32::MAX; nodes * 8];
    let mut prev = vec![u32::MAX; nodes * 8];
    let mut edge: Vec<u8> = vec![0; nodes * 8];
    let mut heap: BinaryHeap<Reverse<(u32, u32, u32)>> = BinaryHeap::new();
    dist[start as usize] = 0;
    heap.push(Reverse((heuristic(ma, e.goal.0, p), 0, start)));
    while let Some(Reverse((_, g, s))) = heap.pop() {
        if s & TERMINAL != 0 {
            let s = s & !TERMINAL;
            let (node, dir) = ((s / 8) as usize, Dir8::ALL[(s % 8) as usize]);
            let (_, tail) = finish(probe, e, pos(node), dir)?;
            let mut chain = vec![s];
            while prev[*chain.last()? as usize] != u32::MAX {
                chain.push(prev[*chain.last()? as usize]);
            }
            let mut pts: Vec<Point> = chain.iter().rev().map(|&c| pos((c / 8) as usize)).collect();
            pts.extend(tail);
            return Some((g, simplify(&pts)));
        }
        if g > dist[s as usize] {
            continue;
        }
        let (node, dir) = ((s / 8) as usize, Dir8::ALL[(s % 8) as usize]);
        let q = pos(node);
        if let Some((fc, _)) = finish(probe, e, q, dir) {
            heap.push(Reverse((g + fc, g + fc, s | TERMINAL)));
        }
        let forced = [dir];
        let turns = [Dir8::ALL[(dir.index() + 7) % 8], dir, Dir8::ALL[(dir.index() + 1) % 8]];
        let dirs: &[Dir8] = if s == start { &forced } else { &turns };
        let (qi, qj) =
            (i64::try_from(node % w).unwrap_or(0) + i0, i64::try_from(node / w).unwrap_or(0) + j0);
        for &nd in dirs {
            let (di, dj) = nd.delta();
            let Some(next) = node_of(qi + i64::from(di), qj + i64::from(dj)) else { continue };
            let slot = node * 8 + nd.index();
            if edge[slot] == 0 {
                edge[slot] = if probe.ok(q, pos(next)) { 1 } else { 2 };
            }
            if edge[slot] != 1 {
                continue;
            }
            let step = if nd.is_diagonal() { 141 } else { 100 };
            let cost = g + step + if nd == dir { 0 } else { BEND_COST };
            let ns = next * 8 + nd.index();
            if cost < dist[ns] {
                dist[ns] = cost;
                prev[ns] = s;
                let f = cost + heuristic(pos(next), e.goal.0, p);
                heap.push(Reverse((f, cost, u32::try_from(ns).ok()?)));
            }
        }
    }
    None
}

/// Gridless centre-line ([`crate::topo::vis`]): the cheapest octilinear path over the
/// corners of the foreign obstacles grown by the fat pair track, turns of 45° only, the
/// first run straight out of the start fan and the last run at least `lmin` into the goal.
/// The cost is in the lattice search's units, so candidates of both searches compare.
fn centre_line_gridless(probe: &Probe<'_>, e: &Ends) -> Option<(u32, Vec<Point>)> {
    use crate::topo::vis::{self, Costs, Goal, Query, Seg, Start, Vertex};
    use ferroute_geom::oct::Oct;
    let grow = probe.cg.track_radius + probe.cg.clearance;
    let mut verts: Vec<Vertex> = Vec::new();
    for k in probe.obs.near(e.window) {
        let o = &probe.obs.items[k as usize];
        if !o.layers.contains(probe.layer) || probe.nets.contains(&o.net) {
            continue;
        }
        for c in Oct::of_hull(&o.hull, grow).corners() {
            if e.window.contains(c.at) {
                verts.push(Vertex { at: c.at, arrive: vis::line(c.axis) | vis::line(c.diag) });
            }
        }
    }
    for v in probe.avoid {
        for c in Oct::of_hull(v, grow).corners() {
            verts.push(Vertex { at: c.at, arrive: vis::line(c.axis) | vis::line(c.diag) });
        }
    }
    verts.sort_unstable_by_key(|v| (v.at.x, v.at.y));
    verts.dedup_by_key(|v| v.at);
    let starts = [Start {
        at: e.start.0,
        heading: Some(e.start.1),
        forced: true,
        tag: 0,
        avoid: 0,
        zone: 0,
    }];
    let goals =
        [Goal { at: e.goal.0, arrive: Some(e.goal.1), lmin: e.lmin, tag: 0, avoid: 0, zone: 0 }];
    let ok =
        |a: Point, b: Point, _: Seg| e.window.contains(a) && e.window.contains(b) && probe.ok(a, b);
    let unit = u64::try_from(e.pitch.max(1)).unwrap_or(1);
    let bend = u64::from(BEND_COST) * unit / 100;
    let q = Query {
        verts: &verts,
        starts: &starts,
        goals: &goals,
        attach: &[],
        ok: &ok,
        costs: Costs { bend45: bend, bend90: bend, start_bend: 0, max_turn: 1, short: 0 },
        max_pops: 200_000,
        width: 2 * probe.cg.track_radius,
    };
    let found = vis::search(&q)?;
    let pts = simplify(&found.pts);
    let mut cost = 0u32;
    let mut prev: Option<Dir8> = Some(e.start.1);
    for w in pts.windows(2) {
        let d = w[1] - w[0];
        let dir = Dir8::from_vector(d)?;
        let len = d.x.abs().max(d.y.abs());
        cost = cost.saturating_add(run_cost(len, dir.is_diagonal(), e.pitch));
        if prev.is_some_and(|p| p != dir) {
            cost = cost.saturating_add(BEND_COST);
        }
        prev = Some(dir);
    }
    Some((cost, pts))
}

const AXES: [(i64, i64); 4] = [(1, 0), (0, 1), (-1, 0), (0, -1)];

/// One end of a coupled section: two side-by-side copper anchors (a matching pad pair or a
/// via pair) and the axis directions along which the pair may leave them.
#[derive(Clone, Debug)]
struct End {
    p: Point,
    n: Point,
    /// Outward axis directions along which both anchors are entered side by side.
    dirs: Vec<Point>,
    /// Axis directions along which each anchor alone (P, N) may be left.
    lead_dirs: [Vec<Point>; 2],
    /// Distance from the anchors' centres to their copper edge along each [`AXES`] entry.
    reach: [Coord; 4],
    /// Layers on which both anchors have copper.
    layers: LayerSet,
}

impl End {
    fn of_pads(board: &Board, e: PadNode) -> Self {
        let ext = |pad: PadId, d: Point| {
            let c = board.pad_position(pad);
            let b = board.pad_hull(pad).bbox();
            (b.max.x - c.x) * d.x.max(0)
                + (c.x - b.min.x) * (-d.x).max(0)
                + (b.max.y - c.y) * d.y.max(0)
                + (c.y - b.min.y) * (-d.y).max(0)
        };
        let (pp, pn) = (board.pad_position(e.p), board.pad_position(e.n));
        // Counted from the leading pad along `d` (a staggered pair fans from there).
        let reach = AXES.map(|(x, y)| {
            let d = Point::new(x, y);
            let (ap, an) = (pp.dot(d), pn.dot(d));
            let far = (ap + i128::from(ext(e.p, d))).max(an + i128::from(ext(e.n, d)));
            Coord::try_from(far - ap.max(an)).unwrap_or(Coord::MAX / 4)
        });
        let (dp, dn) = (entry_dirs(board, e.p), entry_dirs(board, e.n));
        let axes = |own: &[(i64, i64)]| -> Vec<Point> {
            AXES.iter().filter(|a| own.contains(a)).map(|&(x, y)| Point::new(x, y)).collect()
        };
        let lead_dirs = [axes(&dp), axes(&dn)];
        let dirs = AXES
            .iter()
            .filter(|a| dp.contains(a) && dn.contains(a))
            .map(|&(x, y)| Point::new(x, y))
            .filter(|&d| (pp.dot(d) - pn.dot(d)).abs() <= i128::from(MAX_STAGGER))
            .collect();
        Self {
            p: pp,
            n: pn,
            dirs,
            lead_dirs,
            reach,
            layers: LayerSet(board.pad(e.p).layers.0 & board.pad(e.n).layers.0),
        }
    }

    fn of_vias(site: ViaSite, radius: Coord, layers: LayerSet) -> Self {
        let dirs = vec![site.t, -site.t];
        let lead_dirs = [dirs.clone(), dirs.clone()];
        Self { p: site.p, n: site.n, dirs, lead_dirs, reach: [radius; 4], layers }
    }

    fn axes(&self) -> pairvia::EndAxes<'_> {
        pairvia::EndAxes {
            mid: Point::new((self.p.x + self.n.x) / 2, (self.p.y + self.n.y) / 2),
            dirs: &self.dirs,
        }
    }

    /// Shortest lead along `d` that puts the first bend outside both anchors' bend zone.
    fn lead_min(&self, d: Point, w: Coord, clearance: Coord) -> Coord {
        let k = AXES.iter().position(|&a| a == (d.x, d.y)).unwrap_or(0);
        let raw = self.reach[k] + w + clearance + 10_000;
        (raw + 9_999) / 10_000 * 10_000
    }
}

/// What earlier rounds tell about a pair and the ones still to be routed.
#[derive(Clone, Debug, Default)]
struct Hints {
    /// Unconnected pads of the pairs still to be routed.
    pads: Vec<Point>,
    /// The way they would take alone, where that is known (instead of their pads).
    lines: Vec<Track>,
    /// The pair changes layers even with the board to itself: no free trunk is tried in place
    /// of via pairs.
    changes_layers: bool,
}

/// A pair routed with the board to itself.
#[derive(Clone, Default)]
struct Alone {
    tracks: Vec<Track>,
    changes_layers: bool,
}

/// Everything a section search needs that does not depend on the ends.
struct Geom {
    cg: ClassGeom,
    /// Class geometry of the pair's vias (`None`: no via pair may be used).
    via: Option<ViaSpec>,
    pitch: Coord,
    w: Coord,
    spacing: Coord,
    clearance: Coord,
    bbox: Rect,
    /// Uncoupled length (nm) planned for the pair's extra-pad stubs: a section pick keeps the
    /// pair within its uncoupled-length limit including it.
    reserve: Coord,
    /// Free trunks leave the pairs still to be routed room.
    hints: Hints,
    /// Where a trunk leaves too little room for a via beside a pad other nets still have to
    /// connect, with the pad's layer.
    doors: Vec<(Rect, LayerId)>,
    /// Search the centre-line gridless (topological core) instead of on the private lattice.
    gridless: bool,
    /// Once expired, no further search is started.
    stop: Deadline,
}

/// A fully built candidate, not yet verified.
struct Candidate {
    cost: u32,
    layer: LayerId,
    p: Vec<Point>,
    n: Vec<Point>,
}

fn dir8(v: Point) -> Option<Dir8> {
    Dir8::from_vector(v)
}

/// Coupled candidates for one section between `ends` on one `layer`.
fn candidates(
    obs: &Obstacles,
    pair: &DiffPair,
    g: &Geom,
    ends: [&End; 2],
    layer: LayerId,
    vias: &[Via],
) -> Vec<Candidate> {
    let hs = g.spacing / 2;
    let avoid: Vec<Hull> = vias.iter().map(Via::hull).collect();
    let probe = Probe { obs, avoid: &avoid, cg: g.cg, layer, nets: [pair.p, pair.n] };
    let mut out = Vec::new();
    for &d_a in &ends[0].dirs {
        for &d_b in &ends[1].dirs {
            let (la, lb) =
                (ends[0].lead_min(d_a, g.w, g.clearance), ends[1].lead_min(d_b, g.w, g.clearance));
            for extra in [0, 300_000, 800_000, 1_600_000] {
                let fa = fan(ends[0].p, ends[0].n, d_a, la + extra, g.spacing);
                let fb = fan(ends[1].p, ends[1].n, d_b, lb + extra, g.spacing);
                let (Some(fa), Some(fb)) = (fa, fb) else { continue };
                // Polarity side: P must be on the same side of the direction of travel.
                if fa.p_left != !fb.p_left {
                    continue;
                }
                let (Some(sa), Some(tb)) = (dir8(d_a), dir8(-d_b)) else { continue };
                let region = Rect::from_points(&[fa.merge, fb.merge]).unwrap_or(g.bbox);
                // Widen the search window only when the tight one finds nothing.
                let windows = if extra == 0 { &WINDOW_STEPS[..] } else { &WINDOW_STEPS[..1] };
                let found = windows.iter().find_map(|&steps| {
                    let ends_s = Ends {
                        start: (fa.merge, sa),
                        goal: (fb.merge, tb),
                        pitch: g.pitch,
                        lmin: hs.max(g.pitch / 2),
                        window: region.inflate(steps * g.pitch),
                    };
                    if g.gridless {
                        centre_line_gridless(&probe, &ends_s)
                            .or_else(|| centre_line(&probe, &ends_s))
                    } else {
                        centre_line(&probe, &ends_s)
                    }
                });
                let Some((cost, centre)) = found else { continue };
                if let Some(c) = build(&fa, &fb, &centre, hs, cost, layer) {
                    out.push(c);
                }
            }
        }
    }
    out
}

/// Joins the two fans and the two offsets of `centre` into the P and N polylines.
fn build(
    fa: &Fan,
    fb: &Fan,
    centre: &[Point],
    hs: Coord,
    cost: u32,
    layer: LayerId,
) -> Option<Candidate> {
    let off_p = offset_polyline(centre, hs, fa.p_left)?;
    let off_n = offset_polyline(centre, hs, !fa.p_left)?;
    let join = |head: &[Point], off: &[Point], tail: &[Point]| -> Option<Vec<Point>> {
        // The fans end exactly where the offsets begin / end.
        if head.last() != off.first() || tail.last() != off.last() {
            return None;
        }
        let mut v = head.to_vec();
        v.extend_from_slice(&off[1..]);
        v.extend(tail.iter().rev().skip(1));
        Some(simplify(&v))
    };
    Some(Candidate { cost, layer, p: join(&fa.p, &off_p, &fb.p)?, n: join(&fa.n, &off_n, &fb.n)? })
}

fn to_tracks(
    pts: &[Point],
    width: Coord,
    layer: LayerId,
    net: NetId,
) -> impl Iterator<Item = Track> + '_ {
    pts.windows(2).map(move |s| Track {
        start: s[0],
        end: s[1],
        width,
        layer,
        net,
        locked: false,
        origin: Origin::Routed,
    })
}

/// Quality-defect count of `board` (acid traps, slivers, right angles, avoidable pad bends).
pub(crate) fn defects(board: &Board) -> usize {
    quality::acute_angles(board).len()
        + quality::slivers(board).len()
        + quality::right_angles(board).len()
        + quality::near_pad_bends(board).len()
}

/// Copper of a coupled route.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Copper {
    pub tracks: Vec<Track>,
    pub vias: Vec<Via>,
    pub arcs: Vec<ArcTrack>,
}

impl Copper {
    /// Length, with [`VIA_LENGTH`] for each via (nm).
    fn price(&self) -> f64 {
        let tracks: f64 = self.tracks.iter().map(|t| t.start.dist(t.end)).sum();
        tracks + self.vias.len() as f64 * VIA_LENGTH
    }

    fn extend(&mut self, o: Self) {
        self.tracks.extend(o.tracks);
        self.vias.extend(o.vias);
        self.arcs.extend(o.arcs);
    }

    /// `board` with this copper added as it is (`Routed`, so the oracle reports its violations
    /// as introduced).
    pub(crate) fn added_to(&self, board: &Board) -> Board {
        let mut b = board.clone();
        b.tracks.extend(self.tracks.iter().cloned());
        b.vias.extend(self.vias.iter().cloned());
        b.arcs.extend(self.arcs.iter().cloned());
        b
    }

    /// `board` with this copper added as fixed (`Existing`) copper.
    pub(crate) fn on(&self, board: &Board) -> Board {
        let mut b = board.clone();
        b.tracks
            .extend(self.tracks.iter().map(|t| Track { origin: Origin::Existing, ..t.clone() }));
        b.vias.extend(self.vias.iter().map(|v| Via { origin: Origin::Existing, ..v.clone() }));
        b.arcs.extend(self.arcs.iter().map(|a| ArcTrack { origin: Origin::Existing, ..a.clone() }));
        b
    }
}

/// `true` when adding `c` to `work` introduces no DRC violation and no quality defect.
pub(crate) fn admissible(work: &Board, c: &Copper, base: usize) -> bool {
    legal_defects(work, c).is_some_and(|d| d <= base)
}

/// Quality defects of `work` with `c` added, unless that introduces a DRC violation.
fn legal_defects(work: &Board, c: &Copper) -> Option<usize> {
    let after = c.added_to(work);
    let rep = ferroute_drc::check(
        &after,
        &DrcConfig { courtyards: false, connectivity: false, ..DrcConfig::default() },
    );
    rep.introduced().next().is_none().then(|| defects(&after))
}

/// The first verified candidate (cheapest first): one that also meets the pair's
/// uncoupled-length limit if any does, else the first that merely passes. `vias` are
/// part of the verified board but not of the returned copper.
fn pick(
    work: &Board,
    pair: &DiffPair,
    g: &Geom,
    cands: &[Candidate],
    vias: &[Via],
    base: usize,
) -> Option<Copper> {
    let mut fallback = None;
    for c in cands.iter().take(MAX_VERIFIED) {
        let copper = Copper {
            tracks: to_tracks(&c.p, g.w, c.layer, pair.p)
                .chain(to_tracks(&c.n, g.w, c.layer, pair.n))
                .collect(),
            vias: Vec::new(),
            arcs: Vec::new(),
        };
        let probe = Copper { vias: vias.to_vec(), ..copper.clone() };
        if !admissible(work, &probe, base) {
            continue;
        }
        let meets = pair.max_uncoupled.is_none_or(|max| {
            pair_metrics(&probe.on(work), pair).is_some_and(|m| m.uncoupled() + g.reserve <= max)
        });
        if meets {
            return Some(copper);
        }
        fallback.get_or_insert(copper);
    }
    fallback
}

/// Most via-pair places tried per section.
const MAX_VIA_PLACES: usize = 10;

fn via_of(board: &Board, spec: ViaSpec, pos: Point, net: NetId) -> Via {
    Via {
        pos,
        diameter: spec.diameter,
        drill: spec.drill,
        layers: board.all_layers(),
        kind: ViaKind::Through,
        net,
        locked: false,
        origin: Origin::Routed,
        rings: ferroute_board::Rings::Every,
    }
}

/// One coupled section between two ends: on one layer if possible, otherwise through a
/// symmetric via pair (one via per half, same count by construction).
fn route_section(
    work: &Board,
    pair: &DiffPair,
    g: &Geom,
    layers: &[LayerId],
    ends: [&End; 2],
    vias_left: u32,
) -> Option<Copper> {
    let obs = Obstacles::from_board(work);
    let base = defects(work);
    let mut cands = Vec::new();
    for &l in layers.iter().filter(|&&l| ends[0].layers.contains(l) && ends[1].layers.contains(l)) {
        cands.extend(candidates(&obs, pair, g, ends, l, &[]));
    }
    cands.sort_by_key(|c| c.cost);
    if let Some(c) = pick(work, pair, g, &cands, &[], base) {
        return Some(c);
    }
    let spec = g.via.filter(|_| vias_left > 0)?;
    let found = one_via(work, &obs, pair, g, layers, ends, spec, base).or_else(|| {
        if vias_left >= 2 { two_vias(work, &obs, pair, g, layers, ends, spec, base) } else { None }
    })?;
    admissible(work, &found, base).then_some(found)
}

/// One coupled leg between two ends on `layer`, verified with the via pairs `vias` present.
#[allow(clippy::too_many_arguments)]
fn leg(
    work: &Board,
    obs: &Obstacles,
    pair: &DiffPair,
    g: &Geom,
    ends: [&End; 2],
    layer: LayerId,
    vias: &[Via],
    base: usize,
) -> Option<Copper> {
    let mut cands = candidates(obs, pair, g, ends, layer, vias);
    cands.sort_by_key(|c| c.cost);
    pick(work, pair, g, &cands, vias, base)
}

/// A via pair with its end and the two vias.
struct ViaPlace {
    end: End,
    vias: [Via; 2],
}

impl ViaPlace {
    fn new(work: &Board, pair: &DiffPair, spec: ViaSpec, site: ViaSite) -> Self {
        Self {
            end: End::of_vias(site, spec.diameter / 2, work.all_layers()),
            vias: [via_of(work, spec, site.p, pair.p), via_of(work, spec, site.n, pair.n)],
        }
    }
}

/// The layer change as one via pair: leg 1 on a layer of the first end, leg 2 on a different
/// layer of the second end.
#[allow(clippy::too_many_arguments)]
fn one_via(
    work: &Board,
    obs: &Obstacles,
    pair: &DiffPair,
    g: &Geom,
    layers: &[LayerId],
    ends: [&End; 2],
    spec: ViaSpec,
    base: usize,
) -> Option<Copper> {
    let sites = pairvia::sites(
        obs,
        &g.cg,
        [pair.p, pair.n],
        [ends[0].axes(), ends[1].axes()],
        spec,
        VIA_STEP,
        MAX_VIA_PLACES,
    );
    for site in sites {
        let v = ViaPlace::new(work, pair, spec, site);
        for &la in layers.iter().filter(|&&l| ends[0].layers.contains(l)) {
            let Some(first) = leg(work, obs, pair, g, [ends[0], &v.end], la, &v.vias, base) else {
                continue;
            };
            for &lb in layers.iter().filter(|&&l| l != la && ends[1].layers.contains(l)) {
                let Some(second) = leg(work, obs, pair, g, [&v.end, ends[1]], lb, &v.vias, base)
                else {
                    continue;
                };
                let mut out = first;
                out.extend(second);
                out.vias = v.vias.to_vec();
                return Some(out);
            }
        }
    }
    None
}

/// Most feasible via places kept per end of a two-via section.
const MAX_FEASIBLE: usize = 3;

/// A via place next to one end with the verified break-out leg to it.
struct Feasible {
    place: ViaPlace,
    layer: LayerId,
    copper: Copper,
}

/// Both ends only have copper on layers the middle cannot share (typically two SMD parts on
/// the top layer): a via pair next to each end and the long run on another layer between them.
#[allow(clippy::too_many_arguments)]
fn two_vias(
    work: &Board,
    obs: &Obstacles,
    pair: &DiffPair,
    g: &Geom,
    layers: &[LayerId],
    ends: [&End; 2],
    spec: ViaSpec,
    base: usize,
) -> Option<Copper> {
    // Places near one end only (its axes), kept if the break-out leg to them is legal.
    let feasible = |near: usize| -> Vec<Feasible> {
        let far = End { dirs: Vec::new(), ..ends[1 - near].clone() };
        let pair_ends = if near == 0 { [ends[0], &far] } else { [&far, ends[1]] };
        let sites = pairvia::sites(
            obs,
            &g.cg,
            [pair.p, pair.n],
            [pair_ends[0].axes(), pair_ends[1].axes()],
            spec,
            VIA_STEP,
            MAX_VIA_PLACES,
        );
        let (here, there) = (ends[near].axes().mid, ends[1 - near].axes().mid);
        let mut out = Vec::new();
        for site in sites {
            let c = Point::new((site.p.x + site.n.x) / 2, (site.p.y + site.n.y) / 2);
            if c.dist(here) > c.dist(there) {
                continue;
            }
            let place = ViaPlace::new(work, pair, spec, site);
            for &l in layers.iter().filter(|&&l| ends[near].layers.contains(l)) {
                let pe = if near == 0 { [ends[0], &place.end] } else { [&place.end, ends[1]] };
                if let Some(copper) = leg(work, obs, pair, g, pe, l, &place.vias, base) {
                    out.push(Feasible { place, layer: l, copper });
                    break;
                }
            }
            if out.len() >= MAX_FEASIBLE {
                break;
            }
        }
        out
    };
    let (first, last) = (feasible(0), feasible(1));
    for f1 in &first {
        for f2 in &last {
            let both: Vec<Via> = f1.place.vias.iter().chain(&f2.place.vias).cloned().collect();
            for &lm in layers.iter().filter(|&&l| l != f1.layer && l != f2.layer) {
                let ends_m = [&f1.place.end, &f2.place.end];
                let Some(mid) = leg(work, obs, pair, g, ends_m, lm, &both, base) else {
                    continue;
                };
                let mut out = f1.copper.clone();
                out.extend(mid);
                out.extend(f2.copper.clone());
                out.vias = both;
                if admissible(work, &out, base) {
                    return Some(out);
                }
                break;
            }
        }
    }
    None
}

/// Lattice the via-pair centres snap to.
const VIA_STEP: Coord = 250_000;

/// Quality report of one coupled pair.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PairReport {
    /// Coupled sections between matching pad pairs.
    pub sections: usize,
    /// Links between pad pairs without a coupled section, joined by the ordinary router.
    pub gaps: usize,
    /// Pads outside every coupled section (stubs or left to the ordinary router).
    pub extras: usize,
    /// Extra pads joined to the coupled copper by a verified short stub, and their total
    /// length (nm; counted as uncoupled length).
    pub stubs_routed: usize,
    pub stub_nm: Coord,
    /// Extra pads no verified stub reaches: left to the ordinary router.
    pub stubs_left: usize,
    /// Vias of the P and N half (always equal).
    pub vias_p: usize,
    pub vias_n: usize,
    /// Copper run side by side / left uncoupled (nm, longer half).
    pub coupled: Coord,
    pub uncoupled: Coord,
    /// Final length difference of the halves and the limit it is held to (nm).
    pub skew: Coord,
    pub skew_limit: Coord,
    /// Whether a compensation meander was added.
    pub meander: bool,
    /// Trunks with free ends and a lead per pad ([`PairSearch::lead_ins`]) were used.
    pub lead_ins: bool,
}

impl PairReport {
    /// One line for the log / stats.
    #[must_use]
    pub fn describe(&self, name: &str) -> String {
        let total = (self.coupled + self.uncoupled).max(1);
        #[allow(clippy::cast_precision_loss)]
        let pct = 100.0 * self.coupled as f64 / total as f64;
        #[allow(clippy::cast_precision_loss)]
        let mm = |v: Coord| v as f64 / 1e6;
        format!(
            "{name}: {} section(s), coupled {pct:.1} %, uncoupled {:.2} mm, vias {}/{}, skew {:.3} mm (limit {:.3} mm){}{}",
            self.sections,
            mm(self.uncoupled),
            self.vias_p,
            self.vias_n,
            mm(self.skew),
            mm(self.skew_limit),
            if self.meander { ", skew meander" } else { "" },
            if self.extras > 0 {
                format!(
                    ", {} stub pad(s): {} stubbed ({:.2} mm), {} left to the router",
                    self.extras,
                    self.stubs_routed,
                    mm(self.stub_nm),
                    self.stubs_left
                )
            } else {
                String::new()
            },
        )
    }
}

impl PairReport {
    /// This stage report with its measurable figures (coupled and uncoupled length, skew,
    /// vias) taken from `board`, the finished board: stubs the ordinary router added, length
    /// meanders and every later pass included.
    #[must_use]
    pub fn remeasure(&self, board: &Board, pair: &DiffPair) -> Self {
        let m = pair_metrics(board, pair).unwrap_or_default();
        let len = ferroute_drc::rules::net_lengths(board);
        let at = |n: NetId| len.get(n.idx()).copied().unwrap_or(0);
        let vias = |n: NetId| board.vias.iter().filter(|v| v.net == n).count();
        Self {
            coupled: m.coupled,
            uncoupled: m.uncoupled(),
            skew: (at(pair.p) - at(pair.n)).abs(),
            vias_p: vias(pair.p),
            vias_n: vias(pair.n),
            ..self.clone()
        }
    }
}

/// A coupled pair's stage report, kept so that it can be re-measured on the finished board.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PairDetail {
    pub name: String,
    pub pair: DiffPair,
    pub report: PairReport,
}

/// The details of every pair `stage` coupled on `board`.
#[must_use]
pub fn details(board: &Board, stage: &PairStage) -> Vec<PairDetail> {
    let pairs = pair_list(board);
    stage
        .coupled
        .iter()
        .map(|c| PairDetail {
            name: pairs[c.pair].name(board),
            pair: (*pairs[c.pair]).clone(),
            report: c.report.clone(),
        })
        .collect()
}

/// One line per pair of `details`, measured on the finished `board` (a pair whose copper is
/// gone — ripped for its uncoupled-length limit, say — is reported unrouted).
#[must_use]
pub fn final_reports(board: &Board, details: &[PairDetail]) -> Vec<String> {
    details
        .iter()
        .map(|d| {
            let routed = |n: NetId| board.tracks.iter().any(|t| t.net == n && !t.locked);
            if routed(d.pair.p) && routed(d.pair.n) {
                d.report.remeasure(board, &d.pair).describe(&d.name)
            } else {
                format!("{}: coupled at the pair stage, not routed on the final board", d.name)
            }
        })
        .collect()
}

/// How the centre-line of a coupled section is searched.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum CentreSearch {
    /// A* on a private octilinear lattice anchored at the section start.
    #[default]
    Lattice,
    /// The topological core's gridless octilinear visibility search (falls back to the
    /// lattice search when it finds nothing).
    Gridless,
}

/// How the pair stage searches.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct PairSearch {
    pub centre: CentreSearch,
    /// Where no fan fits, use trunks with free ends and a lead per pad.
    pub lead_ins: bool,
}

impl Default for PairSearch {
    fn default() -> Self {
        Self { centre: CentreSearch::Lattice, lead_ins: true }
    }
}

/// What one pair stage was asked.
#[derive(Clone, Debug, PartialEq)]
struct Asked {
    board: Board,
    layers: Vec<LayerId>,
    pitch: Coord,
    only: Option<Vec<NetId>>,
    search: PairSearch,
}

/// Results of finished pair stages. The passes of a run often ask for the same one again, and
/// the stage is a pure function of its input: remembering it changes no result.
#[derive(Clone, Default)]
pub struct Memo(Arc<Mutex<VecDeque<(Asked, PairStage)>>>);

/// Pair stages a [`Memo`] keeps.
const REMEMBERED: usize = 12;

impl std::fmt::Debug for Memo {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Memo")
    }
}

impl Memo {
    /// [`route_pairs_with`], or its earlier result.
    #[must_use]
    pub fn route(
        &self,
        board: &Board,
        layers: &[LayerId],
        pitch: Coord,
        only: Option<&[NetId]>,
        search: PairSearch,
        stop: &Deadline,
    ) -> PairStage {
        let route = || route_pairs_with(board, layers, pitch, only, search, stop);
        if pair_list(board).is_empty() {
            return route();
        }
        let same = |a: &Asked| {
            (a.pitch, a.search) == (pitch, search)
                && a.layers == layers
                && a.only.as_deref() == only
                && a.board == *board
        };
        let known = |m: &VecDeque<(Asked, PairStage)>| {
            m.iter().find(|(a, _)| same(a)).map(|(_, stage)| stage.clone())
        };
        let lock = || self.0.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(stage) = known(&lock()) {
            tracing::debug!("pair stage remembered");
            return stage;
        }
        let stage = route();
        // A stage that ran out of time is not the whole answer.
        if !stop.expired() {
            let only = only.map(<[NetId]>::to_vec);
            let asked =
                Asked { board: board.clone(), layers: layers.to_vec(), pitch, only, search };
            let mut m = lock();
            m.push_back((asked, stage.clone()));
            if m.len() > REMEMBERED {
                m.pop_front();
            }
        }
        stage
    }
}

/// Routes the pairs of `board` that can be coupled. `layers` are the routable layers,
/// `pitch` the router's lattice pitch, `only` restricts to pairs whose two nets are listed.
/// Earlier pairs are fixed copper for later ones.
#[must_use]
pub fn route_pairs(
    board: &Board,
    layers: &[LayerId],
    pitch: Coord,
    only: Option<&[NetId]>,
) -> PairStage {
    route_pairs_with(board, layers, pitch, only, PairSearch::default(), &Deadline::never())
}

/// [`route_pairs`] with a choice of search. Where pairs fail or lack a section, a
/// second round routes them first (an earlier pair may have taken their only lane). Both orders
/// are then tried with earlier pairs paying for the way the later ones would take alone: a lane
/// may hold both if the first keeps to its edge. Pairs that change layers count as squeezed,
/// too. The best round wins ([`PairStage::score`]), the earlier one on a tie. Once `stop` has
/// expired no further pair or round is started: the rest goes to the ordinary router.
#[must_use]
pub fn route_pairs_with(
    board: &Board,
    layers: &[LayerId],
    pitch: Coord,
    only: Option<&[NetId]>,
    search: PairSearch,
    stop: &Deadline,
) -> PairStage {
    let pairs: Vec<DiffPair> = pair_list(board).into_iter().cloned().collect();
    let listed: Vec<usize> = (0..pairs.len()).collect();
    let unknown = vec![Alone::default(); pairs.len()];
    let round = |order: &[usize], alone: &[Alone]| {
        route_in_order(board, &pairs, order, alone, layers, pitch, only, search, stop)
    };
    let mut best = round(&listed, &unknown);
    let mut first = listed.clone();
    first.sort_by_key(|&k| best.missing(k).map_or(2, |gaps| u8::from(gaps != usize::MAX)));
    if best.coupled.is_empty() || first.iter().all(|&k| best.missing(k).is_none()) {
        return best;
    }
    let mut alone = unknown.clone();
    if search.lead_ins {
        let solo = |k: usize| {
            if stop.expired() {
                return Alone::default();
            }
            let solo = round(&[k], &unknown);
            Alone { tracks: solo.tracks(), changes_layers: !solo.vias().is_empty() }
        };
        alone = (0..pairs.len()).into_par_iter().map(solo).collect();
    }
    let blind = alone.iter().map(|a| Alone { tracks: Vec::new(), ..*a }).collect::<Vec<_>>();
    let mut rounds = Vec::new();
    if first != listed {
        rounds.push((&first, &blind));
    }
    if search.lead_ins {
        rounds.extend([(&listed, &alone), (&first, &alone)]);
    }
    let again = rounds.into_par_iter().filter(|_| !stop.expired());
    for again in again.map(|(order, known)| round(order, known)).collect::<Vec<_>>() {
        if again.score() > best.score() {
            best = again;
        }
    }
    tracing::debug!(score = ?best.score(), "pair stage");
    best.coupled.sort_by_key(|c| c.pair);
    best.uncoupled.sort_by_key(|u| u.0);
    best
}

#[allow(clippy::too_many_arguments)]
fn route_in_order(
    board: &Board,
    pairs: &[DiffPair],
    order: &[usize],
    alone: &[Alone],
    layers: &[LayerId],
    pitch: Coord,
    only: Option<&[NetId]>,
    search: PairSearch,
    stop: &Deadline,
) -> PairStage {
    let mut stage = PairStage::default();
    let mut work = board.clone();
    let wanted = |p: &DiffPair| only.is_none_or(|v| v.contains(&p.p) && v.contains(&p.n));
    for &k in order {
        let pair = &pairs[k];
        if !wanted(pair) {
            continue;
        }
        let islands = crate::pad_islands(&work);
        if islands[pair.p.idx()].len() < 2 && islands[pair.n.idx()].len() < 2 {
            continue; // already connected (e.g. by the designer's copper)
        }
        if stop.expired() {
            stage.uncoupled.push((k, "the time limit left no time for it".into()));
            continue;
        }
        let later = order.iter().skip_while(|&&o| o != k).skip(1).filter(|&&o| wanted(&pairs[o]));
        let mut hints = Hints { changes_layers: alone[k].changes_layers, ..Hints::default() };
        for &o in later {
            if alone[o].tracks.is_empty() {
                let nets = [pairs[o].p, pairs[o].n];
                let single = nets.iter().flat_map(|n| &islands[n.idx()]).filter(|i| i.len() == 1);
                hints.pads.extend(single.map(|i| work.pad_position(i[0])));
            } else {
                hints.lines.extend(alone[o].tracks.iter().cloned());
            }
        }
        match route_pair(&work, &islands, pair, layers, pitch, search, hints, stop) {
            Ok((copper, report)) => {
                work = copper.on(&work);
                stage.coupled.push(CoupledPair {
                    pair: k,
                    tracks: copper.tracks,
                    vias: copper.vias,
                    arcs: copper.arcs,
                    report,
                });
            }
            Err(why) => stage.uncoupled.push((k, why)),
        }
    }
    stage
}

/// Most vias each half of a pair may use in total (`max_vias` of either net), if limited.
fn via_budget(board: &Board, pair: &DiffPair) -> u32 {
    [pair.p, pair.n]
        .iter()
        .filter_map(|n| board.nets.get(n.idx()).and_then(|c| c.constraints.max_vias))
        .min()
        .unwrap_or(u32::MAX)
}

/// Room round the pads other nets still have to connect (surface pads on one layer, nothing
/// attached): a pair centred there leaves no space for a via beside the pad. `half` is half
/// the pair's width.
fn doors(
    work: &Board,
    islands: &[Vec<Vec<PadId>>],
    pair: &DiffPair,
    half: Coord,
) -> Vec<(Rect, LayerId)> {
    let open = |&n: &usize| islands[n].len() > 1 && n != pair.p.idx() && n != pair.n.idx();
    let single = |i: &Vec<PadId>| if let [p] = i[..] { Some(p) } else { None };
    (0..islands.len())
        .filter(open)
        .flat_map(|n| islands[n].iter().filter_map(single))
        .filter_map(|p| {
            let pad = work.pad(p);
            // A pad on several layers can be left on another one.
            let layer = (0..work.layer_count()).map(LayerId).filter(|&l| pad.layers.contains(l));
            let [layer] = layer.collect::<Vec<_>>()[..] else { return None };
            let c = work.rules.class_of(work, pad.net);
            let room = half + c.via_diameter + 2 * c.clearance;
            Some((work.pad_hull(p).bbox().inflate(room), layer))
        })
        .collect()
}

#[allow(clippy::too_many_arguments)]
fn route_pair(
    work: &Board,
    islands: &[Vec<Vec<PadId>>],
    pair: &DiffPair,
    layers: &[LayerId],
    pitch: Coord,
    search: PairSearch,
    hints: Hints,
    stop: &Deadline,
) -> Result<(Copper, PairReport), String> {
    let single = |net: NetId| -> Vec<PadId> {
        islands
            .get(net.idx())
            .into_iter()
            .flatten()
            .filter(|i| i.len() == 1)
            .map(|i| i[0])
            .collect()
    };
    let (p_pads, n_pads) = (single(pair.p), single(pair.n));
    let nodes: Vec<PadNode> = pairsec::matching(work, &p_pads, &n_pads)
        .into_iter()
        .filter(|&n| !End::of_pads(work, n).dirs.is_empty())
        .collect();
    if nodes.len() < 2 {
        return Err(
            "fewer than two matching P/N pad pairs side by side across a shared entry axis".into(),
        );
    }
    let w = pair_width(work, pair);
    let (cp, cn) = (work.rules.class_of(work, pair.p), work.rules.class_of(work, pair.n));
    let clearance = cp.clearance.max(cn.clearance).max(1);
    let gap = pair.gap.max(work.clearance_between(pair.p, pair.n)).max(1);
    let spacing = (gap + w + 1) / 2 * 2;
    let on: Vec<LayerId> = layers
        .iter()
        .copied()
        .filter(|&l| {
            crate::crit::track_layer_allowed(work, pair.p, l)
                && crate::crit::track_layer_allowed(work, pair.n, l)
        })
        .collect();
    if on.is_empty() {
        return Err("the pair's nets share no routable copper layer".into());
    }
    let fat_r = spacing / 2 + w / 2 + spacing / 20 + 4;
    let big = if cp.via_diameter >= cn.via_diameter { cp } else { cn };
    let via_gap = |net: NetId| {
        let name = work.rules.class_of(work, net).name.as_str();
        work.policy.class_pairs.iter().find(|c| c.class == name).and_then(|c| c.via_gap)
    };
    let via_ok = via_budget(work, pair) > 0 && work.layer_count() >= 2;
    let mut g = Geom {
        cg: ClassGeom {
            on: ferroute_board::LayerSet(u64::MAX),
            narrower: Default::default(),
            track_width: 2 * fat_r,
            track_radius: fat_r,
            clearance,
            via_diameter: big.via_diameter,
            via_radius: big.via_diameter / 2,
            via_drill: big.via_drill,
            micro_diameter: big.microvia_diameter,
            micro_drill: big.microvia_drill,
            class: work.nets[pair.p.idx()].class,
        },
        via: via_ok.then(|| ViaSpec {
            diameter: big.via_diameter,
            drill: big.via_drill,
            pitch: pairvia::pitch(
                big.via_diameter,
                clearance,
                via_gap(pair.p).max(via_gap(pair.n)),
            ),
        }),
        pitch,
        w,
        spacing,
        clearance,
        bbox: work.outline.bbox().ok_or("no outline")?,
        reserve: 0,
        hints,
        doors: doors(work, islands, pair, spacing / 2 + w / 2),
        gridless: search.centre == CentreSearch::Gridless,
        stop: stop.clone(),
    };
    let ends: Vec<End> = nodes.iter().map(|&n| End::of_pads(work, n)).collect();
    let mut why = "no legal coupled route".to_owned();
    let mut fans = None;
    for order in pairsec::orders(work, &nodes) {
        if stop.expired() {
            "the time limit left no time for it".clone_into(&mut why);
            break;
        }
        match route_chain(work, pair, &g, &on, &order.iter().map(|&i| &ends[i]).collect::<Vec<_>>())
        {
            Ok(copper) => {
                let used = order.len();
                let total: usize = [pair.p, pair.n]
                    .iter()
                    .map(|n| islands[n.idx()].iter().map(Vec::len).sum::<usize>())
                    .sum();
                let extras = total.saturating_sub(2 * used);
                let used_pads: Vec<PadId> =
                    order.iter().flat_map(|&i| [nodes[i].p, nodes[i].n]).collect();
                let mut extra_pads: Vec<PadId> = p_pads
                    .iter()
                    .chain(&n_pads)
                    .copied()
                    .filter(|p| !used_pads.contains(p))
                    .collect();
                extra_pads.sort_by_key(|p| p.idx());
                let chain: Vec<&End> = order.iter().map(|&i| &ends[i]).collect();
                // Stubs are planned first so that skew meanders respect them (and their
                // uncoupled length); a meander replaces trunk runs, so they are re-planned
                // on the final trunk.
                let (copper, planned) =
                    plan_stubs(work, pair, &mut g, &on, &chain, &extra_pads, copper);
                let with_stubs = Copper { tracks: planned.tracks.clone(), ..Copper::default() };
                let (trunk, meander) = equalise(&with_stubs.on(work), pair, &g, copper);
                let stubs = if meander {
                    stubs_on(work, pair, &g, &on, &trunk, &extra_pads)
                } else {
                    planned
                };
                let report = report(work, pair, &trunk, &stubs, order.len() - 1, extras, meander);
                let mut copper = trunk;
                copper.tracks.extend(stubs.tracks);
                fans = Some((copper, report));
                break;
            }
            Err(e) => why = e,
        }
    }
    let keep = fans.as_ref().is_some_and(|f| f.0.vias.is_empty() || g.hints.changes_layers);
    if !search.lead_ins || keep || stop.expired() {
        return fans.ok_or(why);
    }
    // No fan fits at one of the ends, or only one that leads to a layer change: trunks with
    // free ends and a lead per pad.
    let links = pairsec::links(work, &nodes);
    let budget = fans.as_ref().map(|f| f.0.price());
    let Some((copper, made)) = free_tree(work, pair, &g, &on, &ends, &links, budget) else {
        return fans.ok_or(why);
    };
    tracing::debug!(
        pair = pair.p.0,
        fans = ?fans.as_ref().map(|f| (f.0.price(), f.0.vias.len())),
        lead_ins = copper.price(),
        sections = made,
        of = links.len(),
        "pair with free trunks"
    );
    let all = |n: NetId| islands[n.idx()].iter().map(Vec::len).sum::<usize>();
    let extras = (all(pair.p) + all(pair.n)).saturating_sub(2 * nodes.len());
    let none = pairstub::Stubs::default();
    let report = report(work, pair, &copper, &none, made, extras, false);
    if let Some(f) = fans
        && pair.max_uncoupled.is_some_and(|max| report.uncoupled > max.max(f.1.uncoupled))
    {
        return Ok(f);
    }
    Ok((copper, PairReport { gaps: links.len() - made, lead_ins: true, ..report }))
}

/// A section with a free trunk ([`leadin`]) for each link, longest first. Where two ends are
/// too close for a trunk the ordinary router joins them. Also returns the sections made. With a
/// `budget` ([`Copper::price`]) it must make them all for less.
fn free_tree(
    work: &Board,
    pair: &DiffPair,
    g: &Geom,
    layers: &[LayerId],
    ends: &[End],
    links: &[(usize, usize)],
    budget: Option<f64>,
) -> Option<(Copper, usize)> {
    let mut board = work.clone();
    let mut out = Copper::default();
    let mut coupled = 0;
    for &(a, b) in links {
        if let Some(sec) = leadin::section(&board, pair, g, layers, [&ends[a], &ends[b]]) {
            board = sec.on(&board);
            out.extend(sec);
            coupled += 1;
        } else if budget.is_some() {
            return None;
        }
        if budget.is_some_and(|b| out.price() >= b) {
            return None;
        }
    }
    (coupled > 0).then_some((out, coupled))
}

/// Short stubs of `extra_pads` onto `trunk` ([`pairstub`]).
fn stubs_on(
    work: &Board,
    pair: &DiffPair,
    g: &Geom,
    layers: &[LayerId],
    trunk: &Copper,
    extra_pads: &[PadId],
) -> pairstub::Stubs {
    let cg = ClassGeom { track_width: g.w, track_radius: g.w / 2, ..g.cg };
    pairstub::route_stubs(work, pair, &cg, g.w, layers, trunk, extra_pads)
}

/// Plans the stubs of `extra_pads` on `trunk`. When they push the pair over its
/// uncoupled-length limit that the trunk alone meets, the chain is routed once more with the
/// stub length reserved (kept only if that shortens the total uncoupled length).
fn plan_stubs(
    work: &Board,
    pair: &DiffPair,
    g: &mut Geom,
    layers: &[LayerId],
    ends: &[&End],
    extra_pads: &[PadId],
    trunk: Copper,
) -> (Copper, pairstub::Stubs) {
    let stubs = stubs_on(work, pair, g, layers, &trunk, extra_pads);
    let uncoupled = |t: &Copper, s: &pairstub::Stubs| {
        let all = Copper { tracks: s.tracks.clone(), ..Copper::default() };
        pair_metrics(&all.on(&t.on(work)), pair).map(|m| m.uncoupled())
    };
    let (Some(max), Some(total)) = (pair.max_uncoupled, uncoupled(&trunk, &stubs)) else {
        return (trunk, stubs);
    };
    if stubs.routed == 0 || total <= max {
        return (trunk, stubs);
    }
    g.reserve = stubs.len;
    let better = route_chain(work, pair, g, layers, ends).ok().and_then(|t| {
        let s = stubs_on(work, pair, g, layers, &t, extra_pads);
        (s.routed >= stubs.routed && uncoupled(&t, &s).is_some_and(|u| u < total)).then_some((t, s))
    });
    better.unwrap_or((trunk, stubs))
}

/// The coupled sections from one end to the next, each verified against the copper of the
/// sections before it.
fn route_chain(
    work: &Board,
    pair: &DiffPair,
    g: &Geom,
    layers: &[LayerId],
    ends: &[&End],
) -> Result<Copper, String> {
    let mut board = work.clone();
    let mut out = Copper::default();
    let mut vias_left = via_budget(work, pair);
    for w in ends.windows(2) {
        let sec = route_section(&board, pair, g, layers, [w[0], w[1]], vias_left)
            .ok_or_else(|| "no coupled route passes the exact DRC and quality checks".to_owned())?;
        vias_left = vias_left.saturating_sub(u32::try_from(sec.vias.len() / 2).unwrap_or(u32::MAX));
        board = sec.on(&board);
        out.extend(sec);
    }
    Ok(out)
}

/// Brings the length difference of the halves within the pair's skew limit with small rounded
/// meanders on the shorter half ([`pairskew`]); copper is returned unchanged when no verified
/// variant helps. The flag tells whether a meander was added.
fn equalise(work: &Board, pair: &DiffPair, g: &Geom, mut copper: Copper) -> (Copper, bool) {
    let limit = pair.skew();
    let mut added = false;
    for _ in 0..3 {
        let (lp, ln) = pairskew::lengths(&copper.tracks, &copper.arcs, pair);
        if (lp - ln).abs() <= limit as f64 / 2.0 {
            break;
        }
        let base = defects(&copper.on(work)).max(defects(work));
        // A pair that already exceeds its uncoupled-length limit cannot meet it any more. Under
        // the strict rule it is ripped after routing, so no meander is spent on it; a rule that
        // keeps it (`uncoupled = "route"`) gets its skew (a direct timing error) fixed anyway.
        let cap_met_already_lost = pair.max_uncoupled.is_some_and(|max| {
            pair_metrics(&copper.on(work), pair).is_some_and(|m| m.uncoupled() > max)
        });
        if cap_met_already_lost && !pair.route_uncoupled {
            break;
        }
        let found = pairskew::variants(&copper.tracks, &copper.arcs, pair, g.w, g.clearance)
            .into_iter()
            .map(|(tracks, arcs)| Copper { tracks, arcs, vias: copper.vias.clone() })
            .find(|c| {
                let (a, b) = pairskew::lengths(&c.tracks, &c.arcs, pair);
                (a - b).abs() < (lp - ln).abs()
                    && admissible(work, c, base)
                    && (cap_met_already_lost
                        || pair.max_uncoupled.is_none_or(|max| {
                            pair_metrics(&c.on(work), pair).is_some_and(|m| m.uncoupled() <= max)
                        }))
            });
        match found {
            Some(c) => {
                copper = c;
                added = true;
            }
            None => break,
        }
    }
    (copper, added)
}

fn report(
    work: &Board,
    pair: &DiffPair,
    copper: &Copper,
    stubs: &pairstub::Stubs,
    sections: usize,
    extras: usize,
    meander: bool,
) -> PairReport {
    let mut full = copper.clone();
    full.tracks.extend(stubs.tracks.iter().cloned());
    let after = full.on(work);
    let m = pair_metrics(&after, pair).unwrap_or_default();
    let (lp, ln) = pairskew::lengths(&copper.tracks, &copper.arcs, pair);
    let count = |net: NetId| copper.vias.iter().filter(|v| v.net == net).count();
    #[allow(clippy::cast_possible_truncation)]
    PairReport {
        sections,
        gaps: 0,
        lead_ins: false,
        extras,
        stubs_routed: stubs.routed,
        stub_nm: stubs.len,
        stubs_left: stubs.left.len(),
        vias_p: count(pair.p),
        vias_n: count(pair.n),
        coupled: m.coupled,
        uncoupled: m.uncoupled(),
        skew: (lp - ln).abs().round() as Coord,
        skew_limit: pair.skew(),
        meander,
    }
}

mod leadin;
#[cfg(test)]
mod leadin_tests;
#[cfg(test)]
mod section_tests;
#[cfg(test)]
mod tests;
