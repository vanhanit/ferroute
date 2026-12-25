// SPDX-License-Identifier: AGPL-3.0-only
//! Coupled sections with free ends. A fan needs both pads side by side with room for a
//! symmetric break-out straight in front of them; next to termination parts, magnetics or
//! the designer's copper there is often none. Here the trunk may begin at any free place
//! within [`REACH`] of an end, and each pad gets a lead of its own to its half.
//!
//! A flood from every pad with the rules of a lead ([`Flood`]) prices each place and
//! direction; the trunk is then one search over all of them at both ends. The floods do not
//! see the other lead or the trunk, so the leads are routed afterwards and a place whose
//! leads fail is banned and the search repeated.

use super::{
    AXES, BEND_COST, Copper, End, Ends, Geom, MAX_STATES, Probe, TERMINAL, centre_line, defects,
    dir8, heuristic, legal_defects, to_tracks, vec_of,
};
use crate::legality::{ClassGeom, FREE, Obstacles};
use crate::pairgeom::{diag_offset, offset_polyline, simplify};
use ferroute_board::pairs::DiffPair;
use ferroute_board::{Board, LayerId, Track};
use ferroute_geom::{Coord, Dir8, Hull, Point, Rect};
use std::cell::Cell;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Farthest a trunk may begin from the middle of its pads (nm); the second is tried where the
/// first finds no trunk.
const REACH: [Coord; 2] = [4_000_000, 8_000_000];
/// Cost of a lead's length relative to trunk length.
const LEAD_WEIGHT: u64 = 2;
/// Room round both ends in which the trunk may run (nm).
const WINDOW: Coord = 15_000_000;
/// Trunks tried per section and layer.
const ATTEMPTS: usize = 16;
/// Within this distance (nm) of a pad of a waiting pair a trunk step costs [`CROWDING`]
/// times as much, as it does where it walls in another net's pad ([`Geom::doors`]).
const ROOM: Coord = 3_000_000;
const CROWDING: u32 = 4;
/// Finished sections shown to the oracle per section and layer (the slow part).
const VERIFIED: usize = 6;
/// Shortest trunk worth its leads (nm).
const MIN_TRUNK: f64 = 2_000_000.0;
/// Lattice step of the leads (nm).
const LEAD_STEP: Coord = 50_000;
/// Lattice step of the floods (nm).
const FLOOD_STEP: Coord = 100_000;
/// Room of a flood beyond [`REACH`], and of a lead beyond its ends (nm).
const FLOOD_ROOM: Coord = 1_500_000;

/// A place (with direction of travel) a trunk may not end at.
#[derive(Clone, Copy)]
struct Ban {
    at: Point,
    dir: Dir8,
}

/// Axes along which both pads of `end` may be left so that P ends up left (`left`) or right
/// of a trunk leading away from it: a pair keeps its sides however it winds.
fn exits(end: &End, left: bool) -> Vec<Point> {
    let side = |e: Point| (end.p - end.n).dot(Point::new(-e.y, e.x)).signum();
    let want = if left { 1 } else { -1 };
    let both = end.lead_dirs[0].iter().copied().filter(|e| end.lead_dirs[1].contains(e));
    both.filter(|&e| side(e) == want).collect()
}

/// The copper waiting pairs would lay alone on one layer, grown so that a centre outside it
/// leaves them their clearance.
struct Lines {
    hulls: Vec<(Rect, Hull)>,
    probe: Coord,
    clearance: Coord,
}

impl Lines {
    /// For copper of half-width `probe`.
    fn new(g: &Geom, layer: LayerId, probe: Coord) -> Self {
        let on = g.hints.lines.iter().filter(|t| t.layer == layer);
        let hull = |t: &Track| Hull::capsule(t.start, t.end, t.width / 2);
        let hulls = on.map(hull).map(|h| (h.bbox().inflate(probe + g.clearance), h)).collect();
        Self { hulls, probe, clearance: g.clearance }
    }

    fn near(&self, q: Point) -> bool {
        let at = Hull::disk(q, self.probe);
        self.hulls.iter().any(|(b, h)| b.contains(q) && at.clearance_violated(h, self.clearance))
    }
}

/// Place of a node of a flood.
fn place(origin: Point, side: usize, node: usize) -> Point {
    #[allow(clippy::cast_possible_wrap)]
    let p = Point::new((node % side) as Coord, (node / side) as Coord);
    origin + p * FLOOD_STEP
}

/// Cost (100 per [`FLOOD_STEP`]) of the cheapest lead from one pad to every place and
/// direction around it: exact but for the pair's own copper.
struct Flood {
    origin: Point,
    side: usize,
    cost: Vec<u32>,
}

impl Flood {
    /// From the pad of half `k` of `end`, which it leaves along one of `exits`.
    fn new(probe: &Probe<'_>, end: &End, k: usize, exits: &[Point], leader: &Leader<'_>) -> Self {
        let g = leader.g;
        let (w, clearance) = (g.w, g.clearance);
        let pad = if k == 0 { end.p } else { end.n };
        let half = (leader.reach + FLOOD_ROOM + end.p.dist(end.n) as Coord) / FLOOD_STEP;
        let side = usize::try_from(2 * half + 1).unwrap_or(1);
        let origin = pad - Point::new(half, half) * FLOOD_STEP;
        let mut f = Self { origin, side, cost: vec![u32::MAX; side * side * 8] };
        let mut heap: BinaryHeap<Reverse<(u32, usize)>> = BinaryHeap::new();
        for &d in exits {
            let steps = (end.lead_min(d, w, clearance) + FLOOD_STEP - 1) / FLOOD_STEP;
            let exit = pad + d * (steps * FLOOD_STEP);
            if let (Some(node), Some(dir)) = (f.node(exit), dir8(d))
                && probe.ok(pad, exit)
            {
                let s = node * 8 + dir.index();
                f.cost[s] = u32::try_from(steps * 100).unwrap_or(u32::MAX);
                heap.push(Reverse((f.cost[s], s)));
            }
        }
        // Next to the pad a bend is a defect: leads stay out of its square.
        let zone = |q: Point| {
            let v = q - pad;
            AXES.iter().any(|&(x, y)| {
                let d = Point::new(x, y);
                v.x.abs().max(v.y.abs()) < end.lead_min(d, w, clearance)
                    && v.dot(d) >= v.x.abs().max(v.y.abs()).into()
            })
        };
        let lines = Lines::new(g, leader.layer, w / 2);
        let mut seen = vec![0u8; side * side];
        let mut crowded = |node: usize| {
            if seen[node] == 0 {
                seen[node] = 1 + u8::from(lines.near(place(origin, side, node)));
            }
            seen[node] == 2
        };
        let mut open = vec![0u8; side * side * 8];
        while let Some(Reverse((g, s))) = heap.pop() {
            if g > f.cost[s] {
                continue;
            }
            let (node, dir) = (s / 8, s % 8);
            let q = f.at(node);
            for t in [0, 1, 7] {
                let d = Dir8::ALL[(dir + t) % 8];
                let to = q + vec_of(d) * FLOOD_STEP;
                let Some(next) = f.node(to) else { continue };
                let slot = node * 8 + d.index();
                if open[slot] == 0 {
                    open[slot] = if !zone(to) && probe.ok(q, to) { 1 } else { 2 };
                }
                if open[slot] != 1 {
                    continue;
                }
                let step = if d.is_diagonal() { 141 } else { 100 };
                let step = if crowded(next) { step * CROWDING } else { step };
                let c = g + step + if t == 0 { 0 } else { BEND_COST };
                let ns = next * 8 + d.index();
                if c < f.cost[ns] {
                    f.cost[ns] = c;
                    heap.push(Reverse((c, ns)));
                }
            }
        }
        f
    }

    fn at(&self, node: usize) -> Point {
        place(self.origin, self.side, node)
    }

    /// The node nearest to `q`, if the flood covers it.
    fn node(&self, q: Point) -> Option<usize> {
        let index = |v: Coord| {
            usize::try_from((v + FLOOD_STEP / 2).div_euclid(FLOOD_STEP))
                .ok()
                .filter(|&i| i < self.side)
        };
        let v = q - self.origin;
        Some(index(v.y)? * self.side + index(v.x)?)
    }

    /// Cost of the lead that arrives at `q` along `d`, in units of 100 per `step`.
    fn to(&self, q: Point, d: Dir8, step: Coord) -> Option<u64> {
        let c = self.cost[self.node(q)? * 8 + d.index()];
        let scale = |v: Coord| u64::try_from(v).unwrap_or(1);
        (c != u32::MAX).then(|| u64::from(c) * scale(FLOOD_STEP) / scale(step))
    }
}

/// The trunk search on one layer: a lattice of oriented states with memoised legality.
struct Trunks<'a> {
    obs: &'a Obstacles,
    g: &'a Geom,
    layer: LayerId,
    ends: [&'a End; 2],
    reach: Coord,
    /// Per end: the floods of its P and N pad.
    floods: [[Flood; 2]; 2],
    /// P runs left of the trunk's direction of travel.
    left: bool,
    step: Coord,
    origin: Point,
    size: (usize, usize),
    /// Nodes where the trunk would crowd pads still to be routed.
    crowded: Vec<bool>,
    /// Per node and direction: unknown, free, blocked.
    edges: Vec<u8>,
}

impl<'a> Trunks<'a> {
    fn new(leader: &Leader<'a>, ends: [&'a End; 2], left: bool) -> Option<Self> {
        let (obs, g, layer) = (leader.obs, leader.g, leader.layer);
        // Seen from the far end the sides swap.
        let from = [exits(ends[0], left), exits(ends[1], !left)];
        if from.iter().any(Vec::is_empty) {
            return None;
        }
        let floods = [0, 1].map(|e| {
            [0, 1].map(|k| Flood::new(&leader.probe(k, &[]), ends[e], k, &from[e], leader))
        });
        let mids = [ends[0].axes().mid, ends[1].axes().mid];
        let area = Rect::from_points(&mids)?.inflate(WINDOW);
        let lo = Point::new(area.min.x.max(g.bbox.min.x), area.min.y.max(g.bbox.min.y));
        let hi = Point::new(area.max.x.min(g.bbox.max.x), area.max.y.min(g.bbox.max.y));
        // Two bends one step apart must leave the inner half a leg.
        let mut step = (g.spacing / 2).max(100_000);
        loop {
            let w = usize::try_from((hi.x - lo.x) / step + 1).ok()?;
            let h = usize::try_from((hi.y - lo.y) / step + 1).ok()?;
            let states = w.checked_mul(h)?.checked_mul(8)?;
            if states <= MAX_STATES {
                let edges = vec![0; states];
                let lines = Lines::new(g, layer, g.spacing / 2 + g.w / 2);
                let close = |n: usize| {
                    let q = lo + Point::new((n % w) as Coord, (n / w) as Coord) * step;
                    let near = |p: &Point| (p.x - q.x).abs().max((p.y - q.y).abs()) < ROOM;
                    g.hints.pads.iter().any(near)
                        || g.doors.iter().any(|(r, l)| *l == layer && r.contains(q))
                        || lines.near(q)
                };
                let crowded = (0..w * h).map(close).collect();
                return Some(Self {
                    crowded,
                    obs,
                    g,
                    layer,
                    ends,
                    reach: leader.reach,
                    floods,
                    left,
                    step,
                    origin: lo,
                    size: (w, h),
                    edges,
                });
            }
            step *= 2;
        }
    }

    fn at(&self, node: usize) -> Point {
        let (i, j) = (node % self.size.0, node / self.size.0);
        #[allow(clippy::cast_possible_wrap)]
        let p = Point::new(i as Coord, j as Coord);
        self.origin + p * self.step
    }

    fn next(&self, node: usize, d: Dir8) -> Option<usize> {
        let (dx, dy) = d.delta();
        let i = (node % self.size.0).checked_add_signed(dx as isize)?;
        let j = (node / self.size.0).checked_add_signed(dy as isize)?;
        (i < self.size.0 && j < self.size.1).then_some(j * self.size.0 + i)
    }

    /// The pair fits between `node` and its neighbour, clear of its own nets' copper, too.
    fn free(&mut self, node: usize, to: usize, d: Dir8) -> bool {
        let slot = node * 8 + d.index();
        if self.edges[slot] == 0 {
            // The margin is for the rounding of diagonal offsets.
            let straight = self.g.spacing / 2 + self.g.w / 2;
            let r = if d.is_diagonal() { self.g.cg.track_radius } else { straight };
            let h = Hull::capsule(self.at(node), self.at(to), r);
            let free = self.obs.classify_track(&h, self.layer, &self.g.cg) == FREE;
            self.edges[slot] = if free { 1 } else { 2 };
        }
        self.edges[slot] == 1
    }

    fn step_cost(&self, to: usize, d: Dir8) -> u32 {
        let step = if d.is_diagonal() { 141 } else { 100 };
        if self.crowded[to] { step * CROWDING } else { step }
    }

    /// Price of a trunk that begins (`k` = 0) or ends (`k` = 1) at `q` travelling along `d`,
    /// if both leads can get there.
    fn end_cost(&self, k: usize, q: Point, d: Dir8, bans: &[Ban]) -> Option<u32> {
        let mid = self.ends[k].axes().mid;
        let away = if k == 0 { q - mid } else { mid - q };
        let ok = away.x.abs().max(away.y.abs()) <= self.reach
            && !bans.iter().any(|b| b.dir == d && b.at.dist(q) < 1.5 * self.step as f64);
        if !ok {
            return None;
        }
        let hs = self.g.spacing / 2;
        let off = vec_of(d) * if d.is_diagonal() { diag_offset(hs) } else { hs };
        let normal = Point::new(-off.y, off.x);
        let (p, n) = if self.left { (q + normal, q - normal) } else { (q - normal, q + normal) };
        let d = if k == 0 { d } else { d.opposite() };
        let lead = |i: usize, at: Point| self.floods[k][i].to(at, d, self.step);
        u32::try_from((lead(0, p)? + lead(1, n)?) * LEAD_WEIGHT / 2).ok()
    }

    /// Cheapest trunk: its centre-line.
    fn search(&mut self, bans: &[Vec<Ban>; 2]) -> Option<Vec<Point>> {
        let goal = self.ends[1].axes().mid;
        let step = self.step;
        // The trunk may end anywhere within reach of the goal.
        let slack = heuristic(Point::new(self.reach, self.reach), Point::ORIGIN, step);
        let bound = |q: Point| heuristic(q, goal, step).saturating_sub(slack);
        let nodes = self.size.0 * self.size.1;
        let mut dist = vec![u32::MAX; nodes * 8];
        let mut prev = vec![u32::MAX; nodes * 8];
        let mut heap: BinaryHeap<Reverse<(u32, u32, u32, bool)>> = BinaryHeap::new();
        // A trunk begins with one step straight on from its leads.
        for node in 0..nodes {
            let q = self.at(node);
            for d in Dir8::ALL {
                let Some(c) = self.end_cost(0, q, d, &bans[0]) else { continue };
                let Some(to) = self.next(node, d).filter(|&to| self.free(node, to, d)) else {
                    continue;
                };
                let c = c + self.step_cost(to, d);
                let ns = to * 8 + d.index();
                if c < dist[ns] {
                    dist[ns] = c;
                    prev[ns] = TERMINAL | u32::try_from(node).ok()?;
                    let f = c + bound(self.at(to));
                    heap.push(Reverse((f, c, u32::try_from(ns).ok()?, false)));
                }
            }
        }
        while let Some(Reverse((_, g, s, done))) = heap.pop() {
            let (node, dir) = ((s / 8) as usize, Dir8::ALL[(s % 8) as usize]);
            if done {
                let mut pts = vec![self.at(node)];
                let mut from = prev[s as usize];
                while from & TERMINAL == 0 {
                    pts.push(self.at((from / 8) as usize));
                    from = prev[from as usize];
                }
                pts.push(self.at((from & !TERMINAL) as usize));
                pts.reverse();
                return Some(simplify(&pts));
            }
            if g > dist[s as usize] {
                continue;
            }
            if let Some(c) = self.end_cost(1, self.at(node), dir, &bans[1]) {
                heap.push(Reverse((g + c, g + c, s, true)));
            }

            for t in [0, 1, 7] {
                let d = Dir8::ALL[(dir.index() + t) % 8];

                let Some(to) = self.next(node, d) else { continue };
                if !self.free(node, to, d) {
                    continue;
                }
                let cost = g + self.step_cost(to, d) + if t == 0 { 0 } else { BEND_COST };
                let ns = to * 8 + d.index();
                if cost < dist[ns] {
                    dist[ns] = cost;
                    prev[ns] = s;
                    let f = cost + bound(self.at(to));
                    heap.push(Reverse((f, cost, u32::try_from(ns).ok()?, false)));
                }
            }
        }
        None
    }
}

/// The two leads of one end: P and N from pad centre to trunk half.
type Leads = [Vec<Point>; 2];

/// What the leads of a trunk need to know.
struct Leader<'a> {
    obs: &'a Obstacles,
    pair: &'a DiffPair,
    g: &'a Geom,
    layer: LayerId,
    /// Farthest a trunk may begin from its pads.
    reach: Coord,
    /// Leads may bend right next to their pads: a defect, but better than no coupled pair.
    near: bool,
    /// Set when a trunk was found whose leads were not.
    stuck: Cell<bool>,
}

impl<'a> Leader<'a> {
    /// Legality of a lead of half `k` that also keeps clear of `avoid`.
    fn probe<'b>(&self, k: usize, avoid: &'b [Hull]) -> Probe<'b>
    where
        'a: 'b,
    {
        let net = if k == 0 { self.pair.p } else { self.pair.n };
        let w = self.g.w;
        let cg = ClassGeom { track_width: w, track_radius: w / 2, ..self.g.cg };
        Probe { obs: self.obs, avoid, cg, layer: self.layer, nets: [net, net] }
    }

    /// Cheapest lead from the pad centre `pad` of half `k` to `to`, joining it along `dir`.
    fn lead(
        &self,
        k: usize,
        end: &End,
        exits: &[Point],
        to: Point,
        dir: Dir8,
        avoid: &[Hull],
    ) -> Option<Vec<Point>> {
        let pad = if k == 0 { end.p } else { end.n };
        let (w, c) = (self.g.w, self.g.clearance);
        let probe = self.probe(k, avoid);
        let window = Rect::from_points(&[pad, to])?.inflate(FLOOD_ROOM);
        let mut best: Option<(u32, Vec<Point>)> = None;
        for &d in exits {
            let min = if self.near { end.lead_min(d, w / 2, 0) } else { end.lead_min(d, w, c) };
            let first = pad + d * min;
            if !probe.ok(pad, first) {
                continue;
            }
            let ends = Ends {
                start: (first, dir8(d)?),
                goal: (to, dir),
                pitch: LEAD_STEP,
                lmin: w,
                window,
            };
            if let Some((cost, line)) = centre_line(&probe, &ends)
                && best.as_ref().is_none_or(|b| cost < b.0)
            {
                best = Some((cost, [vec![pad], line].concat()));
            }
        }
        best.map(|b| simplify(&b.1))
    }

    /// Both leads of `end` to the trunk halves that start at `to`; whichever half is easier
    /// goes first.
    fn leads(
        &self,
        end: &End,
        exits: &[Point],
        to: [Point; 2],
        dir: Dir8,
        halves: &[Vec<Point>; 2],
    ) -> Option<Leads> {
        let hulls = |pts: &[Point]| -> Vec<Hull> {
            pts.windows(2).map(|s| Hull::capsule(s[0], s[1], self.g.w / 2)).collect()
        };
        let mut best: Option<(f64, Leads)> = None;
        for first in [0, 1] {
            let other = 1 - first;
            let mut avoid = hulls(&halves[other]);
            let Some(a) = self.lead(first, end, exits, to[first], dir, &avoid) else { continue };
            avoid = hulls(&halves[first]);
            avoid.extend(hulls(&a));
            let Some(b) = self.lead(other, end, exits, to[other], dir, &avoid) else { continue };
            let len = length(&a) + length(&b);
            if best.as_ref().is_none_or(|x| len < x.0) {
                best = Some((len, if first == 0 { [a, b] } else { [b, a] }));
            }
        }
        best.map(|b| b.1)
    }
}

fn length(pts: &[Point]) -> f64 {
    pts.windows(2).map(|w| w[0].dist(w[1])).sum()
}

/// One coupled section between two ends with a free trunk, verified by the oracle.
pub(super) fn section(
    work: &Board,
    pair: &DiffPair,
    g: &Geom,
    layers: &[LayerId],
    ends: [&End; 2],
) -> Option<Copper> {
    let obs = Obstacles::from_board(work);
    let shared = |l: LayerId| ends[0].layers.contains(l) && ends[1].layers.contains(l);
    let on: Vec<LayerId> = layers.iter().copied().filter(|&l| shared(l)).collect();
    let mut stuck = [false; REACH.len()];
    for near in [false, true] {
        for (k, &reach) in REACH.iter().enumerate() {
            // Only where leads failed can shorter ones help.
            if near && !stuck[k] {
                continue;
            }
            for &layer in &on {
                if g.stop.expired() {
                    return None;
                }
                let seen = Cell::new(false);
                let leader = Leader { obs: &obs, pair, g, layer, reach, near, stuck: seen };
                if let Some(copper) = on_layer(work, ends, &leader) {
                    return Some(copper);
                }
                stuck[k] |= leader.stuck.get();
            }
        }
    }
    None
}

/// The halves of a trunk joined to their pads, or which ends got no leads.
fn join(
    leader: &Leader<'_>,
    ends: [&End; 2],
    left: bool,
    centre: &[Point],
    [da, db]: [Dir8; 2],
) -> Result<[Vec<Point>; 2], [bool; 2]> {
    let hs = leader.g.spacing / 2;
    let halves = (offset_polyline(centre, hs, left), offset_polyline(centre, hs, !left));
    let (Some(p), Some(n)) = halves else { return Err([true, false]) };
    let halves = [p, n];
    let first = halves.each_ref().map(|h| h[0]);
    let last = halves.each_ref().map(|h| h[h.len() - 1]);
    let heads = leader.leads(ends[0], &exits(ends[0], left), first, da, &halves);
    let tails = leader.leads(ends[1], &exits(ends[1], !left), last, db.opposite(), &halves);
    let failed = [heads.is_none(), tails.is_none()];
    let (Some(heads), Some(tails)) = (heads, tails) else { return Err(failed) };
    Ok([0, 1].map(|k| {
        let back = tails[k].iter().rev().skip(1).copied();
        let line: Vec<Point> = [&heads[k][..], &halves[k][1..]].concat();
        simplify(&line.into_iter().chain(back).collect::<Vec<_>>())
    }))
}

/// The legal section with the fewest new quality defects among the first [`VERIFIED`] ones
/// (cheapest first; one without any ends the search).
fn on_layer(work: &Board, ends: [&End; 2], leader: &Leader<'_>) -> Option<Copper> {
    let Leader { pair, g, layer, .. } = *leader;
    let base = defects(work);
    let mut best: Option<(usize, Copper)> = None;
    for left in [true, false] {
        let Some(mut trunks) = Trunks::new(leader, ends, left) else { continue };
        let mut bans = [Vec::new(), Vec::new()];
        let mut verified = 0;
        for _ in 0..ATTEMPTS {
            if g.stop.expired() {
                break;
            }
            let Some(centre) = trunks.search(&bans) else { break };
            let last = centre.len() - 1;
            let (Some(da), Some(db)) =
                (dir8(centre[1] - centre[0]), dir8(centre[last] - centre[last - 1]))
            else {
                break;
            };
            let lines = join(leader, ends, left, &centre, [da, db]);
            if lines.is_err() {
                leader.stuck.set(true);
            }
            let ban = [Ban { at: centre[0], dir: da }, Ban { at: centre[last], dir: db }];
            let failed = lines.as_ref().err().copied().unwrap_or([true, true]);
            for k in (0..2).filter(|&k| failed[k]) {
                bans[k].push(ban[k]);
            }
            let Ok([p, n]) = lines else { continue };
            if length(&centre) < MIN_TRUNK {
                continue;
            }
            let tracks = to_tracks(&p, g.w, layer, pair.p).chain(to_tracks(&n, g.w, layer, pair.n));
            let copper = Copper { tracks: tracks.collect(), ..Copper::default() };
            let new = legal_defects(work, &copper).map(|d| d.saturating_sub(base));
            if let Some(d) = new
                && best.as_ref().is_none_or(|b| d < b.0)
            {
                best = Some((d, copper));
            }
            verified += 1;
            if new == Some(0) || verified == VERIFIED {
                break;
            }
        }
        if best.as_ref().is_some_and(|b| b.0 == 0) {
            break;
        }
    }
    best.map(|b| b.1)
}
