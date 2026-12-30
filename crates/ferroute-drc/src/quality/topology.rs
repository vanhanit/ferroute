// SPDX-License-Identifier: AGPL-3.0-only
//! Path-topology quality metrics: copper that loops, retraces or wanders.
//!
//! These are *quality* metrics, not DRC violations: they flag routes a layout expert would
//! redraw (a closed copper ring, a trace that doubles back over itself, an S-jog, a chain
//! that turns through a full circle, a long detour, a hook around the target pad).
//!
//! Every net is turned into a graph. Track and arc-chord vertices closer than
//! [`MERGE_NM`] (1 µm) are one node, a vertex lying on the interior of another segment
//! (within the same tolerance) splits it (T-junction), and a via is one node for all its
//! layers. A vertex inside pad copper is a *terminal* node for the chain metrics; the loop
//! and overlap metrics do not merge pads (two tracks joining the same two pads, e.g. a
//! duplicated USB pin, are no loop). Predicates are exact integer arithmetic; turning
//! angles use [`ferroute_geom::detmath::atan2`] (IEEE operations only), so every result is
//! bit-identical on every host.

use super::{Piece, groups};
use ferroute_board::{Board, LayerId, LayerSet, NetId, PadId, Via};
use ferroute_geom::{
    Coord, Hull, Point, Segment, detmath, point_segment_dist_lt, segment_segment_dist_lt,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Vertices closer than this (nm) are one node; a vertex this close to a segment's
/// interior is a T-junction on it.
pub const MERGE_NM: Coord = 1_000;
/// Overlap margin: segments must be closer than their width by more than this (nm).
const OVERLAP_MARGIN: Coord = 10_000;
/// A chain's absolute turning at or above this many degrees is excessive.
pub const EXCESS_TURNING_DEG: f64 = 360.0;
/// Detour ratios above these are reported (`detour_mild`, `detour_severe` of the summary).
pub const DETOUR_MILD: f64 = 1.4;
pub const DETOUR_SEVERE: f64 = 2.0;
/// Connections whose straight (octile) distance is shorter than this are not judged (nm).
const DETOUR_MIN_DIST: Coord = 1_000_000;
/// A hook is a turn of at least this many degrees ...
const HOOK_TURN_DEG: f64 = 180.0;
/// ... within this path length of the target pad (nm).
const HOOK_REACH: Coord = 2_000_000;

/// A closed ring of same-net copper on a non-pour net.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SelfLoop {
    pub at: Point,
    pub layer: LayerId,
    pub net: NetId,
}

/// Two non-adjacent same-net segments closer than their width: the copper doubles back or
/// retraces itself.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SelfOverlap {
    pub at: Point,
    pub layer: LayerId,
    pub net: NetId,
}

/// A segment shorter than `2 · (width + clearance)` between two opposite-sign turns.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SJog {
    pub at: Point,
    pub layer: LayerId,
    pub net: NetId,
}

/// A chain between pads / junctions / vias whose total absolute turning is ≥ 360°.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ExcessTurning {
    pub at: Point,
    pub layer: LayerId,
    pub net: NetId,
    /// Total absolute turning, whole degrees.
    pub degrees: u32,
}

/// A connection much longer than its octile distance.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Detour {
    pub at: Point,
    pub layer: LayerId,
    pub net: NetId,
    /// Routed length / octile distance × 1000.
    pub ratio_milli: u32,
}

/// A path that passes alongside its own target pad and turns by a net ≥ 180° (a U-turn, not
/// an S) within 2 mm of it.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadHook {
    pub at: Point,
    pub layer: LayerId,
    pub net: NetId,
    pub pad: PadId,
}

// ---------------------------------------------------------------- graph

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Kind {
    Free,
    Pad(PadId),
    Via(u32),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Key {
    Free(u8, usize),
    Pad(PadId),
    Via(u32),
}

struct Node {
    kind: Kind,
}

#[derive(Clone, Copy)]
struct Edge {
    a: usize,
    b: usize,
    p: Point,
    q: Point,
    layer: u8,
    width: Coord,
    arc: bool,
}

struct NetGraph {
    net: NetId,
    nodes: Vec<Node>,
    edges: Vec<Edge>,
    adj: Vec<Vec<usize>>,
}

/// An oriented segment of a walked chain.
#[derive(Clone, Copy)]
struct Seg {
    p: Point,
    q: Point,
    layer: u8,
    width: Coord,
    arc: bool,
}

struct Chain {
    net: NetId,
    segs: Vec<Seg>,
    start: Kind,
    end: Kind,
}

struct Uf(Vec<usize>);

impl Uf {
    fn new(n: usize) -> Self {
        Self((0..n).collect())
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.0[x] != x {
            self.0[x] = self.0[self.0[x]];
            x = self.0[x];
        }
        x
    }

    /// Merges the sets; `false` when they already were one.
    fn union(&mut self, a: usize, b: usize) -> bool {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra == rb {
            return false;
        }
        let (lo, hi) = (ra.min(rb), ra.max(rb));
        self.0[hi] = lo;
        true
    }
}

fn dist2(a: Point, b: Point) -> i128 {
    let d = a - b;
    d.dot(d)
}

/// Copper pieces of one net, per layer, in deterministic order.
fn by_net(board: &Board) -> BTreeMap<u32, Vec<(u8, Vec<Piece>)>> {
    let mut out: BTreeMap<u32, Vec<(u8, Vec<Piece>)>> = BTreeMap::new();
    for ((layer, net), pieces) in groups(board) {
        out.entry(net).or_default().push((layer, pieces));
    }
    out
}

/// Pads and vias of one net, for terminal classification.
struct Terminals<'a> {
    vias: Vec<(u32, &'a Via)>,
    pads: Vec<(PadId, Hull, LayerSet)>,
}

impl Terminals<'_> {
    /// The terminal kind of a vertex: via copper first, then (when `pads` is set) pad copper.
    fn classify(&self, layer: u8, p: Point, pads: bool) -> Kind {
        for &(i, v) in &self.vias {
            if v.layers.contains(LayerId(layer)) {
                let r = i128::from(v.diameter / 2);
                if dist2(p, v.pos) <= r * r {
                    return Kind::Via(i);
                }
            }
        }
        if pads {
            for (id, hull, layers) in &self.pads {
                if layers.contains(LayerId(layer)) && hull.clearance_violated(&Hull::disk(p, 0), 0)
                {
                    return Kind::Pad(*id);
                }
            }
        }
        Kind::Free
    }
}

/// Clusters `pts` (indices into it) closer than [`MERGE_NM`]; returns the cluster of each.
fn cluster(pts: &[Point]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..pts.len()).collect();
    order.sort_by_key(|&i| (pts[i].x, pts[i].y, i));
    let mut uf = Uf::new(pts.len());
    let limit = i128::from(MERGE_NM) * i128::from(MERGE_NM);
    for (k, &i) in order.iter().enumerate() {
        for &j in &order[k + 1..] {
            if pts[j].x - pts[i].x > MERGE_NM {
                break;
            }
            if dist2(pts[i], pts[j]) < limit {
                uf.union(i, j);
            }
        }
    }
    (0..pts.len()).map(|i| uf.find(i)).collect()
}

fn build(term: &Terminals<'_>, net: u32, layers: &[(u8, Vec<Piece>)], pads: bool) -> NetGraph {
    let net_id = NetId(net);
    let mut g = NetGraph { net: net_id, nodes: Vec::new(), edges: Vec::new(), adj: Vec::new() };
    let mut keys: BTreeMap<Key, usize> = BTreeMap::new();
    for (layer, pieces) in layers {
        let pts: Vec<Point> = pieces.iter().flat_map(|c| [c.seg.a, c.seg.b]).collect();
        let cl = cluster(&pts);
        // Representative point of a cluster: the smallest member (deterministic).
        let mut rep: BTreeMap<usize, Point> = BTreeMap::new();
        for (i, &c) in cl.iter().enumerate() {
            rep.entry(c).and_modify(|r| *r = (*r).min(pts[i])).or_insert(pts[i]);
        }
        let verts: Vec<(Point, usize)> = {
            let mut v: Vec<(Point, usize)> = rep.iter().map(|(&c, &p)| (p, c)).collect();
            v.sort_unstable();
            v
        };
        let mut node_of = |c: usize, g: &mut NetGraph| -> usize {
            let p = rep[&c];
            let kind = term.classify(*layer, p, pads);
            let key = match kind {
                Kind::Free => Key::Free(*layer, c),
                Kind::Pad(id) => Key::Pad(id),
                Kind::Via(v) => Key::Via(v),
            };
            *keys.entry(key).or_insert_with(|| {
                g.nodes.push(Node { kind });
                g.nodes.len() - 1
            })
        };
        for (k, c) in pieces.iter().enumerate() {
            let (ca, cb) = (cl[2 * k], cl[2 * k + 1]);
            // Vertices on the interior of this piece split it.
            let bb = c.seg.bbox().inflate(MERGE_NM);
            let first = verts.partition_point(|v| v.0.x < bb.min.x);
            let mut cuts: Vec<(i128, usize)> = Vec::new();
            for &(p, cv) in &verts[first..] {
                if p.x > bb.max.x {
                    break;
                }
                if cv != ca
                    && cv != cb
                    && p.y >= bb.min.y
                    && p.y <= bb.max.y
                    && point_segment_dist_lt(p, c.seg, MERGE_NM)
                {
                    cuts.push(((p - c.seg.a).dot(c.seg.b - c.seg.a), cv));
                }
            }
            cuts.sort_unstable();
            let mut chain = vec![ca];
            chain.extend(cuts.iter().map(|&(_, v)| v));
            chain.push(cb);
            chain.dedup();
            for w in chain.windows(2) {
                let (na, nb) = (node_of(w[0], &mut g), node_of(w[1], &mut g));
                if na != nb {
                    g.edges.push(Edge {
                        a: na,
                        b: nb,
                        p: rep[&w[0]],
                        q: rep[&w[1]],
                        layer: *layer,
                        width: c.width,
                        arc: c.arc,
                    });
                }
            }
        }
    }
    g.adj = vec![Vec::new(); g.nodes.len()];
    for (i, e) in g.edges.iter().enumerate() {
        g.adj[e.a].push(i);
        g.adj[e.b].push(i);
    }
    g
}

/// Net graphs. `pads`: vertices inside pad copper become pad terminals.
fn graphs(board: &Board, pads: bool) -> Vec<NetGraph> {
    let empty = || Terminals { vias: vec![], pads: vec![] };
    let mut term: BTreeMap<u32, Terminals<'_>> = BTreeMap::new();
    for (i, v) in board.vias.iter().enumerate() {
        let i = u32::try_from(i).unwrap_or(u32::MAX);
        term.entry(v.net.0).or_insert_with(empty).vias.push((i, v));
    }
    if pads {
        for id in board.pad_ids() {
            let pad = board.pad(id);
            if pad.net != NetId::NONE {
                term.entry(pad.net.0).or_insert_with(empty).pads.push((
                    id,
                    board.pad_hull(id),
                    pad.layers,
                ));
            }
        }
    }
    let none = empty();
    by_net(board)
        .into_iter()
        .filter(|(n, _)| *n != NetId::NONE.0)
        .map(|(n, layers)| build(term.get(&n).unwrap_or(&none), n, &layers, pads))
        .collect()
}

fn pour_net(board: &Board, net: NetId) -> bool {
    board.zones.iter().any(|z| z.net == net)
}

// ---------------------------------------------------------------- metrics

fn loops_of(board: &Board, gs: &[NetGraph]) -> Vec<SelfLoop> {
    let mut out = Vec::new();
    for g in gs.iter().filter(|g| !pour_net(board, g.net)) {
        let mut uf = Uf::new(g.nodes.len());
        for e in &g.edges {
            if !uf.union(e.a, e.b) {
                out.push(SelfLoop { at: e.p, layer: LayerId(e.layer), net: g.net });
            }
        }
    }
    out
}

/// Segments shorter than this are junction stubs, not judged for overlap (nm).
const OVERLAP_MIN_LEN: Coord = 50_000;

/// Signed turn at node `x` when walking edge `a` into `x` and on along edge `m` (degrees).
fn turn_at(a: &Edge, x: usize, m: &Edge) -> f64 {
    let toward = if a.b == x { a.q - a.p } else { a.p - a.q };
    let along = if m.a == x { m.q - m.p } else { m.p - m.q };
    turn_deg(toward, along)
}

/// `true` when `a` and `c` are joined by one short edge forming a plain bend or chamfer
/// (same-sign turns adding up to less than 135 degrees): their ends are close by construction.
fn smooth_bend(g: &NetGraph, links: &BTreeMap<(usize, usize), usize>, a: &Edge, c: &Edge) -> bool {
    for x in [a.a, a.b] {
        for y in [c.a, c.b] {
            let Some(&mi) = links.get(&(x.min(y), x.max(y))) else { continue };
            let m = &g.edges[mi];
            let t1 = turn_at(a, x, m);
            // Continue along `m` from `x` to `y`, then along `c` away from `y`.
            let reversed = Edge { a: m.b, b: m.a, p: m.q, q: m.p, ..*m };
            let m_dir = if m.a == x { *m } else { reversed };
            let t2 = {
                let into = m_dir.q - m_dir.p;
                let away = if c.a == y { c.q - c.p } else { c.p - c.q };
                turn_deg(into, away)
            };
            if t1 * t2 >= 0.0 && (t1 + t2).abs() < 135.0 {
                return true;
            }
        }
    }
    false
}

fn overlaps_of(board: &Board, gs: &[NetGraph]) -> Vec<SelfOverlap> {
    let mut out = Vec::new();
    let min2 = i128::from(OVERLAP_MIN_LEN) * i128::from(OVERLAP_MIN_LEN);
    for g in gs.iter().filter(|g| !pour_net(board, g.net)) {
        let mut links: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for (i, e) in g.edges.iter().enumerate() {
            links.entry((e.a.min(e.b), e.a.max(e.b))).or_insert(i);
        }
        for layer in g.edges.iter().map(|e| e.layer).collect::<std::collections::BTreeSet<_>>() {
            let es: Vec<(Edge, Segment)> = g
                .edges
                .iter()
                .filter(|e| e.layer == layer && !e.arc && dist2(e.p, e.q) > min2)
                .map(|e| (*e, Segment::new(e.p, e.q)))
                .collect();
            for (k, &(ea, sa)) in es.iter().enumerate() {
                for &(eb, sb) in &es[k + 1..] {
                    let reach = (ea.width + eb.width) / 2 - OVERLAP_MARGIN;
                    if reach <= 0
                        || ea.a == eb.a
                        || ea.a == eb.b
                        || ea.b == eb.a
                        || ea.b == eb.b
                        || !sa.bbox().inflate(reach).intersects(sb.bbox())
                        || !segment_segment_dist_lt(sa, sb, reach)
                        || smooth_bend(g, &links, &ea, &eb)
                    {
                        continue;
                    }
                    out.push(SelfOverlap { at: ea.p, layer: LayerId(layer), net: g.net });
                }
            }
        }
    }
    out
}

/// Chains of `g`: maximal paths whose interior nodes are plain two-edge vertices. Pads and
/// (unless `pass_via`) vias end a chain, as do junctions and dead ends.
fn chains_of(g: &NetGraph, pass_via: bool) -> Vec<Chain> {
    let terminal = |n: usize| match g.nodes[n].kind {
        Kind::Pad(_) => true,
        Kind::Via(_) => !pass_via || g.adj[n].len() != 2,
        Kind::Free => g.adj[n].len() != 2,
    };
    let mut seen = vec![false; g.edges.len()];
    let mut out = Vec::new();
    for s in 0..g.nodes.len() {
        if !terminal(s) {
            continue;
        }
        for &e0 in &g.adj[s] {
            if seen[e0] {
                continue;
            }
            let mut segs = Vec::new();
            let (mut cur, mut e) = (s, e0);
            loop {
                seen[e] = true;
                let ed = g.edges[e];
                let (p, q, next) =
                    if ed.a == cur { (ed.p, ed.q, ed.b) } else { (ed.q, ed.p, ed.a) };
                segs.push(Seg { p, q, layer: ed.layer, width: ed.width, arc: ed.arc });
                cur = next;
                if terminal(cur) {
                    break;
                }
                let Some(&n) = g.adj[cur].iter().find(|&&x| x != e) else { break };
                if seen[n] {
                    break;
                }
                e = n;
            }
            out.push(Chain { net: g.net, segs, start: g.nodes[s].kind, end: g.nodes[cur].kind });
        }
    }
    out
}

fn dir(s: &Seg) -> Point {
    s.q - s.p
}

/// Signed turn from `u` to `v` in degrees (counter-clockwise positive).
#[allow(clippy::cast_precision_loss)]
fn turn_deg(u: Point, v: Point) -> f64 {
    detmath::atan2(u.cross(v) as f64, u.dot(v) as f64) * (180.0 / std::f64::consts::PI)
}

fn has_arc(c: &Chain) -> bool {
    c.segs.iter().any(|s| s.arc)
}

fn total_turning(segs: &[Seg]) -> f64 {
    segs.windows(2).map(|w| turn_deg(dir(&w[0]), dir(&w[1])).abs()).sum()
}

#[allow(clippy::cast_precision_loss)]
fn seg_len(s: &Seg) -> f64 {
    let d = dir(s);
    ((d.x as f64).powi(2) + (d.y as f64).powi(2)).sqrt()
}

fn s_jogs_of(board: &Board, chains: &[Chain]) -> Vec<SJog> {
    let mut out = Vec::new();
    for c in chains.iter().filter(|c| !has_arc(c)) {
        let clearance = board.clearance_between(c.net, c.net);
        for w in c.segs.windows(3) {
            let (a, m, b) = (&w[0], &w[1], &w[2]);
            if a.layer != m.layer || m.layer != b.layer {
                continue;
            }
            let lim = i128::from(2 * (m.width + clearance));
            let d = dir(m);
            if d.dot(d) < lim * lim && dir(a).cross(d).signum() * d.cross(dir(b)).signum() < 0 {
                out.push(SJog { at: m.p, layer: LayerId(m.layer), net: c.net });
            }
        }
    }
    out
}

fn excess_of(chains: &[Chain]) -> Vec<ExcessTurning> {
    chains
        .iter()
        .filter(|c| !has_arc(c))
        .filter_map(|c| {
            let t = total_turning(&c.segs);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            (t >= EXCESS_TURNING_DEG - 0.01).then(|| ExcessTurning {
                at: c.segs[0].p,
                layer: LayerId(c.segs[0].layer),
                net: c.net,
                degrees: t.round() as u32,
            })
        })
        .collect()
}

/// Octile distance (nm) between two points: diagonal moves cost √2.
#[allow(clippy::cast_precision_loss)]
fn octile(a: Point, b: Point) -> f64 {
    let (dx, dy) = ((a.x - b.x).abs() as f64, (a.y - b.y).abs() as f64);
    let (lo, hi) = (dx.min(dy), dx.max(dy));
    hi + (std::f64::consts::SQRT_2 - 1.0) * lo
}

fn detours_of(chains: &[Chain]) -> Vec<Detour> {
    chains
        .iter()
        .filter(|c| !has_arc(c))
        .filter_map(|c| {
            let (a, b) = (c.segs[0].p, c.segs[c.segs.len() - 1].q);
            let straight = octile(a, b);
            let len: f64 = c.segs.iter().map(seg_len).sum();
            #[allow(clippy::cast_precision_loss)]
            if straight < DETOUR_MIN_DIST as f64 || len / straight <= DETOUR_MILD {
                return None;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            Some(Detour {
                at: a,
                layer: LayerId(c.segs[0].layer),
                net: c.net,
                ratio_milli: (len / straight * 1000.0).min(f64::from(u32::MAX)) as u32,
            })
        })
        .collect()
}

fn hooks_of(board: &Board, chains: &[Chain]) -> Vec<PadHook> {
    let mut out = Vec::new();
    for c in chains.iter().filter(|c| !has_arc(c)) {
        for (kind, rev) in [(c.start, false), (c.end, true)] {
            let Kind::Pad(id) = kind else { continue };
            // Path from the pad outwards.
            let path: Vec<Seg> = if rev {
                c.segs.iter().rev().map(|s| Seg { p: s.q, q: s.p, ..*s }).collect()
            } else {
                c.segs.clone()
            };
            let centre = board.pad_position(id);
            let hull = board.pad_hull(id);
            let near = 2 * board.clearance_between(c.net, c.net);
            // Segments (and the turns between them) within HOOK_REACH of the pad.
            let (mut off, mut turning, mut alongside) = (0.0_f64, 0.0_f64, false);
            #[allow(clippy::cast_precision_loss)]
            let limit = HOOK_REACH as f64;
            for (i, s) in path.iter().enumerate() {
                if off >= limit {
                    break;
                }
                if i > 0 {
                    turning += turn_deg(dir(&path[i - 1]), dir(s));
                    if hull.clearance_violated(&Hull::capsule(s.p, s.q, s.width / 2), near) {
                        alongside = true;
                    }
                }
                off += seg_len(s);
            }
            if alongside && turning.abs() >= HOOK_TURN_DEG - 0.01 {
                out.push(PadHook {
                    at: centre,
                    layer: LayerId(path[0].layer),
                    net: c.net,
                    pad: id,
                });
            }
        }
    }
    out
}

// ---------------------------------------------------------------- public API

/// Closed copper rings (cycles in the copper graph) of non-pour nets: one entry per
/// independent cycle. Vertices within 1 µm are one node; a via joins its layers; pads do
/// not join tracks (two connections between the same two pads are no loop).
#[must_use]
pub fn self_loops(board: &Board) -> Vec<SelfLoop> {
    loops_of(board, &graphs(board, false))
}

/// Same-net, non-adjacent segments closer than their width (copper that doubles back);
/// pour nets are exempt (the pour merges their copper).
/// Segments are compared a trace width in from their ends, so the legs of a short bend or
/// chamfer never count.
#[must_use]
pub fn self_overlaps(board: &Board) -> Vec<SelfOverlap> {
    overlaps_of(board, &graphs(board, false))
}

/// Segments shorter than `2 · (width + clearance)` between two opposite-sign turns.
#[must_use]
pub fn s_jogs(board: &Board) -> Vec<SJog> {
    s_jogs_of(board, &chains_of_all(board, false))
}

/// Chains between pads / junctions / vias / dead ends with total absolute turning ≥ 360°
/// (meanders of true arcs are exempt).
#[must_use]
pub fn excess_turning(board: &Board) -> Vec<ExcessTurning> {
    excess_of(&chains_of_all(board, false))
}

/// Connections (chains through vias) longer than [`DETOUR_MILD`] × their octile distance.
#[must_use]
pub fn detours(board: &Board) -> Vec<Detour> {
    detours_of(&chains_of_all(board, true))
}

/// Paths that pass alongside their own target pad and turn by a net ≥ 180° within 2 mm of it.
#[must_use]
pub fn pad_hooks(board: &Board) -> Vec<PadHook> {
    hooks_of(board, &chains_of_all(board, false))
}

fn chains_of_all(board: &Board, pass_via: bool) -> Vec<Chain> {
    graphs(board, true).iter().flat_map(|g| chains_of(g, pass_via)).collect()
}

/// Counts of every quality metric of a board (see [`summary`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct QualitySummary {
    pub acute_angles: usize,
    pub right_angles: usize,
    pub slivers: usize,
    pub near_pad_bends: usize,
    pub pad_wraps: usize,
    pub via_jogs: usize,
    pub self_loops: usize,
    pub self_overlaps: usize,
    pub s_jogs: usize,
    pub excess_turning: usize,
    /// Connections with routed length > 1.4 × octile distance (includes the severe ones).
    pub detour_mild: usize,
    /// Connections with routed length > 2.0 × octile distance.
    pub detour_severe: usize,
    pub pad_hooks: usize,
    /// Tracks and vias that lead nowhere.
    #[serde(default)]
    pub loose_ends: usize,
}

/// Every quality metric of `board`. Deterministic.
#[must_use]
pub fn summary(board: &Board) -> QualitySummary {
    QualitySummary::of(&places(board))
}

impl QualitySummary {
    #[must_use]
    pub fn of(places: &[Place]) -> Self {
        let n = |kind| places.iter().filter(|p| p.kind == kind).count();
        Self {
            acute_angles: n(Defect::Acute),
            right_angles: n(Defect::RightAngle),
            slivers: n(Defect::Sliver),
            near_pad_bends: n(Defect::NearPadBend),
            pad_wraps: n(Defect::PadWrap),
            via_jogs: n(Defect::ViaJog),
            self_loops: n(Defect::SelfLoop),
            self_overlaps: n(Defect::SelfOverlap),
            s_jogs: n(Defect::SJog),
            excess_turning: n(Defect::ExcessTurning),
            detour_mild: n(Defect::DetourMild) + n(Defect::DetourSevere),
            detour_severe: n(Defect::DetourSevere),
            pad_hooks: n(Defect::PadHook),
            loose_ends: n(Defect::LooseEnd),
        }
    }
}

/// The kinds of routing defects, named as in the reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Defect {
    /// Copper that leads nowhere, but for a trace that ends in a pour of its net.
    LooseEnd,
    Acute,
    RightAngle,
    Sliver,
    NearPadBend,
    PadWrap,
    ViaJog,
    SelfLoop,
    SelfOverlap,
    SJog,
    ExcessTurning,
    /// Routed length > 1.4 × octile distance.
    DetourMild,
    /// Routed length > 2.0 × octile distance.
    DetourSevere,
    PadHook,
}

/// Where a defect is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Place {
    pub kind: Defect,
    pub net: NetId,
    /// None for a via.
    pub layer: Option<LayerId>,
    pub at: Point,
}

/// Every place [`summary`] counts, sorted; each graph is built once.
#[must_use]
pub fn places(board: &Board) -> Vec<Place> {
    let plain = graphs(board, false);
    let padded = graphs(board, true);
    let chains: Vec<Chain> = padded.iter().flat_map(|g| chains_of(g, false)).collect();
    let through: Vec<Chain> = padded.iter().flat_map(|g| chains_of(g, true)).collect();
    let mut out = Vec::new();
    macro_rules! add {
        ($kind:expr, $found:expr) => {
            out.extend($found.iter().map(|d| Place {
                kind: $kind,
                net: d.net,
                layer: Some(d.layer),
                at: d.at,
            }))
        };
    }
    add!(Defect::Acute, super::acute_angles(board));
    add!(Defect::RightAngle, super::right_angles(board));
    add!(Defect::Sliver, super::slivers(board));
    add!(Defect::NearPadBend, super::near_pad_bends(board));
    add!(Defect::PadWrap, super::pad_wraps(board));
    add!(Defect::SelfLoop, loops_of(board, &plain));
    add!(Defect::SelfOverlap, overlaps_of(board, &plain));
    add!(Defect::SJog, s_jogs_of(board, &chains));
    add!(Defect::ExcessTurning, excess_of(&chains));
    let (severe, mild): (Vec<Detour>, Vec<Detour>) = detours_of(&through)
        .into_iter()
        .partition(|d| f64::from(d.ratio_milli) > DETOUR_SEVERE * 1000.0);
    add!(Defect::DetourSevere, severe);
    add!(Defect::DetourMild, mild);
    add!(Defect::PadHook, hooks_of(board, &chains));
    let jogs = super::via_jogs(board);
    let jogs = jogs.iter().map(|j| (Defect::ViaJog, j.net, None, j.at));
    let loose = super::loose_ends(board);
    let loose = loose.iter().filter(|e| e.kind != super::LooseKind::InPour).map(|e| {
        let layer = (e.kind == super::LooseKind::TrackEnd).then_some(e.layer);
        (Defect::LooseEnd, e.net, layer, e.at)
    });
    out.extend(jogs.chain(loose).map(|(kind, net, layer, at)| Place { kind, net, layer, at }));
    out.sort_unstable();
    out
}
