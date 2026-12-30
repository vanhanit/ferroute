// SPDX-License-Identifier: AGPL-3.0-only
//! Per-net topology gate for the emitted copper.
//!
//! The lattice router, the pad stubs and the gridless passes can leave a net's copper with
//! a closed loop (a trace that re-joins itself, e.g. a stub folding back over the path) that
//! a professional would never draw. This pass builds each net's copper graph:
//!
//! * new tracks are split at every vertex of the net's copper that lies exactly on their
//!   interior and at exact integer crossings of two of the net's own tracks;
//! * vertices (of one layer) closer than [`MERGE`] are one node; vias and pad centres join
//!   the nodes of their layers; existing copper is fixed;
//! * maximal runs of degree-2 nodes are *chains*; chains are admitted shortest first
//!   (Kruskal) and a chain whose two ends are already connected is a redundant loop and is
//!   dropped, so the shortest connection between the loop's attachment nodes survives.
//!
//! Nets with a copper pour are skipped (loops are harmless there). The pass never adds
//! copper, never changes a width or a via, and a final oracle comparison returns the input
//! unchanged if the result is worse in any measured way. [`audit`] reports the same
//! defects (loops, self-overlaps, S-jogs) for any board.

use crate::straighten::{on_interior, quality_with_overlaps, unit};
use ferroute_board::{ArcTrack, Board, BoardEdit, LayerId, LayerSet, NetId, PadId, Track, Via};
use ferroute_drc::connectivity::UnionFind;
use ferroute_geom::{Coord, Hull, Point, Segment, point_segment_dist_lt};
use std::collections::{BTreeMap, BTreeSet};

/// Vertices closer than this (nm) are the same node.
pub const MERGE: Coord = 1_000;
const BUCKET: Coord = 4_000;
/// Nets with more tracks per layer than this skip the quadratic crossing search.
const MAX_CROSS: usize = 600;

/// Topology defects of a board's routed copper.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Audit {
    /// Redundant copper loops on nets without a pour (cyclomatic number).
    pub self_loops: usize,
    /// Pairs of non-adjacent same-net segments whose copper overlaps.
    pub self_overlaps: usize,
    /// Short segments between two opposite turns.
    pub s_jogs: usize,
}

/// Index of nodes keyed by layer and position, merging points within [`MERGE`].
#[derive(Default)]
struct Nodes {
    reps: Vec<(LayerId, Point)>,
    buckets: BTreeMap<(u8, i64, i64), Vec<u32>>,
}

impl Nodes {
    fn id(&mut self, layer: LayerId, p: Point) -> u32 {
        let (bx, by) = (p.x.div_euclid(BUCKET), p.y.div_euclid(BUCKET));
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(v) = self.buckets.get(&(layer.0, bx + dx, by + dy)) {
                    for &n in v {
                        let q = self.reps[n as usize].1;
                        if (q.x - p.x).abs() <= MERGE && (q.y - p.y).abs() <= MERGE {
                            return n;
                        }
                    }
                }
            }
        }
        let n = u32::try_from(self.reps.len()).unwrap_or(u32::MAX);
        self.reps.push((layer, p));
        self.buckets.entry((layer.0, bx, by)).or_default().push(n);
        n
    }
}

/// A piece of a new track between two consecutive touch points.
#[derive(Clone)]
struct Piece {
    track: Track,
    u: u32,
    v: u32,
    alive: bool,
}

/// Exact integer crossing of the interiors of `a` and `b`, if any.
fn crossing(a: (Point, Point), b: (Point, Point)) -> Option<Point> {
    let (p, q) = (a.0, b.0);
    let (r, s) = (a.1 - a.0, b.1 - b.0);
    let den = r.cross(s);
    if den == 0 {
        return None;
    }
    let qp = q - p;
    let (tn, un) = (qp.cross(s), qp.cross(r));
    let inside = |n: i128| if den > 0 { n > 0 && n < den } else { n < 0 && n > den };
    if !inside(tn) || !inside(un) {
        return None;
    }
    let (nx, ny) = (i128::from(r.x) * tn, i128::from(r.y) * tn);
    if nx % den != 0 || ny % den != 0 {
        return None;
    }
    Some(Point::new(
        i64::try_from(i128::from(p.x) + nx / den).ok()?,
        i64::try_from(i128::from(p.y) + ny / den).ok()?,
    ))
}

/// Splits `t` at the given touch points (exactly on its interior), ordered along it.
fn split(t: &Track, at: &BTreeSet<Point>) -> Vec<Track> {
    let mut cuts: Vec<Point> =
        at.iter().copied().filter(|&q| on_interior(t.start, t.end, q)).collect();
    cuts.sort_by_key(|&q| t.start.dist(q).round() as u64);
    let mut pts = vec![t.start];
    pts.extend(cuts);
    pts.push(t.end);
    pts.windows(2).map(|w| Track { start: w[0], end: w[1], ..t.clone() }).collect()
}

/// `(length, first piece, end nodes, pieces)` of a run of degree-2 nodes.
type Chain = (u64, usize, (u32, u32), Vec<usize>);

/// The plan for one net: pieces, node anchors and the chains that are redundant.
struct NetPlan {
    pieces: Vec<Piece>,
    anchor: Vec<bool>,
    nodes: Nodes,
    dropped: usize,
}

/// Builds the net graph from `new` tracks (rewritable) over fixed copper and decides the
/// redundant chains.
fn plan_net(
    base: &Board,
    net: NetId,
    new: &[Track],
    extra_vias: &[ferroute_board::Via],
) -> NetPlan {
    let mut nodes = Nodes::default();
    let mut anchor: Vec<bool> = Vec::new();
    let mark = |anchor: &mut Vec<bool>, n: u32, v: bool| {
        if anchor.len() <= n as usize {
            anchor.resize(n as usize + 1, false);
        }
        anchor[n as usize] |= v;
    };
    // Touch points per layer: endpoints of every track of the net, vias and pad centres.
    let fixed: Vec<&Track> = base.tracks.iter().filter(|t| t.net == net).collect();
    let mut touch: BTreeMap<u8, BTreeSet<Point>> = BTreeMap::new();
    for t in fixed.iter().copied().chain(new.iter()) {
        let s = touch.entry(t.layer.0).or_default();
        s.insert(t.start);
        s.insert(t.end);
    }
    let vias: Vec<&ferroute_board::Via> =
        base.vias.iter().chain(extra_vias).filter(|v| v.net == net).collect();
    for v in &vias {
        for l in 0..base.layer_count() {
            if v.layers.contains(LayerId(l)) {
                touch.entry(l).or_default().insert(v.pos);
            }
        }
    }
    let pads: Vec<_> = base.pad_ids().filter(|&p| base.pad(p).net == net).collect();
    for &p in &pads {
        for l in 0..base.layer_count() {
            if base.pad(p).layers.contains(LayerId(l)) {
                touch.entry(l).or_default().insert(base.pad_position(p));
            }
        }
    }
    // Split the new tracks, including at exact crossings among themselves.
    let mut cross: BTreeMap<usize, BTreeSet<Point>> = BTreeMap::new();
    let mut per_layer: BTreeMap<u8, Vec<usize>> = BTreeMap::new();
    for (k, t) in new.iter().enumerate() {
        per_layer.entry(t.layer.0).or_default().push(k);
    }
    for idxs in per_layer.values().filter(|v| v.len() <= MAX_CROSS) {
        for (x, &i) in idxs.iter().enumerate() {
            for &j in &idxs[x + 1..] {
                let (a, b) = (&new[i], &new[j]);
                if let Some(p) = crossing((a.start, a.end), (b.start, b.end)) {
                    cross.entry(i).or_default().insert(p);
                    cross.entry(j).or_default().insert(p);
                }
            }
        }
    }
    let mut uf_pairs: Vec<(u32, u32)> = Vec::new();
    // Fixed copper first: it defines the anchors and the initial connectivity.
    for t in &fixed {
        let (a, b) = (nodes.id(t.layer, t.start), nodes.id(t.layer, t.end));
        mark(&mut anchor, a, true);
        mark(&mut anchor, b, true);
        uf_pairs.push((a, b));
    }
    let hub = |nodes: &mut Nodes,
               anchor: &mut Vec<bool>,
               pairs: &mut Vec<(u32, u32)>,
               pos: Point,
               layers: &mut dyn Iterator<Item = LayerId>| {
        let mut first: Option<u32> = None;
        for l in layers {
            let n = nodes.id(l, pos);
            mark(anchor, n, true);
            if let Some(f) = first {
                pairs.push((f, n));
            }
            first.get_or_insert(n);
        }
    };
    for v in &vias {
        let mut it = (0..base.layer_count()).map(LayerId).filter(|&l| v.layers.contains(l));
        hub(&mut nodes, &mut anchor, &mut uf_pairs, v.pos, &mut it);
    }
    for &p in &pads {
        let pad = base.pad(p);
        let mut it = (0..base.layer_count()).map(LayerId).filter(|&l| pad.layers.contains(l));
        hub(&mut nodes, &mut anchor, &mut uf_pairs, base.pad_position(p), &mut it);
    }
    let mut pieces: Vec<Piece> = Vec::new();
    for (k, t) in new.iter().enumerate() {
        let mut at = touch.get(&t.layer.0).cloned().unwrap_or_default();
        if let Some(c) = cross.get(&k) {
            at.extend(c.iter().copied());
        }
        for s in split(t, &at) {
            if s.start == s.end {
                continue;
            }
            let (u, v) = (nodes.id(s.layer, s.start), nodes.id(s.layer, s.end));
            pieces.push(Piece { track: s, u, v, alive: true });
        }
    }
    let n_nodes = nodes.reps.len();
    anchor.resize(n_nodes, false);
    let mut uf = UnionFind::new(n_nodes.max(1));
    for (a, b) in uf_pairs {
        uf.union(a, b);
    }
    // Chains of degree-2, non-anchor nodes.
    let mut inc: Vec<Vec<usize>> = vec![Vec::new(); n_nodes];
    for (k, p) in pieces.iter().enumerate() {
        inc[p.u as usize].push(k);
        inc[p.v as usize].push(k);
    }
    // A trace that ends in a pad off its centre is joined to it all the same.
    for p in &pieces {
        for (n, at) in [(p.u, p.track.start), (p.v, p.track.end)] {
            if anchor[n as usize] || inc[n as usize].len() != 1 {
                continue;
            }
            let on = |&&id: &&PadId| {
                base.pad(id).layers.contains(p.track.layer)
                    && base.pad_hull(id).contains_disk(at, 0)
            };
            if let Some(&id) = pads.iter().find(on) {
                anchor[n as usize] = true;
                uf.union(n, nodes.id(p.track.layer, base.pad_position(id)));
            }
        }
    }
    let through = |n: u32| !anchor[n as usize] && inc[n as usize].len() == 2;
    let mut used = vec![false; pieces.len()];
    // (length, first piece, ends, pieces)
    let mut chains: Vec<Chain> = Vec::new();
    for k0 in 0..pieces.len() {
        if used[k0] {
            continue;
        }
        used[k0] = true;
        let mut list = vec![k0];
        let (mut head, mut tail) = (pieces[k0].u, pieces[k0].v);
        // Extend at the tail, then at the head.
        for forward in [true, false] {
            loop {
                let end = if forward { tail } else { head };
                if !through(end) {
                    break;
                }
                let Some(&nk) = inc[end as usize].iter().find(|&&c| !used[c]) else { break };
                used[nk] = true;
                let other = if pieces[nk].u == end { pieces[nk].v } else { pieces[nk].u };
                if forward {
                    list.push(nk);
                    tail = other;
                } else {
                    list.insert(0, nk);
                    head = other;
                }
            }
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let len = list.iter().map(|&k| pieces[k].track.start.dist(pieces[k].track.end)).sum::<f64>()
            as u64;
        chains.push((len, k0, (head, tail), list));
    }
    chains.sort_by_key(|c| (c.0, c.1));
    let mut dropped = 0;
    for (_, _, (u, v), list) in chains {
        if uf.find(u) == uf.find(v) {
            for k in list {
                pieces[k].alive = false;
            }
            dropped += 1;
        } else {
            uf.union(u, v);
        }
    }
    NetPlan { pieces, anchor, nodes, dropped }
}

/// Re-joins collinear kept pieces meeting at an unanchored degree-2 node.
fn rejoin(plan: &NetPlan) -> Vec<Track> {
    let mut pieces: Vec<Piece> = plan.pieces.iter().filter(|p| p.alive).cloned().collect();
    loop {
        let mut inc: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
        for (k, p) in pieces.iter().enumerate() {
            inc.entry(p.u).or_default().push(k);
            inc.entry(p.v).or_default().push(k);
        }
        let mut found: Option<(usize, usize, u32)> = None;
        for (&n, v) in &inc {
            if v.len() == 2 && !plan.anchor[n as usize] && v[0] != v[1] {
                let (a, b) = (&pieces[v[0]].track, &pieces[v[1]].track);
                let at = plan.nodes.reps[n as usize].1;
                let far = |t: &Track| if t.start == at { t.end } else { t.start };
                let near = |t: &Track| t.start == at || t.end == at;
                if a.layer == b.layer
                    && a.width == b.width
                    && a.locked == b.locked
                    && a.origin == b.origin
                    && near(a)
                    && near(b)
                    && unit(at - far(a)) == unit(far(b) - at)
                    && (at - far(a)).cross(far(b) - at) == 0
                {
                    found = Some((v[0], v[1], n));
                    break;
                }
            }
        }
        let Some((i, j, n)) = found else { break };
        let at = plan.nodes.reps[n as usize].1;
        let (a, b) = (pieces[i].clone(), pieces[j].clone());
        let (fa, fb) = (
            if a.track.start == at { a.track.end } else { a.track.start },
            if b.track.start == at { b.track.end } else { b.track.start },
        );
        let (ua, ub) = (
            if a.track.start == at { a.v } else { a.u },
            if b.track.start == at { b.v } else { b.u },
        );
        let merged =
            Piece { track: Track { start: fa, end: fb, ..a.track }, u: ua, v: ub, alive: true };
        pieces[i] = merged;
        pieces.remove(j);
    }
    pieces.into_iter().map(|p| p.track).collect()
}

fn pour_nets(board: &Board) -> BTreeSet<NetId> {
    board.zones.iter().map(|z| z.net).collect()
}

/// Removes redundant same-net copper loops from `edit`'s new tracks (see the module docs).
/// `base` is the board before `edit`. All nets' repairs are tried together first; when that
/// makes the board worse, each net's repair is kept on its own merit (one bad net no longer
/// costs every other net its repair).
#[must_use]
pub fn repair(base: &Board, edit: &BoardEdit) -> BoardEdit {
    let pours = pour_nets(base);
    let mut by_net: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for (k, t) in edit.new_tracks.iter().enumerate() {
        if t.net != NetId::NONE && !pours.contains(&t.net) {
            by_net.entry(t.net.0).or_default().push(k);
        }
    }
    let mut plans: Vec<(NetId, Vec<Track>)> = Vec::new();
    for (net, idxs) in by_net {
        let net = NetId(net);
        let new: Vec<Track> = idxs.iter().map(|&k| edit.new_tracks[k].clone()).collect();
        let plan = plan_net(base, net, &new, &edit.new_vias);
        if plan.dropped > 0 {
            plans.push((net, rejoin(&plan)));
        }
    }
    if plans.is_empty() {
        return edit.clone();
    }
    let before = quality_with_overlaps(base, edit);
    let out = with_net_tracks(edit, &plans);
    let after = quality_with_overlaps(base, &out);
    if !after.worse_than(&before) {
        return out;
    }
    tracing::warn!(
        ?before,
        ?after,
        "topology repair of all nets made the result worse; trying net by net"
    );
    let (mut cur, mut cur_q) = (edit.clone(), before);
    for plan in &plans {
        let cand = with_net_tracks(&cur, std::slice::from_ref(plan));
        let q = quality_with_overlaps(base, &cand);
        if !q.worse_than(&cur_q) {
            (cur, cur_q) = (cand, q);
        }
    }
    cur
}

/// `edit` with every new track of each listed net replaced by the given tracks (placed
/// where the net's first new track was).
fn with_net_tracks(edit: &BoardEdit, plans: &[(NetId, Vec<Track>)]) -> BoardEdit {
    let mut new_tracks = Vec::with_capacity(edit.new_tracks.len());
    let mut placed: BTreeSet<NetId> = BTreeSet::new();
    for t in &edit.new_tracks {
        match plans.iter().find(|(n, _)| *n == t.net) {
            Some((n, v)) => {
                if placed.insert(*n) {
                    new_tracks.extend(v.iter().cloned());
                }
            }
            None => new_tracks.push(t.clone()),
        }
    }
    BoardEdit { new_tracks, ..edit.clone() }
}

/// Removes new copper that connects nothing (INV-ROUTE-3): a new track or arc of a net
/// without a pour with an end that touches nothing else of its net on that layer (no pad,
/// via, other track or arc end, and not exactly on another of its segments) is dropped,
/// repeatedly, so whole dead-end chains go (the partial copper of a failed connection, a
/// hairpin left by a failed pair). A new via with copper on one layer only is such an end
/// ([`joins_nothing`]). Then new vias of such nets that no copper of the net
/// touches any more. Never removes copper that joins two anchors, so connectivity is
/// unchanged. Returns the trimmed edit and the removed track length (nm) and via count.
#[must_use]
pub fn trim_dangling(base: &Board, edit: &BoardEdit) -> (BoardEdit, f64, usize) {
    let pours = pour_nets(base);
    let mut out = edit.clone();
    let mut removed_nm = 0.0;
    let n_vias = edit.new_vias.len();
    let skip = |n: NetId| n == NetId::NONE || pours.contains(&n);
    loop {
        let mut after = base.clone();
        after.apply(&out);
        out.new_vias.retain(|v| skip(v.net) || !joins_nothing(&after, v));
        after.vias.truncate(base.vias.len());
        after.vias.extend(out.new_vias.iter().cloned());
        let n_tracks = after.tracks.len() - out.new_tracks.len();
        let n_arcs = after.arcs.len() - out.new_arcs.len();
        let touches = |net: NetId, layer: LayerId, p: Point, me: (bool, usize)| {
            anchored_at(&after, net, layer, p) || !copper_at(&after, net, layer, p, me).is_empty()
        };
        let dead_t: BTreeSet<usize> = out
            .new_tracks
            .iter()
            .enumerate()
            .filter(|(_, t)| !skip(t.net))
            .filter(|(k, t)| {
                let me = (true, n_tracks + k);
                !touches(t.net, t.layer, t.start, me) || !touches(t.net, t.layer, t.end, me)
            })
            .map(|(k, _)| k)
            .collect();
        let dead_a: BTreeSet<usize> = out
            .new_arcs
            .iter()
            .enumerate()
            .filter(|(_, a)| !skip(a.net))
            .filter(|(k, a)| {
                let me = (false, n_arcs + k);
                !touches(a.net, a.layer, a.start, me) || !touches(a.net, a.layer, a.end, me)
            })
            .map(|(k, _)| k)
            .collect();
        if dead_t.is_empty() && dead_a.is_empty() {
            break;
        }
        removed_nm += dead_t
            .iter()
            .map(|&k| out.new_tracks[k].start.dist(out.new_tracks[k].end))
            .sum::<f64>();
        out.new_tracks = out
            .new_tracks
            .iter()
            .enumerate()
            .filter(|(k, _)| !dead_t.contains(k))
            .map(|(_, t)| t.clone())
            .collect();
        out.new_arcs = out
            .new_arcs
            .iter()
            .enumerate()
            .filter(|(k, _)| !dead_a.contains(k))
            .map(|(_, a)| a.clone())
            .collect();
    }
    removed_nm += trim_pour_tails(base, &mut out, &pours);
    // Vias the trim left touching nothing of their net.
    let mut after = base.clone();
    after.apply(&out);
    out.new_vias.retain(|v| {
        skip(v.net)
            || after.tracks.iter().any(|t| t.net == v.net && (t.start == v.pos || t.end == v.pos))
            || after.arcs.iter().any(|a| a.net == v.net && (a.start == v.pos || a.end == v.pos))
            || after
                .pad_ids()
                .any(|id| after.pad(id).net == v.net && after.pad_hull(id).contains_disk(v.pos, 0))
    });
    let vias_removed = n_vias - out.new_vias.len();
    (out, removed_nm, vias_removed)
}

/// `v` could go without parting anything: its net's copper touches it on one layer at most,
/// and there all of it hangs together without the via.
fn joins_nothing(b: &Board, v: &Via) -> bool {
    enum Item<'a> {
        Track(&'a Track),
        Arc(&'a ArcTrack),
        Pad(Hull),
    }
    let ends = |i: &Item<'_>| match i {
        Item::Track(t) => vec![t.start, t.end],
        Item::Arc(a) => vec![a.start, a.end],
        Item::Pad(_) => Vec::new(),
    };
    let covers = |i: &Item<'_>, p: Point| match i {
        Item::Track(t) => point_segment_dist_lt(p, Segment::new(t.start, t.end), 2),
        Item::Arc(a) => a.start == p || a.end == p,
        Item::Pad(h) => h.contains_disk(p, 0),
    };
    let disc = v.hull();
    // The net's copper on the via's layers, and whether it touches the via.
    let mut open: Vec<(Item<'_>, LayerSet, bool)> = Vec::new();
    let touches = |hulls: &[Hull]| hulls.iter().any(|h| h.clearance_violated(&disc, 1));
    for t in b.tracks.iter().filter(|t| t.net == v.net && v.layers.contains(t.layer)) {
        open.push((Item::Track(t), LayerSet::single(t.layer), touches(&[t.hull()])));
    }
    for a in b.arcs.iter().filter(|a| a.net == v.net && v.layers.contains(a.layer)) {
        open.push((Item::Arc(a), LayerSet::single(a.layer), touches(&a.hulls())));
    }
    for id in b.pad_ids().filter(|&id| b.pad(id).net == v.net) {
        let hull = b.pad_hull(id);
        let on = b.pad(id).layers.iter().filter(|&l| v.layers.contains(l));
        let on = on.fold(LayerSet::EMPTY, LayerSet::with);
        let touches = !on.is_empty() && touches(std::slice::from_ref(&hull));
        open.push((Item::Pad(hull), on, touches));
    }
    let layers: BTreeSet<LayerId> = open.iter().filter(|i| i.2).flat_map(|i| i.1.iter()).collect();
    let Some(&layer) = layers.first() else { return true };
    if layers.len() > 1 {
        return false;
    }
    open.retain(|i| i.1.contains(layer));
    let Some(first) = open.iter().position(|i| i.2) else { return true };
    let mut joined = vec![open.swap_remove(first).0];
    let mut k = 0;
    while let Some(at) = joined.get(k) {
        let links = |i: &Item<'_>| {
            ends(at).iter().any(|&p| covers(i, p)) || ends(i).iter().any(|&p| covers(at, p))
        };
        let (more, rest): (Vec<_>, Vec<_>) = open.into_iter().partition(|i| links(&i.0));
        open = rest;
        joined.extend(more.into_iter().map(|i| i.0));
        k += 1;
    }
    open.iter().all(|i| !i.2)
}

/// A pad or via of `net` on `layer` covers `p`.
fn anchored_at(b: &Board, net: NetId, layer: LayerId, p: Point) -> bool {
    b.pad_ids().any(|id| {
        let pad = b.pad(id);
        pad.net == net && pad.layers.contains(layer) && b.pad_hull(id).contains_disk(p, 0)
    }) || b.vias.iter().any(|v| {
        v.net == net && v.layers.contains(layer) && v.pos.dist(p) * 2.0 <= v.diameter as f64
    })
}

/// Tracks (`(true, i)`) and arcs (`(false, i)`) of `net` on `layer` other than `me` that
/// touch `p` (an end there, or `p` on a track's centre line).
fn copper_at(
    b: &Board,
    net: NetId,
    layer: LayerId,
    p: Point,
    me: (bool, usize),
) -> Vec<(bool, usize)> {
    let tracks = b.tracks.iter().enumerate().filter(|&(i, t)| {
        me != (true, i)
            && t.net == net
            && t.layer == layer
            && (t.start == p
                || t.end == p
                || ferroute_geom::point_segment_dist_lt(
                    p,
                    ferroute_geom::Segment::new(t.start, t.end),
                    2,
                ))
    });
    let arcs = b.arcs.iter().enumerate().filter(|&(i, a)| {
        me != (false, i) && a.net == net && a.layer == layer && (a.start == p || a.end == p)
    });
    tracks.map(|(i, _)| (true, i)).chain(arcs.map(|(i, _)| (false, i))).collect()
}

/// Pour nets: removes new track chains with a free end that add no connection. The chain
/// runs from its free end through plain bends to a via of its net; it goes when every fill
/// island of the net on its layer that it touches is the island the via already sits in
/// (or it touches none), e.g. a stub that runs on from a plane via into the same plane.
/// Returns the removed length (nm).
fn trim_pour_tails(base: &Board, out: &mut BoardEdit, pours: &BTreeSet<NetId>) -> f64 {
    let mut removed_nm = 0.0;
    loop {
        let mut after = base.clone();
        after.apply(out);
        let n0 = after.tracks.len() - out.new_tracks.len();
        let dead: BTreeSet<usize> = (0..out.new_tracks.len())
            .filter_map(|k| {
                let t = &out.new_tracks[k];
                if !pours.contains(&t.net) {
                    return None;
                }
                [(t.start, t.end), (t.end, t.start)].into_iter().find_map(|(free, other)| {
                    (!anchored_at(&after, t.net, t.layer, free)
                        && copper_at(&after, t.net, t.layer, free, (true, n0 + k)).is_empty())
                    .then(|| pour_tail(&after, n0, k, other))
                    .flatten()
                })
            })
            .flatten()
            .collect();
        if dead.is_empty() {
            break;
        }
        removed_nm +=
            dead.iter().map(|&k| out.new_tracks[k].start.dist(out.new_tracks[k].end)).sum::<f64>();
        let mut k = 0;
        out.new_tracks.retain(|_| {
            k += 1;
            !dead.contains(&(k - 1))
        });
    }
    removed_nm
}

/// Trims what [`trim_dangling`] leaves of nets with a pour, whose fills in `base` and `edit`
/// must be the ones the board ends with: new vias with copper on one layer only and no fill,
/// or in one fill and no other copper, and new track chains with a free end that touch no
/// fill of their net. Such leftovers of re-routed plane drops connect nothing. Returns the
/// trimmed edit, the removed track length (nm) and via count.
#[must_use]
pub fn trim_pour_ends(base: &Board, edit: &BoardEdit) -> (BoardEdit, f64, usize) {
    let pours = pour_nets(base);
    let mut out = edit.clone();
    let mut removed_nm = 0.0;
    loop {
        let mut after = base.clone();
        after.apply(&out);
        let in_fill = |net: NetId, layer: LayerId, h: &Hull| {
            after.zones.iter().filter(|z| z.net == net).any(|z| {
                z.fills
                    .iter()
                    .filter(|f| f.layer == layer)
                    .any(|f| f.polys.iter().any(|poly| poly.hull_violates(h, 1)))
            })
        };
        let n_vias = out.new_vias.len();
        out.new_vias.retain(|v| {
            if !pours.contains(&v.net) || !joins_nothing(&after, v) {
                return true;
            }
            match v.layers.iter().filter(|&l| in_fill(v.net, l, &v.hull())).count() {
                0 => false,
                1 => copper_touches(&after, v),
                _ => true,
            }
        });
        let n0 = after.tracks.len() - out.new_tracks.len();
        // One chain at a time: two that lean on each other must not both go.
        let dead: BTreeSet<usize> = (0..out.new_tracks.len())
            .filter(|&k| pours.contains(&out.new_tracks[k].net))
            .filter_map(|k| {
                let t = &out.new_tracks[k];
                let free = |p: Point| {
                    !anchored_at(&after, t.net, t.layer, p)
                        && copper_at(&after, t.net, t.layer, p, (true, n0 + k)).is_empty()
                };
                let from = if free(t.start) {
                    t.end
                } else if free(t.end) {
                    t.start
                } else {
                    return None;
                };
                Some(free_chain(&after, n0, k, from))
            })
            .filter(|chain| {
                !chain.iter().any(|&j| {
                    let t = &out.new_tracks[j];
                    in_fill(t.net, t.layer, &t.hull())
                })
            })
            .find_map(|chain| idle_part(&after, n0, chain))
            .into_iter()
            .flatten()
            .collect();
        if dead.is_empty() && out.new_vias.len() == n_vias {
            break;
        }
        removed_nm +=
            dead.iter().map(|&k| out.new_tracks[k].start.dist(out.new_tracks[k].end)).sum::<f64>();
        let mut k = 0;
        out.new_tracks.retain(|_| {
            k += 1;
            !dead.contains(&(k - 1))
        });
    }
    let vias = edit.new_vias.len() - out.new_vias.len();
    (out, removed_nm, vias)
}

/// Cuts new tracks with a free end back to the last point where a track, an arc or a via of
/// their net sits on them: what runs on past a junction joins nothing. A tail that touches
/// other copper of its net or lies in one of its fills stays. The fills must be those the
/// board ends with. Returns the edit and the removed length (nm).
#[must_use]
pub fn cut_tails(base: &Board, edit: &BoardEdit) -> (BoardEdit, f64) {
    let mut out = edit.clone();
    let mut removed_nm = 0.0;
    let mut after = base.clone();
    after.apply(&out);
    let n0 = after.tracks.len() - out.new_tracks.len();
    for k in 0..out.new_tracks.len() {
        let t = after.tracks[n0 + k].clone();
        for free in [t.start, t.end] {
            if anchored_at(&after, t.net, t.layer, free)
                || !copper_at(&after, t.net, t.layer, free, (true, n0 + k)).is_empty()
            {
                continue;
            }
            let Some(cut) = last_junction(&after, n0 + k, free) else { break };
            let same = |net: NetId, on: LayerSet| net == t.net && on.contains(t.layer);
            let rest = Track {
                start: if free == t.start { t.end } else { t.start },
                end: cut,
                ..t.clone()
            };
            let (tail, kept) = (Hull::capsule(free, cut, t.width / 2), rest.hull());
            // Whatever the tail alone touches would come off.
            let lost = |h: &Hull| h.clearance_violated(&tail, 1) && !h.clearance_violated(&kept, 1);
            let needed = after.tracks.iter().enumerate().any(|(i, o)| {
                i != n0 + k && same(o.net, LayerSet::single(o.layer)) && lost(&o.hull())
            }) || after
                .arcs
                .iter()
                .any(|a| same(a.net, LayerSet::single(a.layer)) && a.hulls().iter().any(lost))
                || after.vias.iter().any(|v| same(v.net, v.layers) && lost(&v.hull()))
                || after.pad_ids().any(|p| {
                    same(after.pad(p).net, after.pad(p).layers) && lost(&after.pad_hull(p))
                })
                || after.zones.iter().filter(|z| z.net == t.net).any(|z| {
                    let fills = z.fills.iter().filter(|f| f.layer == t.layer);
                    fills.flat_map(|f| &f.polys).any(|poly| poly.hull_violates(&tail, 1))
                });
            if !needed {
                removed_nm += free.dist(cut);
                let new = &mut out.new_tracks[k];
                *(if free == t.start { &mut new.start } else { &mut new.end }) = cut;
                after.tracks[n0 + k] = new.clone();
            }
            break;
        }
    }
    (out, removed_nm)
}

/// The point nearest to the end `free` of track `i` where an end of another track or arc, or
/// the centre of a via, of its net lies exactly on it.
fn last_junction(b: &Board, i: usize, free: Point) -> Option<Point> {
    let t = &b.tracks[i];
    let on = |p: &Point| {
        (t.end - t.start).cross(*p - t.start) == 0
            && t.start.x.min(t.end.x) <= p.x
            && p.x <= t.start.x.max(t.end.x)
            && t.start.y.min(t.end.y) <= p.y
            && p.y <= t.start.y.max(t.end.y)
    };
    let tracks = b.tracks.iter().enumerate();
    let tracks = tracks.filter(|(j, o)| *j != i && o.net == t.net && o.layer == t.layer);
    let arcs = b.arcs.iter().filter(|a| a.net == t.net && a.layer == t.layer);
    let vias = b.vias.iter().filter(|v| v.net == t.net && v.layers.contains(t.layer));
    tracks
        .flat_map(|(_, o)| [o.start, o.end])
        .chain(arcs.flat_map(|a| [a.start, a.end]))
        .chain(vias.map(|v| v.pos))
        .filter(on)
        .min_by_key(|p| (p.x - free.x).abs() + (p.y - free.y).abs())
        .filter(|p| *p != t.start && *p != t.end)
}

/// A track, arc or pad of the via's net touches it.
fn copper_touches(b: &Board, v: &Via) -> bool {
    let disc = v.hull();
    let near = |h: &Hull| h.clearance_violated(&disc, 1);
    let on = |net: NetId, l: LayerId| net == v.net && v.layers.contains(l);
    b.tracks.iter().any(|t| on(t.net, t.layer) && near(&t.hull()))
        || b.arcs.iter().any(|a| on(a.net, a.layer) && a.hulls().iter().any(near))
        || b.pad_ids().any(|id| {
            b.pad(id).layers.iter().any(|l| on(b.pad(id).net, l)) && near(&b.pad_hull(id))
        })
}

/// The part of the free `chain` (see [`free_chain`]), counted from its free end, that joins
/// nothing: copper may lean on a chain by its width alone, where no end or centre line meets.
fn idle_part(after: &Board, n0: usize, mut chain: Vec<usize>) -> Option<Vec<usize>> {
    let first = &after.tracks[n0 + chain[0]];
    let (net, layer) = (first.net, first.layer);
    // The net's copper: tracks (in board order), arcs, vias, pads.
    let mut items: Vec<(Vec<Hull>, LayerSet)> = Vec::new();
    let mut place = BTreeMap::new();
    for (i, t) in after.tracks.iter().enumerate().filter(|(_, t)| t.net == net) {
        place.insert(i, items.len());
        items.push((vec![t.hull()], LayerSet::single(t.layer)));
    }
    let arcs = after.arcs.iter().filter(|a| a.net == net);
    items.extend(arcs.map(|a| (a.hulls().to_vec(), LayerSet::single(a.layer))));
    let vias = after.vias.iter().filter(|v| v.net == net);
    items.extend(vias.map(|v| (vec![v.hull()], v.layers)));
    let pads = after.pad_ids().filter(|&id| after.pad(id).net == net);
    items.extend(pads.map(|id| (vec![after.pad_hull(id)], after.pad(id).layers)));
    let meet = |a: &(Vec<Hull>, LayerSet), b: &(Vec<Hull>, LayerSet)| {
        a.1.0 & b.1.0 != 0 && a.0.iter().any(|h| b.0.iter().any(|g| h.clearance_violated(g, 1)))
    };
    while !chain.is_empty() {
        let own: BTreeSet<usize> = chain.iter().map(|&j| place[&(n0 + j)]).collect();
        let mut leaning: BTreeSet<usize> = (0..items.len())
            .filter(|i| !own.contains(i) && items[*i].1.contains(layer))
            .filter(|&i| own.iter().any(|&k| meet(&items[i], &items[k])))
            .collect();
        // They must hang together without the chain.
        let mut queue: Vec<usize> = leaning.pop_first().into_iter().collect();
        let mut left: BTreeSet<usize> = (0..items.len()).filter(|i| !own.contains(i)).collect();
        while let Some(at) = queue.pop().filter(|_| !leaning.is_empty()) {
            left.remove(&at);
            leaning.remove(&at);
            let next: Vec<usize> =
                left.iter().copied().filter(|&i| meet(&items[at], &items[i])).collect();
            next.iter().for_each(|i| {
                left.remove(i);
            });
            queue.extend(next);
        }
        if leaning.is_empty() {
            return Some(chain);
        }
        chain.pop();
    }
    None
}

/// The new-track chain from the free track `k` on through `cur`, over plain bends, up to a
/// pad, a via, a junction or copper that was there before (indices as in [`pour_tail`]).
fn free_chain(after: &Board, n0: usize, k: usize, mut cur: Point) -> Vec<usize> {
    let (net, layer) = (after.tracks[n0 + k].net, after.tracks[n0 + k].layer);
    let mut chain = vec![k];
    let mut last = k;
    while !anchored_at(after, net, layer, cur) {
        let [(true, i)] = copper_at(after, net, layer, cur, (true, n0 + last))[..] else { break };
        let t = &after.tracks[i];
        let Some(j) = i.checked_sub(n0) else { break };
        if chain.contains(&j) || (t.start != cur && t.end != cur) {
            break;
        }
        cur = if t.start == cur { t.end } else { t.start };
        chain.push(j);
        last = j;
    }
    chain
}

/// The new-track chain (indices into the edit's new tracks; `n0` = index of the first new
/// track on `after`) from track `k` on through `cur` to a via, when removing it adds no
/// connection (see [`trim_pour_tails`]).
fn pour_tail(after: &Board, n0: usize, k: usize, mut cur: Point) -> Option<Vec<usize>> {
    let first = &after.tracks[n0 + k];
    let (net, layer) = (first.net, first.layer);
    let mut chain = vec![k];
    let via = loop {
        if let Some(v) =
            after.vias.iter().find(|v| v.net == net && v.layers.contains(layer) && v.pos == cur)
        {
            break v;
        }
        if anchored_at(after, net, layer, cur) {
            return None;
        }
        let last = *chain.last()?;
        let next = copper_at(after, net, layer, cur, (true, n0 + last));
        let [(true, i)] = next[..] else { return None };
        let j = i.checked_sub(n0)?;
        let t = &after.tracks[i];
        if chain.contains(&j) || (t.start != cur && t.end != cur) {
            return None;
        }
        cur = if t.start == cur { t.end } else { t.start };
        chain.push(j);
    };
    let islands: Vec<&ferroute_geom::Polygon> = after
        .zones
        .iter()
        .filter(|z| z.net == net)
        .flat_map(|z| z.fills.iter().filter(|f| f.layer == layer).flat_map(|f| &f.polys))
        .collect();
    let home = islands.iter().position(|poly| poly.contains(via.pos));
    let touched = islands.iter().enumerate().any(|(i, poly)| {
        Some(i) != home
            && chain.iter().any(|&j| poly.hull_violates(&after.tracks[n0 + j].hull(), 1))
    });
    (!touched).then_some(chain)
}

/// Counts topology defects of the routed copper of `board`.
#[must_use]
pub fn audit(board: &Board) -> Audit {
    audit_with(board, &mut |_, _| {})
}

/// Where the self-overlaps (the first segment's start) and s-jogs (the jog's start) of
/// [`audit`] are, with their nets, in audit order.
pub(crate) fn defect_spots(board: &Board) -> Vec<(Point, NetId)> {
    let mut spots = Vec::new();
    audit_with(board, &mut |at, net| spots.push((at, net)));
    spots
}

/// [`audit`], reporting each self-overlap and s-jog to `spot`.
fn audit_with(board: &Board, spot: &mut dyn FnMut(Point, NetId)) -> Audit {
    let pours = pour_nets(board);
    let mut empty = board.clone();
    empty.tracks.clear();
    let mut by_net: BTreeMap<u32, Vec<Track>> = BTreeMap::new();
    for t in &board.tracks {
        if t.net != NetId::NONE {
            by_net.entry(t.net.0).or_default().push(t.clone());
        }
    }
    let mut out = Audit::default();
    for (net, tracks) in by_net {
        let net = NetId(net);
        let plan = plan_net(&empty, net, &tracks, &[]);
        if !pours.contains(&net) {
            out.self_loops += plan.dropped;
        }
        let mut inc: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
        for (k, p) in plan.pieces.iter().enumerate() {
            inc.entry(p.u).or_default().push(k);
            inc.entry(p.v).or_default().push(k);
        }
        let jogs = s_jogs(board, net, &plan, &inc);
        // Self-overlaps: pieces sharing no node whose copper overlaps. The two neighbours
        // of a counted s-jog overlap when the step is narrower than the track; that step
        // counts once, as the s-jog.
        let steps: BTreeSet<(usize, usize)> = jogs.iter().map(|j| j.sides).collect();
        let hulls: Vec<Hull> = plan.pieces.iter().map(|p| p.track.hull()).collect();
        for (i, a) in plan.pieces.iter().enumerate() {
            for (j, b) in plan.pieces.iter().enumerate().skip(i + 1) {
                if a.track.layer != b.track.layer
                    || a.u == b.u
                    || a.u == b.v
                    || a.v == b.u
                    || a.v == b.v
                    || steps.contains(&(i, j))
                {
                    continue;
                }
                if hulls[i].clearance_violated(&hulls[j], 0) {
                    out.self_overlaps += 1;
                    spot(a.track.start, net);
                }
            }
        }
        for jog in jogs {
            out.s_jogs += 1;
            spot(plan.pieces[jog.piece].track.start, net);
        }
    }
    out
}

/// An s-jog: a short piece between two degree-2 nodes with opposite turns.
struct Jog {
    piece: usize,
    /// The pieces on either side, as an ordered pair of piece indices.
    sides: (usize, usize),
}

/// The s-jogs of one net's planned copper, in piece order.
fn s_jogs(board: &Board, net: NetId, plan: &NetPlan, inc: &BTreeMap<u32, Vec<usize>>) -> Vec<Jog> {
    let rule = board.rules.class_of(board, net);
    let short = 2 * (rule.track_width + rule.clearance);
    let mut out = Vec::new();
    for (k, p) in plan.pieces.iter().enumerate() {
        let (bu, bv) = (&inc[&p.u], &inc[&p.v]);
        if bu.len() != 2 || bv.len() != 2 || plan.anchor[p.u as usize] || plan.anchor[p.v as usize]
        {
            continue;
        }
        #[allow(clippy::cast_possible_truncation)]
        if p.track.start.dist(p.track.end) >= short as f64 {
            continue;
        }
        let other = |n: u32| {
            inc[&n].iter().copied().find(|&o| plan.pieces[o].u != p.u || plan.pieces[o].v != p.v)
        };
        let (Some(ka), Some(kb)) = (other(p.u), other(p.v)) else { continue };
        let (a, b) = (&plan.pieces[ka].track, &plan.pieces[kb].track);
        let dir = |t: &Track, from: Point| {
            if t.start == from { t.end - t.start } else { t.start - t.end }
        };
        let (da, db) = (dir(a, p.track.start), dir(b, p.track.end));
        let mid = p.track.end - p.track.start;
        // Turn at B: from -da (incoming) to mid; turn at C: from mid to db.
        let (t1, t2) = ((-da).cross(mid).signum(), mid.cross(db).signum());
        if t1 != 0 && t2 != 0 && t1 != t2 {
            out.push(Jog { piece: k, sides: (ka.min(kb), ka.max(kb)) });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::Origin;
    use ferroute_board::builder::{BoardBuilder, mm};

    const W: i64 = 250_000;

    #[test]
    fn dead_end_copper_is_trimmed_and_connections_stay() {
        use ferroute_board::builder::pt10;
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N");
        b.smd2("R1", pt10(100, 100), 0.0, n, NetId::NONE);
        b.smd2("R2", pt10(200, 100), 0.0, n, NetId::NONE);
        let board = b.build();
        let pads: Vec<_> = board.pad_ids().filter(|&p| board.pad(p).net == n).collect();
        let (a, c) = (board.pad_position(pads[0]), board.pad_position(pads[1]));
        let t = |s: Point, e: Point| Track {
            start: s,
            end: e,
            width: 150_000,
            layer: LayerId(0),
            net: n,
            locked: false,
            origin: Origin::Routed,
        };
        let p = |dx: i64, dy: i64| Point::new(a.x + dx, a.y + dy);
        let edit = BoardEdit {
            new_tracks: vec![
                // The connection R1.1 -> R2.1 (two segments): kept.
                t(a, p(0, -mm(3))),
                t(p(0, -mm(3)), Point::new(c.x, a.y - mm(3))),
                t(Point::new(c.x, a.y - mm(3)), c),
                // A hairpin leaving R1.1 downwards and ending nowhere: dropped.
                t(a, p(0, mm(2))),
                t(p(0, mm(2)), p(27_000 + 150_000, mm(2))),
                t(p(27_000 + 150_000, mm(2)), p(27_000 + 150_000, 900_000)),
            ],
            ..BoardEdit::default()
        };
        let (out, removed, vias) = trim_dangling(&board, &edit);
        assert_eq!(out.new_tracks, edit.new_tracks[..3].to_vec());
        assert!(removed > 2_000_000.0, "{removed}");
        assert_eq!(vias, 0);
        // Idempotent.
        assert_eq!(trim_dangling(&board, &out).0, out);
    }

    /// A track that runs on past the last junction on it ends there; one whose tail reaches
    /// copper by its width alone keeps it.
    #[test]
    fn a_track_ends_at_its_last_junction() {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N");
        b.smd2("R1", p(10.0, 10.0), 0.0, n, NetId::NONE);
        b.smd2("R2", p(20.0, 5.0), 0.0, n, NetId::NONE);
        let board = b.build();
        let pads: Vec<_> = board.pad_ids().filter(|&q| board.pad(q).net == n).collect();
        let (a, c) = (board.pad_position(pads[0]), board.pad_position(pads[1]));
        let (t, end) = (Point::new(c.x, a.y), Point::new(c.x + mm(2), a.y));
        let mut tracks = trk(n, 0, &[a, end]);
        tracks.extend(trk(n, 0, &[t, c]));
        let edit = BoardEdit { new_tracks: tracks, ..BoardEdit::default() };
        let (out, cut) = cut_tails(&board, &edit);
        assert_eq!((out.new_tracks[0].start, out.new_tracks[0].end), (a, t));
        assert_eq!(out.new_tracks[1], edit.new_tracks[1]);
        assert!((cut - 2e6).abs() < 1.0);
        assert_eq!(cut_tails(&board, &out), (out.clone(), 0.0));

        let mut lean = edit;
        let beside = Point::new(end.x, end.y + W / 2);
        lean.new_tracks.extend(trk(n, 0, &[beside, Point::new(beside.x, beside.y + mm(3))]));
        assert_eq!(cut_tails(&board, &lean).0, lean);
    }

    /// A via with copper on one layer only joins nothing: it goes, a stub that leads only
    /// there goes with it, and a trace that runs through it stays.
    #[test]
    fn a_via_with_copper_on_one_layer_is_a_dead_end() {
        use ferroute_board::{LayerSet, Via, ViaKind};
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N");
        b.smd2("R1", p(10.0, 10.0), 0.0, n, NetId::NONE);
        b.smd2("R2", p(20.0, 10.0), 0.0, n, NetId::NONE);
        let board = b.build();
        let pads: Vec<_> = board.pad_ids().filter(|&q| board.pad(q).net == n).collect();
        let (a, c) = (board.pad_position(pads[0]), board.pad_position(pads[1]));
        let at = |dx: i64, dy: i64| Point::new(a.x + dx, a.y + dy);
        let t = |s: Point, e: Point, layer: u8| Track {
            start: s,
            end: e,
            width: 150_000,
            layer: LayerId(layer),
            net: n,
            locked: false,
            origin: Origin::Routed,
        };
        let v = |pos: Point| Via {
            pos,
            diameter: 600_000,
            drill: 300_000,
            layers: LayerSet::all(2),
            net: n,
            locked: false,
            origin: Origin::Routed,
            kind: ViaKind::default(),
            rings: ferroute_board::Rings::Every,
        };
        let far = Point::new(c.x, a.y - mm(3));
        let edit = BoardEdit {
            new_tracks: vec![
                // The connection: over two vias on the other layer.
                t(a, at(0, -mm(3)), 0),
                t(at(0, -mm(3)), at(mm(2), -mm(3)), 1),
                t(at(mm(2), -mm(3)), at(mm(4), -mm(3)), 0),
                t(at(mm(4), -mm(3)), far, 0),
                t(far, c, 0),
                // A stub to a via that leads nowhere, with a bend inside the via's copper.
                t(a, at(0, mm(2)), 0),
                t(at(0, mm(2)), at(200_000, mm(2)), 0),
            ],
            new_vias: vec![
                v(at(0, -mm(3))),
                v(at(mm(2), -mm(3))),
                v(at(mm(4), -mm(3))),
                v(at(200_000, mm(2))),
            ],
            ..BoardEdit::default()
        };
        let (out, _, vias) = trim_dangling(&board, &edit);
        assert_eq!(out.new_tracks, edit.new_tracks[..5].to_vec());
        assert_eq!(out.new_vias, edit.new_vias[..2].to_vec());
        assert_eq!(vias, 2);
        assert_eq!(trim_dangling(&board, &out).0, out);

        // A dead via beside the pad, whose trace reaches the pad outside the via's copper.
        let beside = BoardEdit {
            new_tracks: vec![
                t(a, at(0, mm(1)), 0),
                t(at(0, mm(1)), at(740_000, mm(1)), 0),
                t(at(740_000, mm(1)), at(740_000, 0), 0),
                t(at(740_000, 0), at(740_000, -mm(1)), 0),
                t(at(740_000, -mm(1)), at(mm(10), -mm(1)), 0),
                t(at(mm(10), -mm(1)), c, 0),
            ],
            new_vias: vec![v(at(740_000, 0))],
            ..BoardEdit::default()
        };
        let edge = board.pad_hull(pads[0]);
        assert!(edge.clearance_violated(&beside.new_vias[0].hull(), 1), "{edge:?}");
        let (out, _, vias) = trim_dangling(&board, &beside);
        assert_eq!((out.new_tracks, vias), (beside.new_tracks, 1));

        // Two traces that meet only in the via's copper need it.
        let mut edit = edit;
        edit.new_tracks.truncate(3);
        edit.new_tracks.push(t(at(mm(4), 200_000 - mm(3)), far, 0));
        edit.new_tracks.push(t(far, c, 0));
        edit.new_vias.pop();
        let (out, ..) = trim_dangling(&board, &edit);
        assert_eq!(out, edit);
    }

    #[test]
    fn pour_net_tails_whose_anchor_sits_in_the_same_fill_are_trimmed() {
        use ferroute_board::{IslandRemoval, LayerSet, PadConnection, Via, Zone, ZoneFill};
        use ferroute_geom::{Polygon, Rect};
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let g = b.net("G");
        b.smd2("R1", p(10.0, 10.0), 0.0, g, NetId::NONE);
        let mut board = b.build();
        let rect = |x0: f64, x1: f64| Polygon::from_rect(Rect::new(p(x0, 5.0), p(x1, 15.0)));
        board.zones.push(Zone {
            name: String::new(),
            net: g,
            layers: LayerSet::single(LayerId(1)),
            outline: rect(1.0, 29.0),
            cutouts: Vec::new(),
            // Two islands: the via's (A) and another one (B).
            fills: vec![ZoneFill {
                layer: LayerId(1),
                polys: vec![rect(5.0, 20.0), rect(22.0, 28.0)],
            }],
            clearance: 200_000,
            min_thickness: 200_000,
            priority: 0,
            pad_connection: PadConnection::Solid,
            islands: IslandRemoval::Always,
            yields: false,
            fixed: false,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        });
        let pad = board.pad_ids().find(|&q| board.pad(q).net == g).expect("pad");
        let a = board.pad_position(pad);
        let v = p(13.0, 10.0);
        let mut tracks = trk(g, 0, &[a, Point::new(v.x - mm(1), a.y), v]);
        let inside_a = trk(g, 1, &[v, p(13.0, 12.0), p(15.0, 12.0)]);
        let into_b = trk(g, 1, &[v, p(13.0, 8.0), p(24.0, 8.0)]);
        let nowhere = trk(g, 0, &[v, p(14.0, 9.0)]);
        tracks.extend(inside_a.iter().cloned());
        tracks.extend(into_b.iter().cloned());
        tracks.extend(nowhere.iter().cloned());
        let edit = BoardEdit {
            new_tracks: tracks.clone(),
            new_vias: vec![Via {
                pos: v,
                diameter: 600_000,
                drill: 300_000,
                layers: LayerSet::all(2),
                net: g,
                locked: false,
                origin: Origin::Routed,
                kind: ferroute_board::ViaKind::default(),
                rings: ferroute_board::Rings::Every,
            }],
            ..BoardEdit::default()
        };
        let (out, _, vias) = trim_dangling(&board, &edit);
        // The tail inside the via's own island and the one into nothing go; the tail that
        // joins island B (it connects something) stays, and so does the via.
        let kept: Vec<Track> = tracks[..2].iter().chain(&into_b).cloned().collect();
        assert_eq!(out.new_tracks, kept);
        assert_eq!(vias, 0);
        assert_eq!(trim_dangling(&board, &out).0, out);

        // What a re-routed plane drop leaves: a stub from the pad to where its via was, and a
        // via that only sits in the fill. The drop itself and a via that joins the fill to a
        // track stay.
        let via = |at: Point| Via { pos: at, ..edit.new_vias[0].clone() };
        let stub = trk(g, 0, &[a, p(a.x as f64 / 1e6, 8.5), p(a.x as f64 / 1e6 - 0.5, 8.0)]);
        let with = BoardEdit {
            new_tracks: out.new_tracks.iter().chain(&stub).cloned().collect(),
            new_vias: vec![out.new_vias[0].clone(), via(p(18.0, 13.0))],
            ..BoardEdit::default()
        };
        let (clean, cut_nm, vias) = trim_pour_ends(&board, &with);
        assert_eq!((&clean.new_tracks, &clean.new_vias), (&out.new_tracks, &out.new_vias));
        assert!(cut_nm > 0.0);
        assert_eq!(vias, 1);
        // A stub whose end reaches a fill of its own layer is a connection.
        let mut poured = board.clone();
        poured.zones[0].fills.push(ZoneFill {
            layer: LayerId(0),
            polys: vec![Polygon::from_rect(Rect::new(p(1.0, 6.0), p(12.0, 8.1)))],
        });
        let (kept, ..) = trim_pour_ends(&poured, &with);
        assert_eq!(kept.new_tracks, with.new_tracks);
    }

    /// Two traces may meet by their width alone, the end of neither on the other's centre
    /// line. Such an end joins them and is not free; what runs on past it is.
    #[test]
    fn a_trace_that_meets_another_by_its_width_is_no_dead_end() {
        use ferroute_board::{IslandRemoval, LayerSet, PadConnection, Zone};
        use ferroute_geom::{Polygon, Rect};
        let mut b = BoardBuilder::new(mm(20), mm(20), 1);
        let g = b.net("GND");
        b.smd2("R1", p(4.0, 10.0), 0.0, g, g);
        b.smd2("R2", p(16.0, 10.0), 0.0, g, g);
        let mut board = b.build();
        let far = Rect::new(p(1.0, 1.0), p(3.0, 3.0));
        board.zones.push(Zone {
            name: String::new(),
            net: g,
            layers: LayerSet::single(LayerId(0)),
            outline: Polygon::from_rect(far),
            cutouts: Vec::new(),
            fills: Vec::new(),
            clearance: 200_000,
            min_thickness: 250_000,
            priority: 0,
            pad_connection: PadConnection::Solid,
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: IslandRemoval::Always,
            yields: false,
            fixed: false,
        });
        let pads: Vec<Point> = board.pad_ids().map(|id| board.pad_position(id)).collect();
        let (a, z) = (pads[1], pads[2]);
        let end = Point::new(p(10.0, 0.0).x, a.y);
        let near = Point::new(end.x - W, a.y + W / 2);
        let mut tracks = trk(g, 0, &[a, end]);
        tracks.extend(trk(g, 0, &[near, Point::new(z.x, near.y)]));
        let edit = BoardEdit { new_tracks: tracks.clone(), ..BoardEdit::default() };
        assert_eq!(trim_pour_ends(&board, &edit).0.new_tracks, tracks);
        // A tail on the end of the first one goes, the trace itself stays.
        tracks.extend(trk(g, 0, &[end, p(10.0, 7.0)]));
        let edit = BoardEdit { new_tracks: tracks.clone(), ..BoardEdit::default() };
        assert_eq!(trim_pour_ends(&board, &edit).0.new_tracks, tracks[..2]);
    }

    #[allow(clippy::cast_possible_truncation)]
    fn p(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
    }

    fn trk(net: NetId, layer: u8, pts: &[Point]) -> Vec<Track> {
        pts.windows(2)
            .map(|w| Track {
                start: w[0],
                end: w[1],
                width: W,
                layer: LayerId(layer),
                net,
                locked: false,
                origin: Origin::Routed,
            })
            .collect()
    }

    fn two_pads() -> (Board, NetId, Point, Point) {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N");
        b.smd2("R1", p(4.2, 5.13), 180.0, n, NetId::NONE);
        b.smd2("R2", p(20.8, 5.13), 0.0, n, NetId::NONE);
        (b.build(), n, p(5.0, 5.13), p(20.0, 5.13))
    }

    fn length(t: &[Track]) -> f64 {
        t.iter().map(|t| t.start.dist(t.end)).sum()
    }

    /// The G1 pattern: a ring whose end vertex lies on the interior of a diagonal that
    /// starts at the pad (the ring re-joins its own path).
    fn ring_edit(n: NetId, a: Point, b: Point) -> BoardEdit {
        // The straight run a → b, plus a ring from (6, 5.13) up, right and down to (7, 5.13).
        let mut tracks = Vec::new();
        tracks.extend(trk(n, 0, &[a, p(8.0, 5.13), b]));
        tracks.extend(trk(n, 0, &[p(6.0, 5.13), p(6.0, 6.13), p(7.0, 6.13), p(7.0, 5.13)]));
        BoardEdit { new_tracks: tracks, ..BoardEdit::default() }
    }

    #[test]
    fn closed_loop_is_removed_and_connectivity_kept() {
        let (base, n, a, b) = two_pads();
        let edit = ring_edit(n, a, b);
        let mut before = base.clone();
        before.apply(&edit);
        assert_eq!(audit(&before).self_loops, 1);
        let out = repair(&base, &edit);
        let mut after = base.clone();
        after.apply(&out);
        assert_eq!(audit(&after).self_loops, 0);
        assert!(length(&out.new_tracks) < length(&edit.new_tracks));
        let rep = ferroute_drc::check(
            &after,
            &ferroute_drc::DrcConfig { courtyards: false, ..Default::default() },
        );
        assert_eq!(rep.connectivity.connections_missing, 0);
        assert_eq!(rep.introduced().count(), 0);
        // The direct run survives as one straight track.
        assert_eq!(out.new_tracks.len(), 1, "{:#?}", out.new_tracks);
        assert_eq!(repair(&base, &edit), out, "deterministic");
    }

    #[test]
    fn near_coincident_vertices_close_a_loop() {
        // The ring closes 0.1 µm away from its own vertex (lattice vs pad-centre offset).
        let (base, n, a, b) = two_pads();
        let mut edit = ring_edit(n, a, b);
        let last = edit.new_tracks.len() - 1;
        edit.new_tracks[last].end = Point::new(7_000_000 + 100, 5_130_000);
        let mut before = base.clone();
        before.apply(&edit);
        assert_eq!(audit(&before).self_loops, 1);
        let out = repair(&base, &edit);
        let mut after = base;
        after.apply(&out);
        assert_eq!(audit(&after).self_loops, 0);
    }

    #[test]
    fn tree_nets_are_left_untouched() {
        let (base, n, a, b) = two_pads();
        let mut tracks = trk(n, 0, &[a, p(12.0, 5.13), b]);
        tracks.extend(trk(n, 0, &[p(12.0, 5.13), p(12.0, 8.0)]));
        let edit = BoardEdit { new_tracks: tracks, ..BoardEdit::default() };
        assert_eq!(repair(&base, &edit), edit);
        let mut after = base;
        after.apply(&edit);
        assert_eq!(audit(&after), Audit::default());
    }

    #[test]
    fn s_jog_and_overlap_are_counted() {
        let (base, n, a, b) = two_pads();
        // 0.2 mm S-jog: up 45° (0.1), straight up 0.1... build: a →(8,5.13)→(8.1,5.23)→(8.1,5.33)→(8.2,5.43)? use opposite turns.
        let pts = [
            a,
            p(8.0, 5.13),
            p(8.1, 5.23),
            p(8.1, 5.33),
            p(8.2, 5.43),
            p(12.0, 5.43),
            p(12.3, 5.13),
            b,
        ];
        let edit = BoardEdit { new_tracks: trk(n, 0, &pts), ..BoardEdit::default() };
        let mut after = base;
        after.apply(&edit);
        let au = audit(&after);
        assert_eq!(au.self_loops, 0);
        assert!(au.self_overlaps >= 1 && au.s_jogs >= 1, "{au:?}");
        // One spot per counted defect, on the net, at the jog.
        let spots = defect_spots(&after);
        assert_eq!(spots.len(), au.self_overlaps + au.s_jogs);
        assert!(spots.iter().all(|&(_, net)| net == n));
        assert!(spots.iter().any(|&(at, _)| at.dist(p(8.1, 5.23)) < 1e3), "{spots:?}");
    }

    #[test]
    fn a_sub_width_step_counts_once_as_an_s_jog() {
        let (base, n, a, b) = two_pads();
        // Two 0.05 mm 45° steps between in-line pads: each step's neighbours overlap.
        let pts = [a, p(10.0, 5.13), p(10.05, 5.18), p(15.0, 5.18), p(15.05, 5.13), b];
        let edit = BoardEdit { new_tracks: trk(n, 0, &pts), ..BoardEdit::default() };
        let mut after = base;
        after.apply(&edit);
        let au = audit(&after);
        assert_eq!((au.s_jogs, au.self_overlaps), (2, 0), "{au:?}");
        assert_eq!(defect_spots(&after).len(), 2);
    }

    #[test]
    fn clean_copper_has_no_defect_spots() {
        let (base, n, a, b) = two_pads();
        let edit = BoardEdit { new_tracks: trk(n, 0, &[a, b]), ..BoardEdit::default() };
        let mut after = base;
        after.apply(&edit);
        assert!(defect_spots(&after).is_empty());
    }
}
