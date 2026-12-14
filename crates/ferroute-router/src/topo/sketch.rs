// SPDX-License-Identifier: AGPL-3.0-only
//! Planar topological sketch and its search.
//!
//! A *wire* is one net's path on one layer: a start (a terminal or via vertex), the ordered
//! channel edges it crosses and an end (a vertex, or a T-attach to an own wire). Every
//! channel edge keeps the wires crossing it **in order** (from its first vertex to its
//! second), so the sketch records which side of every obstacle each wire passes and the
//! order of the wires inside every channel.
//!
//! Inside a triangle, every wire is a *chord* between two points of the triangle's
//! boundary cycle (a vertex or a position on a side). Two chords cross exactly when their
//! endpoints interleave on the cycle — a purely combinatorial test. The search only takes
//! chords that cross nothing, so inserting a found path **never crosses** an existing wire
//! of the same layer (INV-TOPO-2): planarity holds by construction.
//!
//! The search is A* over `(layer, edge, gap)` states (a gap is a slot between two wires on
//! an edge), plus vertex states for starts, ends and vias. Costs: Euclidean length between
//! slot positions; per crossed channel `unit · (history + present · overflow)` once the
//! wires there need more room than the gap offers; vias by kind; a via site taken by
//! another net costs `present`. Negotiation ([`Sketch::overflow`]) raises history on
//! overflowing channels and sites, as PathFinder does (INV-COST-1).

use super::tri::{Graph, LayerGraph, NONE, VKind};
use crate::vspan::ViaModel;
use ferroute_board::{NetId, ViaKind};
use ferroute_geom::{Dir8, Point, Rect};
use rustc_hash::FxHashMap;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// How a wire ends.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum End {
    Vertex(u32),
    /// Joins own wire `w` right after the last crossing.
    Attach(u32),
}

/// One net's path on one layer.
#[derive(Clone, Debug)]
pub struct Wire {
    pub net: NetId,
    pub conn: u32,
    pub z: usize,
    pub start: End,
    pub end: End,
    pub edges: Vec<u32>,
    /// `faces[0]` holds the start, `faces[i]` lies after `edges[i - 1]`.
    pub faces: Vec<u32>,
    /// Room the wire takes on a channel (width + clearance, nm).
    pub room: f64,
    pub alive: bool,
}

/// A via of a sketched connection.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SVia {
    pub site: u32,
    pub lo: usize,
    pub hi: usize,
    pub kind: ViaKind,
}

/// A sketched connection: its wires in order and the vias between them.
#[derive(Clone, Debug)]
pub struct Route {
    pub net: NetId,
    pub wires: Vec<u32>,
    pub vias: Vec<SVia>,
    /// Via sites taken (the vias' and a plane end's).
    pub sites: Vec<u32>,
    /// Goal reached: the net's plane on layer `z` (`None` otherwise).
    pub plane: Option<usize>,
    /// Room taken on channels beside wire ends and vias: `(layer, edge, vertex, room)`.
    pub beside: Vec<(usize, u32, u32, f64)>,
}

/// Per-layer sketch state.
#[derive(Clone, Debug, Default)]
struct Layer {
    entries: Vec<Vec<u32>>,
    /// Room taken beside each edge's vertices by wire ends and vias: `(vertex, room, net)`.
    beside: Vec<Vec<(u32, f64, NetId)>>,
    usage: Vec<f64>,
    hist: Vec<f64>,
    zero: Vec<Vec<u32>>,
}

/// Where a search may start.
#[derive(Copy, Clone, Debug)]
pub struct Source {
    pub z: usize,
    pub v: u32,
    /// Leaving direction (pad axis); `None` = any face around the vertex.
    pub heading: Option<Dir8>,
}

/// A vertex goal.
#[derive(Copy, Clone, Debug)]
pub struct Target {
    pub z: usize,
    pub v: u32,
    /// Direction from the vertex into the face the wire must arrive through.
    pub heading: Option<Dir8>,
}

/// One connection search.
#[derive(Clone, Debug)]
pub struct Request {
    pub net: NetId,
    pub conn: u32,
    pub room: f64,
    /// Clearance of the net (channel room left beside the outermost wire).
    pub clearance: f64,
    /// Room a via of the net takes on the channels around it (diameter + clearance).
    pub via_room: f64,
    pub sources: Vec<Source>,
    pub targets: Vec<Target>,
    /// Own wires a branch may attach to.
    pub attach: Vec<u32>,
    /// Via sites whose via reaches the net's own plane, with the plane's layer.
    pub plane_sites: Vec<(u32, usize)>,
    /// Layers the net may use.
    pub layers: Vec<bool>,
    /// Bounding box the search may not leave (inflated connection box).
    pub window: Rect,
}

/// Negotiation and cost parameters.
#[derive(Copy, Clone, Debug)]
pub struct Params {
    pub unit: f64,
    pub via: f64,
    pub pres: f64,
    pub max_pops: usize,
    /// Via sites another net holds are closed (legalisation), not just costly.
    pub hard_sites: bool,
}

/// The sketch of all layers.
#[derive(Clone, Debug)]
pub struct Sketch {
    layers: Vec<Layer>,
    pub wires: Vec<Wire>,
    /// Nets using each via site (sorted).
    pub site_nets: Vec<Vec<NetId>>,
    pub site_hist: Vec<f64>,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
enum Key {
    V(usize, u32),
    E(usize, u32, u32, u32),
}

/// One step of a found path.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Step {
    Start(usize, u32),
    /// Crossing edge `e` at edge-list gap `gap` into face `into`.
    Cross {
        z: usize,
        e: u32,
        gap: u32,
        into: u32,
    },
    /// Reaching vertex `v` (a target or a via site) through face `f`.
    Vertex {
        z: usize,
        v: u32,
        f: u32,
    },
    /// Changing layer at a via site, landing on layer `to`.
    Via {
        via: SVia,
        to: usize,
    },
    /// Joining own wire `w` (after the last crossing).
    Attach(u32),
    /// Ending at a plane site (through face `f`), with a via down to the plane layer
    /// unless the plane is on this layer (`via.lo == via.hi`).
    Plane {
        z: usize,
        v: u32,
        f: u32,
        via: SVia,
    },
}

/// What a popped state expands from: its layer, the faces to look into, and the vertex or
/// `(edge, gap)` it stands on.
type Expansion = (usize, Vec<u32>, Option<u32>, Option<(u32, u32)>);

/// A face as one search sees it: its cycle and the chords of the wires inside it.
struct FaceView {
    cyc: Cycle,
    /// Chords as cycle-position pairs with their wire.
    chords: Vec<(u32, u32, u32)>,
}

/// Cycle positions of one face.
struct Cycle {
    base: [u32; 4],
    n: [u32; 3],
    /// Side `i` runs along its edge's own orientation.
    fwd: [bool; 3],
}

impl Cycle {
    const fn len(&self) -> u32 {
        self.base[3]
    }
    const fn vertex(&self, i: usize) -> u32 {
        self.base[i]
    }
    /// Position of the entry with edge-list index `k` on side `i`.
    const fn entry(&self, i: usize, k: u32) -> u32 {
        let j = if self.fwd[i] { k } else { self.n[i] - 1 - k };
        self.base[i] + 2 * j + 2
    }
    /// Position of side gap `j` (counted along the side).
    const fn gap(&self, i: usize, j: u32) -> u32 {
        self.base[i] + 2 * j + 1
    }
    /// Edge-list gap index of side gap `j` (and back: the map is an involution).
    const fn flip(&self, i: usize, j: u32) -> u32 {
        if self.fwd[i] { j } else { self.n[i] - j }
    }
}

/// Do chords `p`–`q` and `a`–`b` of a cycle of length `len` cross (interleave)?
fn crosses(len: u32, p: u32, q: u32, a: u32, b: u32) -> bool {
    if a == p || a == q || b == p || b == q {
        return false;
    }
    let fwd = |x: u32| (x + len - p) % len;
    let (dq, da, db) = (fwd(q), fwd(a), fwd(b));
    (da < dq) != (db < dq)
}

/// The A* frontier of one search.
struct Frontier {
    steps: Vec<Step>,
    /// Wires the step into each node crosses (soft search only).
    crossed: Vec<Vec<u32>>,
    parent: Vec<u32>,
    g: Vec<f64>,
    at: Vec<(f64, f64)>,
    key: Vec<Option<Key>>,
    best: FxHashMap<Key, f64>,
    heap: BinaryHeap<Reverse<(u64, u64, u32)>>,
    seq: u64,
    goal: Rect,
}

impl Frontier {
    fn h(&self, (x, y): (f64, f64)) -> f64 {
        #[allow(clippy::cast_precision_loss)]
        let dx = (self.goal.min.x as f64 - x).max(x - self.goal.max.x as f64).max(0.0);
        #[allow(clippy::cast_precision_loss)]
        let dy = (self.goal.min.y as f64 - y).max(y - self.goal.max.y as f64).max(0.0);
        ferroute_geom::detmath::hypot(dx, dy)
    }

    fn push(
        &mut self,
        key: Option<Key>,
        parent: u32,
        step: Step,
        g: f64,
        at: (f64, f64),
    ) -> Option<u32> {
        self.push_x(key, parent, step, g, at, Vec::new())
    }

    #[allow(clippy::too_many_arguments)]
    fn push_x(
        &mut self,
        key: Option<Key>,
        parent: u32,
        step: Step,
        g: f64,
        at: (f64, f64),
        crossed: Vec<u32>,
    ) -> Option<u32> {
        if let Some(k) = key {
            if self.best.get(&k).is_some_and(|&b| b <= g) {
                return None;
            }
            self.best.insert(k, g);
        }
        let id = u32::try_from(self.steps.len()).ok()?;
        self.steps.push(step);
        self.crossed.push(crossed);
        self.parent.push(parent);
        self.g.push(g);
        self.at.push(at);
        self.key.push(key);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let f = ((g + self.h(at)) * 16.0) as u64;
        self.heap.push(Reverse((f, self.seq, id)));
        self.seq += 1;
        Some(id)
    }

    fn unwind(&self, mut id: u32) -> (Vec<Step>, Vec<u32>) {
        let mut out = Vec::new();
        let mut crossed: Vec<u32> = Vec::new();
        while id != NONE {
            out.push(self.steps[id as usize]);
            crossed.extend(&self.crossed[id as usize]);
            id = self.parent[id as usize];
        }
        out.reverse();
        crossed.sort_unstable();
        crossed.dedup();
        (out, crossed)
    }
}

/// Room a wire end takes beside its vertex: half its width plus a clearance (`room` is
/// width + clearance).
fn end_room(room: f64, clearance: f64) -> f64 {
    (room - clearance) / 2.0 + clearance
}

fn fpt(p: Point) -> (f64, f64) {
    #[allow(clippy::cast_precision_loss)]
    (p.x as f64, p.y as f64)
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    ferroute_geom::detmath::hypot(a.0 - b.0, a.1 - b.1)
}

impl Sketch {
    #[must_use]
    pub fn new(g: &Graph) -> Self {
        let layers = g
            .layers
            .iter()
            .map(|lg| Layer {
                entries: vec![Vec::new(); lg.edges.len()],
                beside: vec![Vec::new(); lg.edges.len()],
                usage: vec![0.0; lg.edges.len()],
                hist: vec![0.0; lg.edges.len()],
                zero: vec![Vec::new(); lg.faces.len()],
            })
            .collect();
        Self {
            layers,
            wires: Vec::new(),
            site_nets: vec![Vec::new(); g.sites.len()],
            site_hist: vec![0.0; g.sites.len()],
        }
    }

    /// Room of edge `e` of layer `z` for wires: the gap between its end cores, except that a
    /// via site nobody uses is only a point (no limit at all), and a used one holds a via.
    #[must_use]
    pub fn gap_of(&self, g: &Graph, z: usize, e: u32) -> f64 {
        let lg = &g.layers[z];
        let ed = &lg.edges[e as usize];
        let mut gap = ed.gap;
        for &v in &ed.v {
            if let VKind::Site(s) = lg.verts[v as usize].kind {
                if self.site_nets[s as usize].is_empty() {
                    return f64::INFINITY;
                }
                gap -= g.via_radius;
            }
        }
        gap
    }

    /// Wires crossing edge `e` of layer `z`, in order from the edge's first vertex.
    #[must_use]
    pub fn entries(&self, z: usize, e: u32) -> &[u32] {
        &self.layers[z].entries[e as usize]
    }

    fn cycle(&self, lg: &LayerGraph, z: usize, f: u32) -> Cycle {
        let face = &lg.faces[f as usize];
        let mut base = [0u32; 4];
        let mut n = [0u32; 3];
        let mut fwd = [true; 3];
        for i in 0..3 {
            let e = face.e[i] as usize;
            n[i] = u32::try_from(self.layers[z].entries[e].len()).unwrap_or(0);
            fwd[i] = lg.edges[e].v[0] == face.v[i];
            base[i + 1] = base[i] + 2 * n[i] + 2;
        }
        Cycle { base, n, fwd }
    }

    /// Cycle position in face `f` of wire `w`'s element `m`: its start (`m = -1`), its
    /// crossing of `edges[m]`, or its end (`m = edges.len()`).
    fn elem_pos(&self, lg: &LayerGraph, cyc: &Cycle, f: u32, w: u32, m: isize) -> Option<u32> {
        let wire = &self.wires[w as usize];
        let face = &lg.faces[f as usize];
        let vpos = |v: u32| face.v.iter().position(|&x| x == v).map(|i| cyc.vertex(i));
        let n = isize::try_from(wire.edges.len()).ok()?;
        if m < 0 || m >= n {
            let end = if m < 0 { wire.start } else { wire.end };
            return match end {
                End::Vertex(v) => vpos(v),
                End::Attach(_) => None,
            };
        }
        let e = wire.edges[usize::try_from(m).ok()?];
        let i = face.e.iter().position(|&x| x == e)?;
        let k = self.layers[wire.z].entries[e as usize].iter().position(|&x| x == w)?;
        Some(cyc.entry(i, u32::try_from(k).ok()?))
    }

    /// Existing chords of face `f` as cycle-position pairs.
    fn chords(&self, lg: &LayerGraph, z: usize, f: u32, cyc: &Cycle) -> Vec<(u32, u32, u32)> {
        let face = &lg.faces[f as usize];
        let mut out = Vec::new();
        let mut seen: Vec<u32> = Vec::new();
        let mut add = |w: u32, out: &mut Vec<(u32, u32, u32)>| {
            if seen.contains(&w) {
                return;
            }
            seen.push(w);
            let wire = &self.wires[w as usize];
            for (fi, &wf) in wire.faces.iter().enumerate() {
                if wf != f {
                    continue;
                }
                let fi = isize::try_from(fi).unwrap_or(0);
                if let (Some(a), Some(b)) =
                    (self.elem_pos(lg, cyc, f, w, fi - 1), self.elem_pos(lg, cyc, f, w, fi))
                {
                    out.push((a, b, w));
                }
            }
        };
        for &e in &face.e {
            for &w in &self.layers[z].entries[e as usize] {
                add(w, &mut out);
            }
        }
        for &w in &self.layers[z].zero[f as usize] {
            add(w, &mut out);
        }
        out
    }

    /// Wires whose chords the chord `p`–`q` would cross.
    fn blockers(chords: &[(u32, u32, u32)], len: u32, p: u32, q: u32) -> Vec<u32> {
        let mut v: Vec<u32> =
            chords.iter().filter(|&&(a, b, _)| crosses(len, p, q, a, b)).map(|c| c.2).collect();
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Cost of crossing (and so ripping up) `wires`, or `None` when one may not be crossed
    /// (own net, or a net whose rip-up budget is spent).
    fn rip_cost(&self, wires: &[u32], net: NetId, rip: Option<&[f64]>) -> Option<f64> {
        if wires.is_empty() {
            return Some(0.0);
        }
        let rip = rip?;
        let mut nets: Vec<NetId> = wires.iter().map(|&w| self.wires[w as usize].net).collect();
        nets.sort_unstable();
        nets.dedup();
        let mut c = 0.0;
        for n in nets {
            let k = rip.get(n.idx()).copied().unwrap_or(f64::INFINITY);
            if n == net || !k.is_finite() {
                return None;
            }
            c += k;
        }
        Some(c)
    }

    /// Where a new wire would cross edge `e` at edge-list gap `gap`: the point of its free
    /// slot (room of the wires and ends on either side kept) nearest the line from `from`
    /// towards `toward` — a taut estimate, so the search compares near-final lengths.
    #[allow(clippy::too_many_arguments)]
    fn gap_point(
        &self,
        lg: &LayerGraph,
        z: usize,
        e: u32,
        gap: u32,
        req: &Request,
        from: (f64, f64),
        toward: (f64, f64),
    ) -> (f64, f64) {
        let ed = &lg.edges[e as usize];
        let l = &self.layers[z];
        let list = &l.entries[e as usize];
        let g = (gap as usize).min(list.len());
        let room = |w: &u32| self.wires[*w as usize].room;
        let mut before: f64 = list[..g].iter().map(room).sum();
        let mut after: f64 = list[g..].iter().map(room).sum();
        for &(v, r, _) in &l.beside[e as usize] {
            if v == ed.v[0] {
                before += r;
            } else {
                after += r;
            }
        }
        let (a, b) = (fpt(lg.at(ed.v[0])), fpt(lg.at(ed.v[1])));
        let len = dist(a, b).max(1.0);
        let half = (req.room - req.clearance) / 2.0;
        let mut lo = req.clearance + before + half;
        let mut hi = len - (req.clearance + after + half);
        if lo > hi {
            let m = ((lo + hi) / 2.0).clamp(0.0, len);
            (lo, hi) = (m, m);
        }
        let d = (b.0 - a.0, b.1 - a.1);
        let r = (toward.0 - from.0, toward.1 - from.1);
        let cr = d.0 * r.1 - d.1 * r.0;
        let s = if cr.abs() > 1e-9 {
            // a + s·d on the line from + u·r.
            let w = (from.0 - a.0, from.1 - a.1);
            (w.0 * r.1 - w.1 * r.0) / cr
        } else {
            ((from.0 - a.0) * d.0 + (from.1 - a.1) * d.1) / (len * len)
        };
        let t = (s * len).clamp(lo, hi) / len;
        (a.0 + d.0 * t, a.1 + d.1 * t)
    }

    /// Penalty for one more wire on edge `e` of layer `z` (`None`: closed or too narrow).
    fn cross_cost(&self, g: &Graph, z: usize, e: u32, req: &Request, p: &Params) -> Option<f64> {
        let ed = &g.layers[z].edges[e as usize];
        if !ed.open.admits(req.net) {
            return None;
        }
        let avail = self.gap_of(g, z, e) - req.clearance;
        if avail < req.room {
            return None;
        }
        let l = &self.layers[z];
        let over = ((l.usage[e as usize] + req.room - avail) / req.room).max(0.0);
        Some(p.unit * (l.hist[e as usize] + p.pres * over))
    }

    /// Penalty for the room a wire end at vertex `v` takes beside it in face `f`.
    fn beside_cost(&self, g: &Graph, z: usize, f: u32, v: u32, req: &Request, p: &Params) -> f64 {
        let lg = &g.layers[z];
        let mut c = 0.0;
        for &e in &lg.faces[f as usize].e {
            let ed = &lg.edges[e as usize];
            if !ed.v.contains(&v) || !ed.open.admits(req.net) || ed.gap <= 0.0 {
                continue;
            }
            let l = &self.layers[z];
            let avail = self.gap_of(g, z, e) - req.clearance;
            let mine = end_room(req.room, req.clearance);
            let over = ((l.usage[e as usize] + mine - avail) / req.room).max(0.0);
            c += p.unit * (l.hist[e as usize] + p.pres * over);
        }
        c
    }

    /// Searches a route for `req`; returns the steps and their cost.
    #[must_use]
    #[allow(clippy::too_many_lines)]
    pub fn search(
        &self,
        g: &Graph,
        vm: &ViaModel,
        req: &Request,
        p: &Params,
    ) -> Option<(Vec<Step>, f64)> {
        self.search_soft(g, vm, req, p, None).map(|(s, c, _)| (s, c))
    }

    /// [`Sketch::search`] that may cross wires of other nets at `rip[net]` each (they must
    /// then be ripped up before the route is committed); returns the wires crossed.
    #[must_use]
    #[allow(clippy::too_many_lines)]
    pub fn search_soft(
        &self,
        g: &Graph,
        vm: &ViaModel,
        req: &Request,
        p: &Params,
        rip: Option<&[f64]>,
    ) -> Option<(Vec<Step>, f64, Vec<u32>)> {
        let nl = g.layers.len();
        let mut goal_pts: Vec<Point> = req
            .targets
            .iter()
            .map(|t| g.layers[t.z].at(t.v))
            .chain(req.plane_sites.iter().map(|&(s, _)| g.sites[s as usize].at))
            .collect();
        for &w in &req.attach {
            let wire = &self.wires[w as usize];
            let lg = &g.layers[wire.z];
            for &e in &wire.edges {
                let ed = &lg.edges[e as usize];
                goal_pts.push(lg.at(ed.v[0]));
                goal_pts.push(lg.at(ed.v[1]));
            }
            for end in [wire.start, wire.end] {
                if let End::Vertex(v) = end {
                    goal_pts.push(lg.at(v));
                }
            }
        }
        let mut fr = Frontier {
            steps: Vec::new(),
            crossed: Vec::new(),
            parent: Vec::new(),
            g: Vec::new(),
            at: Vec::new(),
            key: Vec::new(),
            best: FxHashMap::default(),
            heap: BinaryHeap::new(),
            seq: 0,
            goal: Rect::from_points(&goal_pts)?,
        };
        let goal_c = {
            let r = fr.goal;
            #[allow(clippy::cast_precision_loss)]
            (((r.min.x + r.max.x) / 2) as f64, ((r.min.y + r.max.y) / 2) as f64)
        };
        let is_target = |z: usize, v: u32, f: u32, lg: &LayerGraph| {
            req.targets.iter().any(|t| {
                t.z == z
                    && t.v == v
                    && t.heading.is_none_or(|hd| lg.faces_along(v, hd).contains(&f))
            })
        };
        for s in &req.sources {
            fr.push(None, NONE, Step::Start(s.z, s.v), 0.0, fpt(g.layers[s.z].at(s.v)));
        }
        // A face's cycle and chords do not change during a search, and its faces are
        // expanded again from every slot they are entered at. Looked up only.
        let mut faces_seen: FxHashMap<(usize, u32), FaceView> = FxHashMap::default();
        let mut pops = 0usize;
        while let Some(Reverse((_, _, id))) = fr.heap.pop() {
            pops += 1;
            if pops > p.max_pops {
                return None;
            }
            let (gcur, at) = (fr.g[id as usize], fr.at[id as usize]);
            if fr.key[id as usize].is_some_and(|k| fr.best.get(&k).is_some_and(|&b| b < gcur)) {
                continue;
            }
            let step = fr.steps[id as usize];
            let (z, faces, from_vertex, from_gap): Expansion = match step {
                Step::Attach(_) | Step::Plane { .. } => {
                    let (st, x) = fr.unwind(id);
                    return Some((st, gcur, x));
                }
                Step::Vertex { z, v, f } => {
                    let lg = &g.layers[z];
                    if is_target(z, v, f, lg) {
                        let (st, x) = fr.unwind(id);
                        return Some((st, gcur, x));
                    }
                    // A via site: change layer here.
                    let VKind::Site(s) = lg.verts[v as usize].kind else { continue };
                    let site = &g.sites[s as usize];
                    #[allow(clippy::cast_precision_loss)]
                    let others =
                        self.site_nets[s as usize].iter().filter(|&&n| n != req.net).count() as f64;
                    if p.hard_sites && others > 0.0 {
                        continue;
                    }
                    let taken = p.unit * (self.site_hist[s as usize] + p.pres * others * 4.0);
                    let all_free = (0..nl).all(|k| site.free.contains(g.layers[k].layer));
                    for to in 0..nl {
                        if to == z || !req.layers[to] || g.layers[to].site_vert[s as usize] == NONE
                        {
                            continue;
                        }
                        let (lo, hi) = (z.min(to), z.max(to));
                        let span_free = (lo..=hi).all(|k| site.free.contains(g.layers[k].layer));
                        let mut opts: Vec<(ViaKind, usize, usize)> = Vec::new();
                        if vm.policy.through && all_free {
                            opts.push((ViaKind::Through, 0, nl - 1));
                        }
                        if span_free
                            && let Some(k) = vm.span_kind(
                                u32::try_from(lo).unwrap_or(0),
                                u32::try_from(hi).unwrap_or(0),
                            )
                        {
                            opts.push((k, lo, hi));
                        }
                        for (kind, a, b) in opts {
                            let cost = p.via * f64::from(vm.factor(kind)) + taken;
                            let v2 = g.layers[to].site_vert[s as usize];
                            let via = SVia { site: s, lo: a, hi: b, kind };
                            fr.push(
                                Some(Key::V(to, v2)),
                                id,
                                Step::Via { via, to },
                                gcur + cost,
                                at,
                            );
                        }
                    }
                    continue;
                }
                Step::Start(z, v) => {
                    let lg = &g.layers[z];
                    let heading =
                        req.sources.iter().find(|s| s.z == z && s.v == v).and_then(|s| s.heading);
                    let faces = heading
                        .map_or_else(|| lg.vfaces[v as usize].clone(), |d| lg.faces_along(v, d));
                    (z, faces, Some(v), None)
                }
                Step::Via { via, to } => {
                    let lg = &g.layers[to];
                    let v = lg.site_vert[via.site as usize];
                    (to, lg.vfaces[v as usize].clone(), Some(v), None)
                }
                Step::Cross { z, e, gap, into } => (z, vec![into], None, Some((e, gap))),
            };
            let lg = &g.layers[z];
            for f in faces {
                let face = &lg.faces[f as usize];
                let FaceView { cyc, chords } = &*faces_seen.entry((z, f)).or_insert_with(|| {
                    let cyc = self.cycle(lg, z, f);
                    let chords = self.chords(lg, z, f, &cyc);
                    FaceView { cyc, chords }
                });
                let (p0, entry_side) = match (from_vertex, from_gap) {
                    (Some(v), _) => match face.v.iter().position(|&x| x == v) {
                        Some(i) => (cyc.vertex(i), None),
                        None => continue,
                    },
                    (None, Some((e, gap))) => match lg.side(f, e) {
                        Some(i) => (cyc.gap(i, cyc.flip(i, gap)), Some(i)),
                        None => continue,
                    },
                    (None, None) => continue,
                };
                // Leaving a vertex takes room beside it in this face, like ending there.
                let gcur = gcur + from_vertex.map_or(0.0, |v| self.beside_cost(g, z, f, v, req, p));
                // Chords to the face's vertices: targets, plane sites, via sites.
                for (i, &v) in face.v.iter().enumerate() {
                    let q = cyc.vertex(i);
                    if q == p0 {
                        continue;
                    }
                    let blk = Self::blockers(chords, cyc.len(), p0, q);
                    let Some(rc) = self.rip_cost(&blk, req.net, rip) else { continue };
                    let vat = fpt(lg.at(v));
                    let gn = gcur + dist(at, vat) + self.beside_cost(g, z, f, v, req, p) + rc;
                    if is_target(z, v, f, lg) {
                        fr.push_x(Some(Key::V(z, v)), id, Step::Vertex { z, v, f }, gn, vat, blk);
                        continue;
                    }
                    if !blk.is_empty() {
                        // Only goals may be reached across other wires.
                        continue;
                    }
                    let VKind::Site(s) = lg.verts[v as usize].kind else { continue };
                    if let Some(&(_, zp)) = req.plane_sites.iter().find(|&&(ps, _)| ps == s) {
                        let site = &g.sites[s as usize];
                        let (lo, hi) = (z.min(zp), z.max(zp));
                        // Free on every layer the via spans; on the plane's own layer the
                        // site lies inside the net's fill (that is what makes it a plane site).
                        let free = |a: usize, b: usize| {
                            (a..=b).all(|k| k == zp || site.free.contains(g.layers[k].layer))
                        };
                        // The drop's via, like a layer change: through when every layer is
                        // free there, else a span via the model allows.
                        let drop = if lo == hi {
                            Some((zp, zp, ViaKind::Through, 0.0))
                        } else if vm.policy.through && free(0, nl - 1) {
                            Some((0, nl - 1, ViaKind::Through, p.via))
                        } else if free(lo, hi) {
                            vm.span_kind(
                                u32::try_from(lo).unwrap_or(0),
                                u32::try_from(hi).unwrap_or(0),
                            )
                            .map(|k| (lo, hi, k, p.via * f64::from(vm.factor(k))))
                        } else {
                            None
                        };
                        if let Some((a, b, kind, cost)) = drop.filter(|_| {
                            !(p.hard_sites
                                && self.site_nets[s as usize].iter().any(|&n| n != req.net))
                        }) {
                            // The site is taken like a via's (other nets there, history).
                            #[allow(clippy::cast_precision_loss)]
                            let others = self.site_nets[s as usize]
                                .iter()
                                .filter(|&&n| n != req.net)
                                .count() as f64;
                            let taken =
                                p.unit * (self.site_hist[s as usize] + p.pres * others * 4.0);
                            let via = SVia { site: s, lo: a, hi: b, kind };
                            fr.push(None, id, Step::Plane { z, v, f, via }, gn + cost + taken, vat);
                        }
                    }
                    if req.layers.iter().filter(|&&b| b).count() > 1 {
                        fr.push(Some(Key::V(z, v)), id, Step::Vertex { z, v, f }, gn, vat);
                    }
                }
                // Crossings of the other sides, at the one slot that crosses nothing.
                for i in 0..3 {
                    if Some(i) == entry_side {
                        continue;
                    }
                    let e = face.e[i];
                    let Some(cc) = self.cross_cost(g, z, e, req, p) else { continue };
                    let into = lg.across(e, f);
                    if into == NONE {
                        continue;
                    }
                    // The slot that crosses nothing; failing that (soft search), the one that
                    // crosses the fewest other wires.
                    let mut pick: Option<(u32, Vec<u32>)> = None;
                    for j in 0..=cyc.n[i] {
                        let blk = Self::blockers(chords, cyc.len(), p0, cyc.gap(i, j));
                        if blk.is_empty() {
                            pick = Some((j, blk));
                            break;
                        }
                        if rip.is_some() && pick.as_ref().is_none_or(|(_, b)| blk.len() < b.len()) {
                            pick = Some((j, blk));
                        }
                    }
                    let Some((j, blk)) = pick else { continue };
                    let Some(rc) = self.rip_cost(&blk, req.net, rip) else { continue };
                    let gap = cyc.flip(i, j);
                    let gp = self.gap_point(lg, z, e, gap, req, at, goal_c);
                    #[allow(clippy::cast_possible_truncation)]
                    if !req.window.contains(Point::new(gp.0 as i64, gp.1 as i64)) {
                        continue;
                    }
                    let gn = gcur + dist(at, gp) + cc + rc;
                    let crossing = !blk.is_empty();
                    let Some(cid) = fr.push_x(
                        Some(Key::E(z, e, gap, into)),
                        id,
                        Step::Cross { z, e, gap, into },
                        gn,
                        gp,
                        blk,
                    ) else {
                        continue;
                    };
                    if crossing {
                        // A crossing path is only a plan for which wires to rip: no attach.
                        continue;
                    }
                    // Attach: an own wire right beside this slot.
                    let list = &self.layers[z].entries[e as usize];
                    for k in [gap.checked_sub(1), Some(gap)].into_iter().flatten() {
                        if let Some(&w) = list.get(k as usize)
                            && req.attach.contains(&w)
                        {
                            fr.push(None, cid, Step::Attach(w), gn, gp);
                        }
                    }
                }
            }
        }
        None
    }

    /// Inserts a found path; returns the route (its wires and vias).
    pub fn commit(&mut self, g: &Graph, req: &Request, steps: &[Step]) -> Route {
        let mut route = Route {
            net: req.net,
            wires: Vec::new(),
            vias: Vec::new(),
            sites: Vec::new(),
            plane: None,
            beside: Vec::new(),
        };
        let mut cur: Option<Wire> = None;
        let mut inserted: Vec<(usize, u32, u32)> = Vec::new();
        let finish =
            |sk: &mut Self, mut w: Wire, end: End, last_face: Option<u32>, route: &mut Route| {
                w.end = end;
                if w.faces.is_empty() {
                    w.faces.push(last_face.unwrap_or(NONE));
                }
                let id = u32::try_from(sk.wires.len()).unwrap_or(NONE);
                let z = w.z;
                if w.edges.is_empty() && w.faces[0] != NONE {
                    sk.layers[z].zero[w.faces[0] as usize].push(id);
                }
                sk.wires.push(w);
                route.wires.push(id);
                id
            };
        let new_wire = |z: usize, v: u32| Wire {
            net: req.net,
            conn: req.conn,
            z,
            start: End::Vertex(v),
            end: End::Vertex(v),
            edges: Vec::new(),
            faces: Vec::new(),
            room: req.room,
            alive: true,
        };
        // Wire ids are assigned at `finish`; crossings are inserted after (needs the id).
        let mut pending: Vec<(usize, u32, u32)> = Vec::new();
        for st in steps {
            match *st {
                Step::Start(z, v) => cur = Some(new_wire(z, v)),
                Step::Cross { z, e, gap, into } => {
                    if let Some(w) = cur.as_mut() {
                        if w.faces.is_empty() {
                            w.faces.push(g.layers[z].across(e, into));
                        }
                        w.edges.push(e);
                        w.faces.push(into);
                        pending.push((z, e, gap));
                    }
                }
                Step::Vertex { z, v, f } => {
                    if let Some(w) = cur.take() {
                        let id = finish(self, w, End::Vertex(v), Some(f), &mut route);
                        self.insert_pending(id, &mut pending, &mut inserted);
                    }
                    let _ = z;
                }
                Step::Via { via, to } => {
                    self.take_site(via.site, req.net);
                    route.sites.push(via.site);
                    route.vias.push(via);
                    let v = g.layers[to].site_vert[via.site as usize];
                    cur = Some(new_wire(to, v));
                }
                Step::Attach(w2) => {
                    if let Some(w) = cur.take() {
                        let last = w.faces.last().copied();
                        let id = finish(self, w, End::Attach(w2), last, &mut route);
                        self.insert_pending(id, &mut pending, &mut inserted);
                    }
                }
                Step::Plane { z, v, f, via } => {
                    if let Some(w) = cur.take() {
                        let id = finish(self, w, End::Vertex(v), Some(f), &mut route);
                        self.insert_pending(id, &mut pending, &mut inserted);
                    }
                    self.take_site(via.site, req.net);
                    route.sites.push(via.site);
                    route.plane = Some(if via.lo == via.hi {
                        z
                    } else if via.lo == z {
                        via.hi
                    } else {
                        via.lo
                    });
                    if via.lo != via.hi {
                        route.vias.push(via);
                    }
                }
            }
        }
        // A wire ending at a vertex takes room on the two sides of its end triangle that
        // meet there: wires passing that vertex share those channels with its copper.
        for &w in &route.wires {
            let wire = &self.wires[w as usize];
            let lg = &g.layers[wire.z];
            let ends =
                [(wire.start, wire.faces.first().copied()), (wire.end, wire.faces.last().copied())];
            for (end, f) in ends {
                let (End::Vertex(v), Some(f)) = (end, f) else { continue };
                if f == NONE {
                    continue;
                }
                // A via's own room covers a wire ending on it.
                if matches!(lg.verts[v as usize].kind, VKind::Site(_)) {
                    continue;
                }
                for &e in &lg.faces[f as usize].e {
                    let ed = &lg.edges[e as usize];
                    if ed.v.contains(&v) && ed.open.admits(req.net) && ed.gap > 0.0 {
                        route.beside.push((wire.z, e, v, end_room(wire.room, req.clearance)));
                    }
                }
            }
        }
        // A via takes its diameter (plus clearance) on every channel around its site.
        for v in &route.vias {
            let site = v.site;
            for (z, lg) in g.layers.iter().enumerate().take(v.hi + 1).skip(v.lo) {
                let vx = lg.site_vert[site as usize];
                if vx == NONE {
                    continue;
                }
                for &f in &lg.vfaces[vx as usize] {
                    for &e in &lg.faces[f as usize].e {
                        let ed = &lg.edges[e as usize];
                        if ed.v.contains(&vx) && ed.open != super::tri::Open::Closed && ed.gap > 0.0
                        {
                            route.beside.push((z, e, vx, req.via_room / 2.0));
                        }
                    }
                }
            }
        }
        route.beside.sort_unstable_by_key(|a| (a.0, a.1, a.2));
        route.beside.dedup_by(|a, b| a.0 == b.0 && a.1 == b.1 && a.2 == b.2);
        for &(z, e, v, room) in &route.beside {
            self.layers[z].usage[e as usize] += room;
            self.layers[z].beside[e as usize].push((v, room, req.net));
        }
        route
    }

    fn insert_pending(
        &mut self,
        id: u32,
        pending: &mut Vec<(usize, u32, u32)>,
        inserted: &mut Vec<(usize, u32, u32)>,
    ) {
        let room = self.wires[id as usize].room;
        for (z, e, gap) in pending.drain(..) {
            let shift = u32::try_from(
                inserted.iter().filter(|&&(z2, e2, k)| z2 == z && e2 == e && k <= gap).count(),
            )
            .unwrap_or(0);
            let k = (gap + shift) as usize;
            let list = &mut self.layers[z].entries[e as usize];
            list.insert(k.min(list.len()), id);
            self.layers[z].usage[e as usize] += room;
            inserted.push((z, e, gap));
        }
    }

    fn take_site(&mut self, s: u32, net: NetId) {
        let v = &mut self.site_nets[s as usize];
        v.push(net);
        v.sort_unstable();
    }

    /// Removes a route from the sketch.
    pub fn rip(&mut self, route: &Route) {
        for &w in &route.wires {
            let wire = &mut self.wires[w as usize];
            if !wire.alive {
                continue;
            }
            wire.alive = false;
            let (z, room) = (wire.z, wire.room);
            let edges = std::mem::take(&mut wire.edges);
            let f0 = wire.faces.first().copied();
            for &e in &edges {
                self.layers[z].entries[e as usize].retain(|&x| x != w);
                self.layers[z].usage[e as usize] -= room;
            }
            if edges.is_empty()
                && let Some(f) = f0
                && f != NONE
            {
                self.layers[z].zero[f as usize].retain(|&x| x != w);
            }
            self.wires[w as usize].edges = edges;
        }
        for &site in &route.sites {
            self.release_site(site, route.net);
        }
        for &(z, e, v, room) in &route.beside {
            self.layers[z].usage[e as usize] -= room;
            let list = &mut self.layers[z].beside[e as usize];
            if let Some(k) = list
                .iter()
                .position(|&(x, r, n)| x == v && n == route.net && (r - room).abs() < 1e-9)
            {
                list.remove(k);
            }
        }
    }

    fn release_site(&mut self, s: u32, net: NetId) {
        let v = &mut self.site_nets[s as usize];
        if let Some(k) = v.iter().position(|&n| n == net) {
            v.remove(k);
        }
    }

    /// Nets that hold a via site another net also holds, except the site's first holder (the
    /// smallest net): rerouted with closed sites, they leave every site to one net.
    #[must_use]
    pub fn site_losers(&self) -> Vec<NetId> {
        let mut out: Vec<NetId> = Vec::new();
        for users in &self.site_nets {
            let mut d = users.clone();
            d.dedup();
            out.extend(d.iter().skip(1).copied());
        }
        out.sort_unstable();
        out.dedup();
        out
    }

    /// Overflow after a negotiation round: raises history on overflowing channels and
    /// shared via sites, returns the total overflow (in wires) and the nets involved.
    pub fn overflow(
        &mut self,
        g: &Graph,
        room_ref: f64,
        clearance_ref: f64,
        hist_fac: f64,
    ) -> (f64, Vec<NetId>) {
        let mut total = 0.0;
        let mut nets: Vec<NetId> = Vec::new();
        for (z, lg) in g.layers.iter().enumerate() {
            for e in 0..lg.edges.len() {
                let used = self.layers[z].usage[e];
                if used <= 0.0 {
                    continue;
                }
                let over = (used
                    - (self.gap_of(g, z, u32::try_from(e).unwrap_or(0)) - clearance_ref))
                    / room_ref;
                let mut users: Vec<NetId> = self.layers[z].entries[e]
                    .iter()
                    .map(|&w| self.wires[w as usize].net)
                    .chain(self.layers[z].beside[e].iter().map(|b| b.2))
                    .collect();
                users.sort_unstable();
                users.dedup();
                // One net alone in a too-narrow gap is a rule of the gap, not a conflict
                // negotiation can resolve.
                if over > 1e-9 && users.len() > 1 {
                    total += over;
                    self.layers[z].hist[e] += hist_fac * over;
                    nets.extend(
                        self.layers[z].entries[e].iter().map(|&w| self.wires[w as usize].net),
                    );
                    nets.extend(self.layers[z].beside[e].iter().map(|b| b.2));
                }
            }
        }
        for (s, users) in self.site_nets.iter().enumerate() {
            let mut d = users.clone();
            d.dedup();
            if d.len() > 1 {
                #[allow(clippy::cast_precision_loss)]
                let over = (d.len() - 1) as f64;
                total += over;
                self.site_hist[s] += hist_fac * over;
                nets.extend(d);
            }
        }
        nets.sort_unstable();
        nets.dedup();
        (total, nets)
    }

    /// The part of edge `e` (layer `z`, from `v[0]`) reserved for wire `w`: distances
    /// `(lo, hi)` from the edge's first vertex between which `w` crosses so that every wire
    /// ordered between it and either end (and the ends' wire stubs and vias) keeps its
    /// room — the rubber band's spokes. `None` when the edge is too short for that order.
    #[must_use]
    pub fn slot(&self, g: &Graph, z: usize, e: u32, w: u32, clearance: f64) -> Option<(f64, f64)> {
        let lg = &g.layers[z];
        let ed = &lg.edges[e as usize];
        let list = &self.layers[z].entries[e as usize];
        let k = list.iter().position(|&x| x == w)?;
        let room = |i: usize| self.wires[list[i] as usize].room;
        let mut before: f64 = (0..k).map(room).sum();
        let mut after: f64 = (k + 1..list.len()).map(room).sum();
        for &(v, r, _) in &self.layers[z].beside[e as usize] {
            if v == ed.v[0] {
                before += r;
            } else {
                after += r;
            }
        }
        let (a, b) = (fpt(lg.at(ed.v[0])), fpt(lg.at(ed.v[1])));
        let len = dist(a, b);
        let me = self.wires[w as usize].room;
        // Half the wire's own room beyond the clearance on each side of its centre-line.
        let half = (me - clearance) / 2.0;
        let lo = clearance + before + half;
        let hi = len - (clearance + after + half);
        (lo <= hi).then_some((lo, hi))
    }

    /// Pairs of wire chords that cross inside some triangle (INV-TOPO-2: always 0).
    #[must_use]
    pub fn crossings(&self, g: &Graph) -> usize {
        let mut n = 0;
        for (z, lg) in g.layers.iter().enumerate() {
            for f in 0..lg.faces.len() {
                let f = u32::try_from(f).unwrap_or(NONE);
                let cyc = self.cycle(lg, z, f);
                let ch = self.chords(lg, z, f, &cyc);
                for (i, &(a, b, _)) in ch.iter().enumerate() {
                    n += ch[i + 1..]
                        .iter()
                        .filter(|&&(c, d, _)| crosses(cyc.len(), a, b, c, d))
                        .count();
                }
            }
        }
        n
    }

    /// Depth of wire `w` on its edges: the smallest number of wires between it and an end
    /// of a channel, maximised over its crossings (outer wires first when realising).
    #[must_use]
    pub fn depth(&self, w: u32) -> usize {
        let wire = &self.wires[w as usize];
        wire.edges
            .iter()
            .filter_map(|&e| {
                let list = &self.layers[wire.z].entries[e as usize];
                let k = list.iter().position(|&x| x == w)?;
                Some(k.min(list.len() - 1 - k))
            })
            .max()
            .unwrap_or(0)
    }
}
