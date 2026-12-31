// SPDX-License-Identifier: AGPL-3.0-only
//! Region-bounded multi-source / multi-target A* on the lattice with PathFinder costs.

use crate::access::Entry;
use crate::grid::{Grid, NodeIdx, forward_slot};
use crate::legality::{ClassLegality, allows};
use crate::plan::Rings;
use crate::ring::Offset;
use ferroute_board::NetId;
use ferroute_geom::Dir8;

/// Cost weights (in units of one orthogonal lattice step).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Costs {
    pub via: f32,
    pub bend45: f32,
    pub bend90: f32,
    /// Extra penalty for turning immediately after a via, so vias sit in line with
    /// straight traces and bends happen elsewhere.
    pub via_turn: f32,
    /// Penalty for using a pad break-out whose outward leg is a short kink.
    pub kink: f32,
    /// Price of an opt-in via inside a pad (which must be filled and capped), in vias.
    pub pad_via: f32,
}

/// Inclusive planar index box `(i0, j0, i1, j1)`.
pub type IBox = (u32, u32, u32, u32);

/// Occupancy of the nets that this one keeps farther from than from the rest
/// ([`crate::plan::Apart`]).
#[derive(Copy, Clone, Debug)]
pub struct ApartView<'a> {
    /// Rings those nets hold against this one, and their copper.
    pub occ: &'a [u16],
    pub nb: &'a [u16],
    /// This net's rings against them (tracks, vias).
    pub k_offs: &'a [(i32, i32)],
    pub rv_offs: &'a [(i32, i32)],
}

/// Read-only search context (shared across parallel searches in a batch).
#[derive(Debug)]
pub struct Ctx<'a> {
    pub grid: &'a Grid,
    pub leg: &'a ClassLegality,
    /// Ring occupancy (nets holding the node in a ring), for tracks and for vias.
    pub occ: &'a [u16],
    pub via_occ: &'a [u16],
    /// Base occupancy: nets with a track or with a via on the node.
    pub nb: &'a [u16],
    pub via_nb: &'a [u16],
    /// Vias per planar node.
    pub hole_nb: &'a [u16],
    /// Per node: conflicting in-use stubs of other nets (stub-vs-stub congestion).
    pub sextra: &'a [u16],
    /// The net's own stub keep-out (nodes / canonical `(min, max)` edges it must avoid).
    pub own_nodes: &'a rustc_hash::FxHashSet<NodeIdx>,
    pub own_edges: &'a rustc_hash::FxHashSet<(NodeIdx, NodeIdx)>,
    /// Nets it keeps farther from. The batched search does without.
    pub apart: &'a [ApartView<'a>],
    pub hist: &'a [f32],
    pub pres_fac: f32,
    pub costs: Costs,
    pub net: NetId,
    pub region: IBox,
    /// What the net's copper reserves, and the nodes round a via that must have no other.
    pub rings: &'a Rings,
    pub holes: &'a [Offset],
    /// Which via kinds exist and what they cost.
    pub vm: &'a crate::vspan::ViaModel,
    /// Pour-continuity costs (`None` = free).
    pub pour: Option<crate::pour::PourView<'a>>,
    /// Per planar node: what a step there pays for the distance to the net's partner in a
    /// `[[loop]]` rule.
    pub near: Option<&'a [f32]>,
    /// Direction prices per grid layer ([`crate::lean`]; empty = all 1).
    pub lean: &'a [crate::lean::DirCosts],
    /// Planar steps between two vias of one path when spans are enabled.
    pub via_gap: u8,
    /// Per lattice layer: cost multiplier of a planar step on it (infinity = the net's
    /// tracks may not use the layer; vias still pass through). Empty = all `1.0`.
    pub layer_mul: &'a [f32],
    /// Weight of the history term (criticality: critical nets pay less congestion).
    pub hist_scale: f32,
    /// The net may not change layers at all (`max_vias = 0` on an uncoupled pair half).
    pub no_via: bool,
    /// Nodes in use by other nets are out of bounds instead of dear.
    pub free_only: bool,
    /// What the rest of the way costs at least, per column of `region` ([`ahead`]); without
    /// it, the way to the box round the targets.
    pub ahead: Option<&'a [f32]>,
}

impl Ctx<'_> {
    /// Planar cost multiplier of lattice layer `l` (`INFINITY` = forbidden).
    #[must_use]
    pub fn layer_factor(&self, l: u32) -> f32 {
        self.layer_mul.get(l as usize).copied().unwrap_or(1.0)
    }
}

/// Chebyshev-ball offsets of radius `r`.
#[must_use]
pub fn ball(r: u32) -> Vec<(i32, i32)> {
    let r = i32::try_from(r).unwrap_or(0);
    let mut v = Vec::with_capacity(((2 * r + 1) * (2 * r + 1)) as usize);
    for dj in -r..=r {
        for di in -r..=r {
            v.push((di, dj));
        }
    }
    v
}

impl Ctx<'_> {
    /// What standing on `n` costs because of other nets, now and in earlier rounds; `None`
    /// where only free nodes will do and `n` is not one.
    ///
    /// A search pays for every node it steps on, so it has to be told what the one it starts
    /// from costs. Without that price, nets that start from the same node, or from break-outs
    /// that exclude each other, never make way: neither sees the conflict.
    #[must_use]
    pub fn standing(&self, n: NodeIdx) -> Option<f32> {
        let (i, j, l) = self.grid.coords(n);
        let cong = Crowd::new(self).track(i, j, l);
        if self.free_only && cong > 0.0 {
            return None;
        }
        let hist = self.hist_scale * self.hist[n as usize];
        Some((1.0 + hist) * (1.0 + self.pres_fac * cong) - 1.0)
    }

    fn edge_ok(&self, a: NodeIdx, b: NodeIdx, d: Dir8) -> bool {
        let st = match forward_slot(d) {
            Some(s) => self.leg.edge_state(a, s),
            None => match forward_slot(d.opposite()) {
                Some(s) => self.leg.edge_state(b, s),
                None => return false,
            },
        };
        allows(st, self.net)
    }
}

fn octile(i: u32, j: u32, t: IBox) -> f32 {
    let dx = t.0.saturating_sub(i).max(i.saturating_sub(t.2));
    let dy = t.1.saturating_sub(j).max(j.saturating_sub(t.3));
    let (lo, hi) = if dx < dy { (dx, dy) } else { (dy, dx) };
    #[allow(clippy::cast_precision_loss)]
    let h = (hi - lo) as f32 + std::f32::consts::SQRT_2 * lo as f32;
    h
}

/// Per column of `region`, the way over open lattice to the nearest of `to` (columns).
#[must_use]
pub fn ahead(region: IBox, to: impl Iterator<Item = (u32, u32)>) -> Vec<f32> {
    let (i0, j0, i1, j1) = region;
    let (w, h) = ((i1 - i0 + 1) as usize, (j1 - j0 + 1) as usize);
    let mut t = vec![f32::INFINITY; w * h];
    for (i, j) in to.filter(|&(i, j)| (i0..=i1).contains(&i) && (j0..=j1).contains(&j)) {
        t[(j - j0) as usize * w + (i - i0) as usize] = 0.0;
    }
    let (side, slant) = (1.0, std::f32::consts::SQRT_2);
    // Two sweeps over the half of the neighbours already seen are exact in open space.
    for y in 0..h {
        for x in 0..w {
            let mut b = t[y * w + x];
            if x > 0 {
                b = b.min(t[y * w + x - 1] + side);
            }
            if y > 0 {
                b = b.min(t[(y - 1) * w + x] + side);
                if x > 0 {
                    b = b.min(t[(y - 1) * w + x - 1] + slant);
                }
                if x + 1 < w {
                    b = b.min(t[(y - 1) * w + x + 1] + slant);
                }
            }
            t[y * w + x] = b;
        }
    }
    for y in (0..h).rev() {
        for x in (0..w).rev() {
            let mut b = t[y * w + x];
            if x + 1 < w {
                b = b.min(t[y * w + x + 1] + side);
            }
            if y + 1 < h {
                b = b.min(t[(y + 1) * w + x] + side);
                if x > 0 {
                    b = b.min(t[(y + 1) * w + x - 1] + slant);
                }
                if x + 1 < w {
                    b = b.min(t[(y + 1) * w + x + 1] + slant);
                }
            }
            t[y * w + x] = b;
        }
    }
    t
}

/// Whether no way over free nodes leads from `sources` to any of `targets`, as far as a look
/// round the targets tells: from there every free step is taken backwards, and `true` means
/// that they ran out before a source was met. `false` where that takes more than `most`
/// nodes. Of the headings only those into the targets count, so `true` is certain. For
/// [`Ctx::free_only`] and boards with through vias only.
#[must_use]
pub fn boxed_in(
    ctx: &Ctx<'_>,
    sources: &[Endpoint],
    targets: impl Iterator<Item = (NodeIdx, Option<Dir8>)>,
    most: usize,
) -> bool {
    if ctx.vm.spans_enabled() {
        return false;
    }
    let g = ctx.grid;
    let (i0, j0, i1, j1) = ctx.region;
    let from: rustc_hash::FxHashSet<NodeIdx> = sources.iter().map(|s| s.node).collect();
    let crowd = Crowd::new(ctx);
    let mut seen: rustc_hash::FxHashSet<NodeIdx> = rustc_hash::FxHashSet::default();
    let mut open: Vec<NodeIdx> = Vec::new();
    // The targets go first. One that lies on the way to another comes up again without its
    // heading, so it does not count as seen.
    let mut ends: Vec<(NodeIdx, Option<Dir8>)> = targets
        .filter(|&(t, _)| {
            let (i, j, _) = g.coords(t);
            (i0..=i1).contains(&i) && (j0..=j1).contains(&j)
        })
        .collect();
    let mut next = 0;
    loop {
        let (m, heading) = if let Some(end) = ends.pop() {
            end
        } else if let Some(&m) = open.get(next) {
            next += 1;
            (m, None)
        } else {
            return true;
        };
        if from.contains(&m) || next > most {
            return false;
        }
        if !allows(ctx.leg.node[m as usize], ctx.net) || ctx.own_nodes.contains(&m) {
            continue;
        }
        let (i, j, l) = g.coords(m);
        if crowd.track(i, j, l) <= 0.0 && ctx.layer_factor(l).is_finite() {
            for d in Dir8::ALL {
                if heading.is_some_and(|h| turn_cost(&ctx.costs, Some(d), h).is_none()) {
                    continue;
                }
                let (di, dj) = d.delta();
                // One step back.
                let (Some(x), Some(y)) = (i.checked_add_signed(-di), j.checked_add_signed(-dj))
                else {
                    continue;
                };
                if x < i0 || x > i1 || y < j0 || y > j1 {
                    continue;
                }
                let n = g.idx(x, y, l);
                if seen.contains(&n)
                    || !ctx.edge_ok(n, m, d)
                    || ctx.own_edges.contains(&(n.min(m), n.max(m)))
                    || d.is_diagonal() && crowd.beside((x, y), (i, j), l) > 0.0
                {
                    continue;
                }
                seen.insert(n);
                open.push(n);
            }
        }
        if ctx.no_via
            || !ctx.vm.policy.through
            || !allows(ctx.leg.via[g.planar(m) as usize], ctx.net)
            || (0..g.nl()).all(|x| x == l || seen.contains(&g.idx(i, j, x)))
        {
            continue;
        }
        let taken = crowd.holes(i, j) + (0..g.nl()).map(|x| crowd.via(i, j, x)).sum::<f32>();
        if taken <= 0.0 {
            open.extend((0..g.nl()).map(|x| g.idx(i, j, x)).filter(|&n| seen.insert(n)));
        }
    }
}

/// A search endpoint: a lattice node and the heading the route has there, if fixed
/// (e.g. the direction of a pad stub). For a source it is the heading the route arrives
/// with; for a target, the heading it must continue with.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Endpoint {
    pub node: NodeIdx,
    pub heading: Option<Dir8>,
    /// First-step directions that are not allowed from this source (bit = `Dir8::index`),
    /// e.g. departures that would form an acid trap with copper already at a junction.
    pub forbid: u8,
    /// Cost already incurred at this source (e.g. the quality penalty of its stub).
    pub cost: f32,
}

/// What a target node requires: the heading to continue with (into a stub) and the
/// cost of finishing there (e.g. the quality penalty of the stub).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TargetInfo {
    pub heading: Option<Dir8>,
    pub cost: f32,
}

/// Bend penalty for turning from `from` into `to`; `None` for acute or U-turns
/// (forbidden). Shared by the search and the smoothing pass so both score paths the same.
#[must_use]
pub fn turn_cost(costs: &Costs, from: Option<Dir8>, to: Dir8) -> Option<f32> {
    match from.map_or(0, |f| f.turn(to)) {
        0 => Some(0.0),
        1 => Some(costs.bend45),
        2 => Some(costs.bend90),
        _ => None,
    }
}

/// Per-net cost policy, derived only from the net's own rules:
/// * high-speed nets (≥ 50 MHz or impedance-controlled) avoid layer changes and right
///   angles: vias ×3 and 90° bends ×4 (45° bends are preferred);
/// * nets with a via limit pay `1 + 4/(1 + max_vias)` more per via (×5 for "no vias"), so
///   the search spends vias only where a single layer cannot route.
#[must_use]
pub fn net_costs(base: &Costs, c: &ferroute_board::constraints::NetConstraints) -> Costs {
    let mut k = *base;
    if c.is_high_speed() {
        k.via *= 3.0;
        k.bend90 *= 4.0;
        k.via_turn *= 2.0;
    }
    if let Some(max) = c.max_vias {
        #[allow(clippy::cast_precision_loss)]
        let f = 1.0 + 4.0 / (1.0 + max.min(1 << 20) as f32);
        k.via *= f;
    }
    // A 90° bend never beats two 45° bends (the chamfer pass would undo it anyway).
    k.bend90 = k.bend90.max(2.0 * k.bend45 * 1.25);
    k
}

/// Quality penalty of a pad break-out: its bend (as a regular bend cost) plus the kink
/// penalty if its outward leg is shorter than a lattice pitch, and [`Entry::factor`] times
/// that for the way it enters the pad.
#[must_use]
pub fn stub_penalty(costs: &Costs, bend: u8, kink: bool, entry: Entry) -> f32 {
    let b = match bend {
        0 => 0.0,
        1 => costs.bend45,
        _ => costs.bend90,
    };
    let extra = entry.factor() + if kink { 1.0 } else { 0.0 };
    b + extra * costs.kink
}

/// Packed arrival state per search node: heading (0–7, 8 = none) + "arrived by via".
#[derive(Copy, Clone)]
struct Arrival(u8);

impl Arrival {
    const VIA: u8 = 0x10;
    fn new(heading: Option<Dir8>, via: bool) -> Self {
        let h = heading.map_or(8, |d| u8::try_from(d.index()).unwrap_or(8));
        Self(h | if via { Self::VIA } else { 0 })
    }
    fn heading(self) -> Option<Dir8> {
        Dir8::ALL.get(usize::from(self.0 & 0x0f)).copied()
    }
    fn via(self) -> bool {
        self.0 & Self::VIA != 0
    }
}

/// Per-node search record. A record is valid only while its `stamp` equals the current
/// search generation, so scratch memory is never cleared between searches.
#[derive(Copy, Clone)]
struct Rec {
    cost: f32,
    parent: u32,
    stamp: u32,
    /// Memoised track congestion of the node (independent of the parent node).
    cong: f32,
    arrive: Arrival,
    closed: bool,
    has_cong: bool,
}

impl Rec {
    const FRESH: Self = Self {
        cost: f32::INFINITY,
        parent: u32::MAX,
        stamp: 0,
        cong: 0.0,
        arrive: Arrival(8),
        closed: false,
        has_cong: false,
    };
}

/// Reusable per-thread A* memory (results never depend on its previous contents).
#[derive(Default)]
struct Scratch {
    generation: u32,
    recs: Vec<Rec>,
    /// Memoised via-site congestion per window column `(j - j0) * w + (i - i0)`.
    vstamp: Vec<u32>,
    vcong: Vec<f32>,
    heap: MinHeap,
}

/// 4-ary min-heap of packed `(cost bits << 32 | local index)` keys. Keys are unique per
/// `(cost, node)` pair, so the pop sequence equals that of any other correct min-heap.
#[derive(Default)]
struct MinHeap {
    v: Vec<u64>,
}

impl MinHeap {
    fn clear(&mut self) {
        self.v.clear();
    }

    fn push(&mut self, x: u64) {
        let mut i = self.v.len();
        self.v.push(x);
        while i > 0 {
            let p = (i - 1) / 4;
            if self.v[p] <= x {
                break;
            }
            self.v[i] = self.v[p];
            i = p;
        }
        self.v[i] = x;
    }

    fn pop(&mut self) -> Option<u64> {
        let last = self.v.pop()?;
        if self.v.is_empty() {
            return Some(last);
        }
        let top = self.v[0];
        let n = self.v.len();
        let mut i = 0;
        loop {
            let c = 4 * i + 1;
            if c >= n {
                break;
            }
            let mut m = c;
            for k in c + 1..(c + 4).min(n) {
                if self.v[k] < self.v[m] {
                    m = k;
                }
            }
            if self.v[m] >= last {
                break;
            }
            self.v[i] = self.v[m];
            i = m;
        }
        self.v[i] = last;
        Some(top)
    }
}

/// Largest record array kept alive between searches.
const KEEP_RECS: usize = 1 << 22;

thread_local! {
    static SCRATCH: std::cell::RefCell<Scratch> = std::cell::RefCell::new(Scratch::default());
}

/// Reservation offsets with their linear index deltas for the interior fast path.
#[derive(Debug)]
struct Offs<'a> {
    list: &'a [(i32, i32)],
    lin: Vec<i64>,
    r: u32,
}

impl<'a> Offs<'a> {
    fn new(list: &'a [(i32, i32)], nx: u32) -> Self {
        let lin =
            list.iter().map(|&(di, dj)| i64::from(dj) * i64::from(nx) + i64::from(di)).collect();
        let r =
            list.iter().map(|&(a, b)| a.unsigned_abs().max(b.unsigned_abs())).max().unwrap_or(0);
        Self { list, lin, r }
    }

    /// Whether the whole ball around planar `(i, j)` lies inside the grid.
    fn interior(&self, g: &Grid, i: u32, j: u32) -> bool {
        i >= self.r && j >= self.r && i + self.r < g.nx && j + self.r < g.ny
    }
}

/// How many other nets are in the way of copper of the net that `ctx` is for. Nets that are in
/// each other's rings count twice.
#[derive(Debug)]
pub struct Crowd<'c> {
    ctx: &'c Ctx<'c>,
    track: Offs<'c>,
    track_via: Offs<'c>,
    via_track: Offs<'c>,
    via: Offs<'c>,
    holes: Offs<'c>,
    apart: Vec<(Offs<'c>, Offs<'c>)>,
}

impl<'c> Crowd<'c> {
    #[must_use]
    pub fn new(ctx: &'c Ctx<'c>) -> Self {
        let offs = |list: &'c [Offset]| Offs::new(list, ctx.grid.nx);
        let r = ctx.rings;
        Self {
            ctx,
            track: offs(&r.track),
            track_via: offs(&r.track_via),
            via_track: offs(&r.via_track),
            via: offs(&r.via),
            holes: offs(ctx.holes),
            apart: ctx.apart.iter().map(|a| (offs(a.k_offs), offs(a.rv_offs))).collect(),
        }
    }

    /// Sum of `counts` over the nodes `o` round `(i, j, l)`.
    fn sum(&self, counts: &[u16], o: &Offs<'_>, (i, j, l): (u32, u32, u32)) -> u32 {
        let g = self.ctx.grid;
        if o.interior(g, i, j) {
            let c = i64::from(g.idx(i, j, l));
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            return o.lin.iter().map(|d| u32::from(counts[(c + d) as usize])).sum();
        }
        o.list
            .iter()
            .filter_map(|&(di, dj)| Some((i.checked_add_signed(di)?, j.checked_add_signed(dj)?)))
            .filter(|&(x, y)| x < g.nx && y < g.ny)
            .map(|(x, y)| u32::from(counts[g.idx(x, y, l) as usize]))
            .sum()
    }

    /// Nets that keep [apart](ApartView): copper in the rings `mine` round the node, and rings.
    fn far<'o>(
        &'o self,
        at: (u32, u32, u32),
        mine: impl Fn(&'o (Offs<'c>, Offs<'c>)) -> &'o Offs<'c>,
    ) -> u32 {
        let c = self.ctx.grid.idx(at.0, at.1, at.2) as usize;
        let of = |(a, o): (&ApartView<'_>, &'o (Offs<'c>, Offs<'c>))| {
            u32::from(a.occ[c]) + self.sum(a.nb, mine(o), at)
        };
        self.ctx.apart.iter().zip(&self.apart).map(of).sum()
    }

    /// For a track on a node.
    #[must_use]
    pub fn track(&self, i: u32, j: u32, l: u32) -> f32 {
        let (ctx, at) = (self.ctx, (i, j, l));
        let c = ctx.grid.idx(i, j, l) as usize;
        let usual = self.sum(ctx.nb, &self.track, at)
            + self.sum(ctx.via_nb, &self.track_via, at)
            + u32::from(ctx.occ[c])
            + u32::from(ctx.sextra[c]);
        count(usual + self.far(at, |o| &o.0))
    }

    /// For the middle of the diagonal step from `n` to `m` on layer `l`.
    #[must_use]
    pub fn beside(&self, n: (u32, u32), m: (u32, u32), l: u32) -> f32 {
        let (g, r) = (self.ctx.grid, self.ctx.rings);
        let of = |counts: &[u16], most: u32| -> u32 {
            let nodes = crate::ring::beside(g, n, m, most);
            nodes.map(|(i, j)| u32::from(counts[g.idx(i, j, l) as usize])).sum()
        };
        let far = self.ctx.apart.iter().map(|a| of(a.occ, 1)).sum::<u32>();
        count(of(self.ctx.nb, r.beside_track) + of(self.ctx.via_nb, r.beside_via) + far)
    }

    /// For a via, on one of its layers.
    #[must_use]
    pub fn via(&self, i: u32, j: u32, l: u32) -> f32 {
        let (ctx, at) = (self.ctx, (i, j, l));
        let c = ctx.grid.idx(i, j, l) as usize;
        let usual = self.sum(ctx.nb, &self.via_track, at)
            + self.sum(ctx.via_nb, &self.via, at)
            + u32::from(ctx.via_occ[c])
            + u32::from(ctx.sextra[c]);
        count(usual + self.far(at, |o| &o.1))
    }

    /// For the hole of a via.
    #[must_use]
    pub fn holes(&self, i: u32, j: u32) -> f32 {
        count(self.sum(self.ctx.hole_nb, &self.holes, (i, j, 0)))
    }
}

#[allow(clippy::cast_precision_loss)]
fn count(n: u32) -> f32 {
    n as f32
}

/// Finds a least-cost path from any source to any target, restricted to `ctx.region`
/// (all layers). `target(n)` returns `Some(heading)` for target nodes, where `heading`
/// is the direction the route must continue with (bend costs and the no-acute-turn rule
/// apply to it). Headings are carried through vias, so a via in line with a straight
/// trace is cheaper than one that also bends. Returns the node sequence source → target.
///
/// Search memory is reused per thread (generation-stamped, never cleared); the result is a
/// pure function of the arguments.
pub fn astar(
    ctx: &Ctx<'_>,
    sources: &[Endpoint],
    target: &dyn Fn(NodeIdx) -> Option<TargetInfo>,
    target_box: IBox,
) -> Option<Vec<NodeIdx>> {
    SCRATCH.with(|cell| {
        let mut sc = cell.borrow_mut();
        let r = astar_in(&mut sc, ctx, sources, target, target_box);
        if sc.recs.len() > KEEP_RECS {
            let generation = sc.generation;
            *sc = Scratch { generation, ..Scratch::default() };
        }
        r
    })
}

#[allow(clippy::too_many_lines)]
fn astar_in(
    sc: &mut Scratch,
    ctx: &Ctx<'_>,
    sources: &[Endpoint],
    target: &dyn Fn(NodeIdx) -> Option<TargetInfo>,
    target_box: IBox,
) -> Option<Vec<NodeIdx>> {
    let g = ctx.grid;
    let (i0, j0, i1, j1) = ctx.region;
    let (w, h) = (i1 - i0 + 1, j1 - j0 + 1);
    let nl = g.nl();
    // With spans the state of a node also holds the planar steps still required before
    // the next via (so that the vias of one path keep their holes apart); without spans
    // `gap == 1` and the state is the node.
    let gap = if ctx.vm.spans_enabled() { usize::from(ctx.via_gap) + 1 } else { 1 };
    let columns = w as usize * h as usize;
    let size = columns * nl as usize * gap;
    if sc.generation == u32::MAX {
        for r in &mut sc.recs {
            r.stamp = 0;
        }
        sc.vstamp.iter_mut().for_each(|s| *s = 0);
        sc.generation = 0;
    }
    sc.generation += 1;
    let generation = sc.generation;
    if sc.recs.len() < size {
        sc.recs.resize(size, Rec::FRESH);
    }
    if sc.vstamp.len() < columns {
        sc.vstamp.resize(columns, 0);
        sc.vcong.resize(columns, 0.0);
    }
    sc.heap.clear();
    let Scratch { recs, vstamp, vcong, heap, .. } = sc;
    let local = |n: NodeIdx| -> Option<usize> {
        let (i, j, l) = g.coords(n);
        if i < i0 || i > i1 || j < j0 || j > j1 {
            return None;
        }
        Some(((l * h + (j - j0)) * w + (i - i0)) as usize)
    };
    let global = |x: usize| -> NodeIdx {
        let x = u32::try_from(x).unwrap_or(u32::MAX);
        let (i, r) = (x % w, x / w);
        g.idx(i + i0, r % h + j0, r / h)
    };
    let touch = |recs: &mut [Rec], x: usize| {
        let r = &mut recs[x];
        if r.stamp != generation {
            *r = Rec { stamp: generation, ..Rec::FRESH };
        }
    };
    let key = |c: f32, lx: usize| -> u64 {
        (u64::from(c.to_bits()) << 32) | u64::from(u32::try_from(lx).unwrap_or(u32::MAX))
    };
    let mut src_forbid: rustc_hash::FxHashMap<usize, u8> = rustc_hash::FxHashMap::default();
    for s in sources {
        if let Some(ls) = local(s.node) {
            *src_forbid.entry(ls).or_default() |= s.forbid;
            let ls = ls * gap;
            touch(recs, ls);
            if s.cost < recs[ls].cost {
                recs[ls].cost = s.cost;
                recs[ls].arrive = Arrival::new(s.heading, false);
                let (i, j, _) = g.coords(s.node);
                // A source that is also a target finishes with zero length: its priority must
                // still include the target's finishing cost (e.g. a kinked stub's penalty).
                let finish = target(s.node).map_or(0.0, |t| t.cost);
                heap.push(key(s.cost + finish + octile(i, j, target_box), ls));
            }
        }
    }
    let costs = ctx.costs;
    let crowd = Crowd::new(ctx);
    let has_own = !ctx.own_nodes.is_empty() || !ctx.own_edges.is_empty();
    let rest = |i: u32, j: u32| match ctx.ahead {
        Some(t) => t[((j - j0) * w + (i - i0)) as usize],
        None => octile(i, j, target_box),
    };
    while let Some(packed) = heap.pop() {
        let sx = (packed & 0xffff_ffff) as usize;
        if recs[sx].closed {
            continue;
        }
        recs[sx].closed = true;
        let (lx, hold) = (sx / gap, sx % gap);
        let (i, j, l) = {
            let x = u32::try_from(lx).unwrap_or(u32::MAX);
            let (c, r) = (x % w, x / w);
            (c + i0, r % h + j0, r / h)
        };
        let n = g.idx(i, j, l);
        // A source that is also a target (zero-length connection, e.g. two pad stubs on
        // one lattice node) only counts if the target's heading is a legal departure.
        let parent_sx = recs[sx].parent;
        let zero_len_ok = |t: TargetInfo| {
            let hd = t.heading;
            parent_sx != u32::MAX
                || hd.is_none_or(|h| {
                    src_forbid.get(&lx).copied().unwrap_or(0) & (1 << h.index()) == 0
                })
        };
        if target(n).is_some_and(zero_len_ok) {
            let mut path = vec![n];
            let mut cur = sx;
            while recs[cur].parent != u32::MAX {
                cur = recs[cur].parent as usize;
                path.push(global(cur / gap));
            }
            path.reverse();
            return Some(path);
        }
        let base = recs[sx].cost;
        let arr = recs[sx].arrive;
        let forbid =
            if parent_sx == u32::MAX { src_forbid.get(&lx).copied().unwrap_or(0) } else { 0 };
        let relax = |recs: &mut [Rec],
                     heap: &mut MinHeap,
                     lm: usize,
                     m: NodeIdx,
                     (mi, mj): (u32, u32),
                     step: f32,
                     next: Arrival| {
            // Entering a target: charge the turn into its required heading.
            let exit = match target(m) {
                Some(t) => {
                    let turn = match t.heading {
                        Some(hd) => match turn_cost(&costs, next.heading(), hd) {
                            Some(x) if next.via() && x > 0.0 => x + costs.via_turn,
                            Some(x) => x,
                            None => return,
                        },
                        None => 0.0,
                    };
                    turn + t.cost
                }
                None => 0.0,
            };
            let c = base + step + exit;
            if c < recs[lm].cost {
                recs[lm].cost = c;
                recs[lm].parent = u32::try_from(sx).unwrap_or(u32::MAX);
                recs[lm].arrive = next;
                heap.push(key(c + rest(mi, mj), lm));
            }
        };
        let lmul = ctx.layer_factor(l);
        for d in Dir8::ALL {
            if !lmul.is_finite() {
                break;
            }
            let (di, dj) = d.delta();
            let (ni, nj) = (i64::from(i) + i64::from(di), i64::from(j) + i64::from(dj));
            if ni < i64::from(i0) || nj < i64::from(j0) || ni > i64::from(i1) || nj > i64::from(j1)
            {
                // Outside the grid or the search window: never relaxed.
                continue;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let (mi, mj) = (ni as u32, nj as u32);
            let m = g.idx(mi, mj, l);
            let lm = ((l * h + (mj - j0)) * w + (mi - i0)) as usize * gap + hold.saturating_sub(1);
            touch(recs, lm);
            if recs[lm].closed {
                continue;
            }
            if has_own
                && (ctx.own_nodes.contains(&m) || ctx.own_edges.contains(&(n.min(m), n.max(m))))
            {
                continue;
            }
            if forbid & (1 << d.index()) != 0
                || !allows(ctx.leg.node[m as usize], ctx.net)
                || !ctx.edge_ok(n, m, d)
            {
                continue;
            }
            let Some(mut bend) = turn_cost(&costs, arr.heading(), d) else { continue };
            if arr.via() && bend > 0.0 {
                bend += costs.via_turn;
            }
            if !recs[lm].has_cong {
                recs[lm].cong = crowd.track(mi, mj, l);
                recs[lm].has_cong = true;
            }
            let mut cong = recs[lm].cong;
            let len = if d.is_diagonal() {
                cong += crowd.beside((i, j), (mi, mj), l);
                std::f32::consts::SQRT_2
            } else {
                1.0
            };
            if ctx.free_only && cong > 0.0 {
                continue;
            }
            let pen = ctx.pour.map_or(0.0, |p| p.track_pen(m, l, mi, mj))
                + ctx.near.map_or(0.0, |v| v[(mj * g.nx + mi) as usize]);
            let step = len
                * lmul
                * ctx.lean.get(l as usize).map_or(1.0, |c| c[d.index()])
                * (1.0 + ctx.hist_scale * ctx.hist[m as usize] + pen)
                * (1.0 + ctx.pres_fac * cong)
                + bend;
            relax(recs, heap, lm, m, (mi, mj), step, Arrival::new(Some(d), false));
        }
        if ctx.no_via {
            // No layer changes for this net.
        } else if !arr.via() && hold == 0 && nl > 1 && ctx.vm.spans_enabled() {
            // Span-aware layer changes: the kind (and so the layers it occupies and its
            // cost) follows from the span, see `ViaModel::resolve`.
            let planar = g.planar(n);
            let hole = crowd.holes(i, j);
            for ll in (0..nl).filter(|&x| x != l) {
                let m = g.idx(i, j, ll);
                if !allows(ctx.leg.node[m as usize], ctx.net) || ctx.own_nodes.contains(&m) {
                    continue;
                }
                // A forbidden layer is only a via landing when a terminal sits there.
                if !ctx.layer_factor(ll).is_finite() && target(m).is_none() {
                    continue;
                }
                let Some(kind) = ctx.vm.resolve(ctx.leg, ctx.net, planar, l, ll) else {
                    continue;
                };
                let (lo, hi) = if kind == ferroute_board::ViaKind::Through {
                    (0, nl - 1)
                } else {
                    (l.min(ll), l.max(ll))
                };
                let mut cong = hole;
                for x in lo..=hi {
                    cong += crowd.via(i, j, x);
                }
                if ctx.free_only && cong > 0.0 {
                    continue;
                }
                let lm = ((ll * h + (j - j0)) * w + (i - i0)) as usize * gap + (gap - 1);
                touch(recs, lm);
                if recs[lm].closed {
                    continue;
                }
                let pen = ctx
                    .pour
                    .map_or(0.0, |p| (lo..=hi).map(|x| p.via_pen(g.idx(i, j, x), x, i, j)).sum());
                let step = costs.via
                    * ctx.vm.factor(kind)
                    * (1.0 + ctx.hist_scale * ctx.hist[m as usize] + pen)
                    * (1.0 + ctx.pres_fac * cong);
                // Vias of one net keep their holes apart: the next one is a hole-channel
                // diameter away (a successive pair of cheap layer hops would otherwise
                // sit on top of each other).
                relax(recs, heap, lm, m, (i, j), step, Arrival::new(arr.heading(), true));
            }
        } else if !arr.via()
            && !ctx.vm.spans_enabled()
            && nl > 1
            && ctx.vm.policy.through
            && allows(ctx.leg.via[(j * g.nx + i) as usize], ctx.net)
        {
            let col = ((j - j0) * w + (i - i0)) as usize;
            if vstamp[col] != generation {
                let mut cong = crowd.holes(i, j);
                for ll in 0..nl {
                    cong += crowd.via(i, j, ll);
                }
                vstamp[col] = generation;
                vcong[col] = cong;
            }
            let cong = vcong[col];
            for ll in (0..nl).filter(|&x| x != l && !(ctx.free_only && cong > 0.0)) {
                let m = g.idx(i, j, ll);
                if !allows(ctx.leg.node[m as usize], ctx.net) || ctx.own_nodes.contains(&m) {
                    continue;
                }
                if !ctx.layer_factor(ll).is_finite() && target(m).is_none() {
                    continue;
                }
                let lm = ((ll * h + (j - j0)) * w + (i - i0)) as usize;
                touch(recs, lm);
                if recs[lm].closed {
                    continue;
                }
                let pen = ctx.pour.map_or(0.0, |p| {
                    (0..nl).map(|x| p.via_pen(g.idx(i, j, x), x, i, j)).sum::<f32>()
                });
                let step = costs.via
                    * (1.0 + ctx.hist_scale * ctx.hist[m as usize] + pen)
                    * (1.0 + ctx.pres_fac * cong);
                // The heading survives the via: turning right after it costs a bend.
                relax(recs, heap, lm, m, (i, j), step, Arrival::new(arr.heading(), true));
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::constraints::NetConstraints;

    fn base() -> Costs {
        Costs { via: 8.0, bend45: 0.3, bend90: 1.0, via_turn: 2.0, kink: 20.0, pad_via: 3.0 }
    }

    #[test]
    fn the_way_ahead_is_the_distance_to_the_nearest_target() {
        let region = (3, 2, 21, 14);
        let to = [(5, 13), (18, 4), (40, 40)]; // the last one lies outside
        let t = ahead(region, to.into_iter());
        for j in 2..=14 {
            for i in 3..=21 {
                let near = to[..2].iter().map(|&(x, y)| octile(i, j, (x, y, x, y)));
                let want = near.fold(f32::INFINITY, f32::min);
                let got = t[((j - 2) * 19 + (i - 3)) as usize];
                assert!((got - want).abs() < 1e-3, "({i}, {j}): {got}, not {want}");
            }
        }
    }

    #[test]
    fn high_speed_nets_pay_more_for_vias_and_right_angles() {
        let slow = net_costs(&base(), &NetConstraints::default());
        assert_eq!(slow, base());
        let hs = net_costs(
            &base(),
            &NetConstraints { frequency_hz: Some(480_000_000), ..NetConstraints::default() },
        );
        assert!(hs.via > slow.via && hs.bend90 > slow.bend90);
        assert!(hs.bend90 > 2.0 * hs.bend45, "two 45° bends beat one 90° bend");
        assert_eq!(hs.kink, slow.kink);
    }

    #[test]
    fn right_angle_always_costs_more_than_two_forty_fives() {
        let odd = Costs { bend45: 0.8, bend90: 1.0, ..base() };
        for c in [
            NetConstraints::default(),
            NetConstraints { frequency_hz: Some(480_000_000), ..NetConstraints::default() },
            NetConstraints { max_vias: Some(0), ..NetConstraints::default() },
        ] {
            for b in [base(), odd] {
                let k = net_costs(&b, &c);
                assert!(k.bend90 > 2.0 * k.bend45, "{k:?}");
            }
        }
    }

    #[test]
    fn via_limited_nets_pay_more_for_vias() {
        let limited = |max| NetConstraints { max_vias: Some(max), ..NetConstraints::default() };
        let none = net_costs(&base(), &limited(0));
        let two = net_costs(&base(), &limited(2));
        let many = net_costs(&base(), &limited(10));
        assert!(none.via > two.via && two.via > many.via && many.via > base().via);
        assert_eq!(two.bend90, base().bend90, "only vias are affected");
        // Compounds with the high-speed policy.
        let hs = NetConstraints { impedance_mohm: Some(50_000), ..limited(2) };
        assert!(net_costs(&base(), &hs).via > two.via);
    }

    #[test]
    fn turn_costs_forbid_acute_turns() {
        let c = base();
        assert_eq!(turn_cost(&c, None, Dir8::E), Some(0.0));
        assert_eq!(turn_cost(&c, Some(Dir8::E), Dir8::NE), Some(0.3));
        assert_eq!(turn_cost(&c, Some(Dir8::E), Dir8::N), Some(1.0));
        assert_eq!(turn_cost(&c, Some(Dir8::E), Dir8::NW), None);
        assert_eq!(stub_penalty(&c, 1, true, Entry::Middle), 20.3);
        assert_eq!(stub_penalty(&c, 1, true, Entry::BesideTheMiddle), 80.3);
        assert_eq!(stub_penalty(&c, 1, true, Entry::OffTheCentre), 140.3);
    }

    /// Search memory is reused per thread: results must not depend on what ran before, and
    /// the heap must pop in key order.
    #[test]
    fn scratch_reuse_and_heap_do_not_change_results() {
        use crate::legality::{ClassLegality, FREE};
        use ferroute_board::LayerId;
        use ferroute_geom::{Point, Rect};
        let grid = Grid::covering(
            Rect::new(Point::new(0, 0), Point::new(30_000, 30_000)),
            1_000,
            vec![LayerId(0), LayerId(1)],
        );
        let len = grid.len();
        let leg = ClassLegality {
            node: vec![FREE; len],
            edge: vec![FREE; len * 4],
            via: vec![FREE; grid.plane()],
            via_span: Vec::new(),
        };
        let zeros16 = vec![0u16; len];
        let zeros_plane = vec![0u16; grid.plane()];
        let hist = vec![0.0f32; len];
        let rings = Rings { track: ball(1), via_track: ball(1), ..Rings::default() };
        let holes = ball(1);
        let none_nodes = rustc_hash::FxHashSet::default();
        let none_edges = rustc_hash::FxHashSet::default();
        let vm = crate::vspan::ViaModel::through_only();
        let ctx = |region: IBox| Ctx {
            grid: &grid,
            leg: &leg,
            occ: &zeros16,
            nb: &zeros16,
            sextra: &zeros16,
            own_nodes: &none_nodes,
            own_edges: &none_edges,
            via_nb: &zeros16,
            via_occ: &zeros16,
            hole_nb: &zeros_plane,
            apart: &[],
            hist: &hist,
            pres_fac: 1.0,
            costs: base(),
            net: NetId(3),
            region,
            rings: &rings,
            holes: &holes,
            vm: &vm,
            pour: None,
            near: None,
            lean: &[],
            via_gap: 3,
            layer_mul: &[],
            hist_scale: 1.0,
            no_via: false,
            free_only: false,
            ahead: None,
        };
        let (a, b) = (grid.idx(2, 3, 0), grid.idx(20, 11, 1));
        let src = [Endpoint { node: a, heading: None, forbid: 0, cost: 0.0 }];
        let target = move |n: NodeIdx| (n == b).then_some(TargetInfo { heading: None, cost: 0.0 });
        let tbox = (20, 11, 20, 11);
        let first = astar(&ctx((0, 0, 30, 30)), &src, &target, tbox).expect("path");
        // A bigger and a smaller search in between leave stale records behind.
        let other = Endpoint { node: grid.idx(1, 1, 1), heading: None, forbid: 0, cost: 0.0 };
        let far = grid.idx(29, 29, 0);
        let tfar = move |n: NodeIdx| (n == far).then_some(TargetInfo { heading: None, cost: 0.0 });
        assert!(astar(&ctx((0, 0, 30, 30)), &[other], &tfar, (29, 29, 29, 29)).is_some());
        assert!(astar(&ctx((0, 0, 8, 8)), &[other], &tfar, (29, 29, 29, 29)).is_none());
        let again = astar(&ctx((0, 0, 30, 30)), &src, &target, tbox).expect("path");
        assert_eq!(first, again);
        assert_eq!((first[0], first[first.len() - 1]), (a, b));

        let mut h = MinHeap::default();
        let mut x = 0x9E37_79B9_7F4A_7C15u64;
        let mut keys = Vec::new();
        for _ in 0..2000 {
            x = x.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            keys.push(x >> 20);
            h.push(x >> 20);
            if keys.len() % 3 == 0 {
                keys.sort_unstable();
                assert_eq!(h.pop(), Some(keys.remove(0)));
            }
        }
        keys.sort_unstable();
        for k in keys {
            assert_eq!(h.pop(), Some(k));
        }
        assert_eq!(h.pop(), None);
    }
}
