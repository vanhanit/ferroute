// SPDX-License-Identifier: AGPL-3.0-only
//! PathFinder negotiated-congestion loop with deterministic parallel batches.
//!
//! Nets are routed in a fixed priority order. Consecutive nets whose *footprint regions*
//! (search window ∪ previous route, both inflated by the largest reservation radius) are
//! pairwise disjoint form a batch and are searched in parallel against the occupancy
//! snapshot at the start of the batch; results are committed in priority order. Because
//! batch members can neither read nor write each other's lattice cells, the outcome is
//! **identical to fully sequential routing** for any thread count (INV-DET-1).
//!
//! With `NegotiationConfig::batch` set, batches instead hold a fixed number of nets (in
//! iteration order, overlapping or not) searched against one frozen snapshot with the
//! integer sweep search of [`crate::batch`]; still independent of the thread count.

use crate::access::{Stub, Terminal};
use crate::giveway::{self, Claim};
use crate::grid::{Grid, NodeIdx};
use crate::legality::ClassLegality;
use crate::plan::Plan;
use crate::ring::beside;
use crate::search::{ApartView, Costs, Ctx, Endpoint, IBox, TargetInfo, astar, ball, stub_penalty};
use crate::vspan::{ViaModel, ViaSite};
use ferroute_board::{NetId, ViaKind};
use ferroute_geom::Dir8;
use rayon::prelude::*;
use rustc_hash::{FxHashMap, FxHashSet};
use std::collections::{BTreeMap, BTreeSet};

mod swap;

/// One net to route.
#[derive(Clone, Debug)]
pub struct NetJob {
    pub net: NetId,
    /// Index into `Plan::classes` / legality tables.
    pub class: usize,
    /// Terminal groups; each island is already internally connected.
    pub islands: Vec<Vec<Terminal>>,
    /// Planar bounding box of all terminals.
    pub tbox: IBox,
    /// Cost policy of this net (e.g. high-speed nets avoid vias and 90° bends).
    pub costs: Costs,
    /// Islands already joined through the net's pour (its plane terminals are stub-less
    /// terminals of these islands), `plane[i]` with the sites near island `i`. When non-empty,
    /// every other island connects to the plane (a dog-bone) or to the copper of another one
    /// that does ([`plane::together`]).
    ///
    /// [`plane::together`]: crate::plane::together
    pub plane: Vec<usize>,
    /// Lattice nodes / canonical edges covered by fixed copper of the net itself (planned
    /// area-array escapes): its routes must neither run over nor cross them.
    pub fixed_nodes: Vec<NodeIdx>,
    pub fixed_edges: Vec<(NodeIdx, NodeIdx)>,
    /// Per lattice layer: planar cost multiplier (infinity = tracks of the net may not use
    /// the layer, see `policy::layer_cost_factor`). Empty = all `1.0`.
    pub layer_mul: Vec<f32>,
    /// Weight of this net's present / history congestion terms (`>= 0`): critical nets
    /// pay less and so claim their corridor first. `1.0` = neutral.
    pub cong_scale: f32,
    /// The net may not change layers.
    pub no_via: bool,
    /// Vias the net may still add (`max_vias` minus the vias it already has, pair trunk
    /// and other fixed copper included); `None` = unlimited. A connection that would
    /// overrun it is searched again without layer changes, and fails if that is
    /// impossible: a via limit is never exceeded (INV-RULE-1).
    pub via_budget: Option<u32>,
    /// High-speed net (≥ 50 MHz or impedance-controlled): a connection longer than
    /// [`DETOUR_FACTOR`] × its octile span + [`DETOUR_SLACK_NM`] is not accepted (the net
    /// stays open and negotiation keeps trying), never a wandering clock.
    pub detour_cap: bool,
    /// Routing tier of the net (`policy::criticality`): 0 = first.
    pub tier: u8,
    /// Nets whose traces this one should stay beside (`[[loop]]`).
    pub beside: Vec<Beside>,
}

/// A net whose trace another should stay beside.
#[derive(Clone, Debug)]
pub struct Beside {
    pub net: NetId,
    /// Price of a step per mm of distance, in steps.
    pub weight: f32,
    /// Planar nodes along the traces it has on the board already.
    pub fixed: Vec<u32>,
}

/// Farther than this from its partner a trace pays no more (mm).
const BESIDE_MAX_MM: f32 = 10.0;

/// What each planar node costs job `j` for its distance to the traces of the nets it should
/// stay beside; `None` when there are none, or none has a trace yet.
fn near_field(grid: &Grid, jobs: &[NetJob], routes: &[NetRoute], j: usize) -> Option<Vec<f32>> {
    let mut out: Option<Vec<f32>> = None;
    #[allow(clippy::cast_precision_loss)]
    let pitch_mm = grid.pitch as f32 / 1e6;
    let (nx, ny) = (grid.nx as usize, grid.ny as usize);
    for b in &jobs[j].beside {
        let mut wave = b.fixed.clone();
        for (_, r) in jobs.iter().zip(routes).filter(|(o, _)| o.net == b.net) {
            wave.extend(r.paths.iter().flatten().map(|&n| grid.planar(n)));
        }
        if wave.is_empty() {
            continue;
        }
        // Breadth-first over the eight neighbours: Chebyshev distance.
        let far = b.weight * BESIDE_MAX_MM;
        let mut pay = vec![far; nx * ny];
        let mut seen = vec![false; nx * ny];
        let mut d = 0.0f32;
        while !wave.is_empty() && d * pitch_mm < BESIDE_MAX_MM {
            let mut next = Vec::new();
            for &n in &wave {
                let n = n as usize;
                if std::mem::replace(&mut seen[n], true) {
                    continue;
                }
                pay[n] = d * pitch_mm * b.weight;
                let (x, y) = (n % nx, n / nx);
                for v in y.saturating_sub(1)..=(y + 1).min(ny - 1) {
                    for u in x.saturating_sub(1)..=(x + 1).min(nx - 1) {
                        if !seen[v * nx + u] {
                            next.push(u32::try_from(v * nx + u).unwrap_or(u32::MAX));
                        }
                    }
                }
            }
            next.sort_unstable();
            next.dedup();
            wave = next;
            d += 1.0;
        }
        match &mut out {
            Some(sum) => sum.iter_mut().zip(&pay).for_each(|(a, b)| *a += b),
            None => out = Some(pay),
        }
    }
    out
}

/// Longest accepted high-speed connection, as a multiple of its octile span ...
pub const DETOUR_FACTOR: f64 = 2.0;
/// ... plus this slack (nm).
pub const DETOUR_SLACK_NM: f64 = 3_000_000.0;

/// `true` when lattice path `path` is longer than [`DETOUR_FACTOR`] × the octile distance
/// of its ends + [`DETOUR_SLACK_NM`] (planar length; vias add nothing).
#[must_use]
pub fn is_detour(grid: &Grid, path: &[NodeIdx]) -> bool {
    let (Some(&a), Some(&b)) = (path.first(), path.last()) else { return false };
    #[allow(clippy::cast_precision_loss)]
    let pitch = grid.pitch as f64;
    let mut len = 0.0;
    for w in path.windows(2) {
        let (p, q) = (grid.coords(w[0]), grid.coords(w[1]));
        let (dx, dy) = (p.0.abs_diff(q.0), p.1.abs_diff(q.1));
        len += if dx > 0 && dy > 0 { std::f64::consts::SQRT_2 } else { f64::from(dx + dy) };
    }
    let (p, q) = (grid.coords(a), grid.coords(b));
    let (dx, dy) = (f64::from(p.0.abs_diff(q.0)), f64::from(p.1.abs_diff(q.1)));
    let octile = dx.max(dy) + (std::f64::consts::SQRT_2 - 1.0) * dx.min(dy);
    len * pitch > DETOUR_FACTOR * octile * pitch + DETOUR_SLACK_NM
}

/// Layer changes along a lattice path: each maximal run of vertical steps at one planar
/// site is one via (a through via spans several lattice layers in one run).
#[must_use]
pub fn path_vias(grid: &Grid, path: &[NodeIdx]) -> u32 {
    let mut n = 0;
    let mut in_via = false;
    for w in path.windows(2) {
        let (a, b) = (grid.coords(w[0]), grid.coords(w[1]));
        let vertical = a.0 == b.0 && a.1 == b.1 && a.2 != b.2;
        if vertical && !in_via {
            n += 1;
        }
        in_via = vertical;
    }
    n
}

/// The lattice route of one net.
#[derive(Clone, Debug, Default)]
pub struct NetRoute {
    pub paths: Vec<Vec<NodeIdx>>,
    pub stubs: Vec<u32>,
    /// The nodes of its tracks, and those it keeps other nets' tracks off (its own among them);
    /// each list sorted, without duplicates.
    pub base: Vec<NodeIdx>,
    pub reserved: Vec<NodeIdx>,
    /// The same for vias: where it has one, on every layer it occupies, and the nodes it keeps
    /// other nets' vias off.
    pub via_base: Vec<NodeIdx>,
    pub via_reserved: Vec<NodeIdx>,
    /// What the rings of nets that keep [apart](Plan::apart) must not hold: its tracks with the
    /// nodes beside diagonal steps, and its vias.
    pub far_base: Vec<NodeIdx>,
    /// Per group of [`Plan::apart`] the net is in: its side, and the ring nodes that only
    /// nets of the other side must keep off.
    pub apart: Vec<(usize, u8, Vec<NodeIdx>)>,
    /// Deduplicated via sites (planar).
    pub vias: Vec<u32>,
    /// Deduplicated vias with their span and kind (through vias span the full stack).
    pub via_sites: Vec<ViaSite>,
    pub complete: bool,
    /// Planar bbox of reserved nodes.
    pub bbox: Option<IBox>,
}

/// Negotiation parameters.
#[derive(Clone, Debug)]
pub struct NegotiationConfig {
    pub max_iterations: u32,
    pub pres_fac_first: f32,
    pub pres_fac_mult: f32,
    pub hist_fac: f32,
    pub costs: Costs,
    pub margin: u32,
    /// Which via kinds the lattice may use.
    pub vm: ViaModel,
    /// Pour-continuity costs ([`crate::pour`]); `None` = no refillable pour.
    pub pour: Option<crate::pour::PourCosts>,
    /// Direction prices per grid layer ([`crate::lean`]; empty = no favoured direction). The
    /// batched search ignores them.
    pub lean: Vec<crate::lean::DirCosts>,
    /// Batched frozen-snapshot mode ([`crate::batch`]); `None` = per-net A*.
    pub batch: Option<crate::batch::BatchConfig>,
    /// A net in conflict at the end keeps the connections that are not (see
    /// [`crate::RouterConfig::keep_branches`]).
    pub keep_branches: bool,
    /// See [`crate::RouterConfig::fewest_give_way`].
    pub fewest_give_way: bool,
    /// See [`crate::RouterConfig::swaps`].
    pub swaps: crate::Swaps,
    /// Boards of at most this many connections are small ([`crate::lns::LnsConfig`]).
    pub small_board: usize,
    /// Stops the negotiation before its next iteration once expired.
    pub deadline: crate::deadline::Deadline,
}

/// Negotiation statistics.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct NegotiationStats {
    pub iterations: u32,
    pub batches: u32,
    pub max_batch: u32,
    pub searches: u64,
    pub overused_after_negotiation: usize,
    /// Nets that lost all their paths to other nets after negotiation, ...
    pub ripped_for_legality: usize,
    /// ... and those that lost only the connections in conflict.
    #[serde(default)]
    pub trimmed_for_legality: usize,
    /// Up to 32 lattice sites `(i, j, layer)` still overused after negotiation.
    pub overused_sites: Vec<(u32, u32, u32)>,
    /// Swaps tried for the connections the rounds left open ([`crate::Swaps`]).
    #[serde(default)]
    pub swaps: usize,
    /// Nets whose route was shortened / straightened by the smoothing pass.
    pub smoothed_nets: usize,
    /// Batched-search statistics (only in batched mode).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub batch: Option<crate::batch::BatchStats>,
}

#[derive(Clone)]
struct State {
    /// Routes currently using each stub (0/1).
    stub_used: Vec<u16>,
    /// Per node: in-use stubs of other nets conflicting with a stub ending at the node.
    sextra: Vec<u16>,
    sconf: Vec<Vec<u32>>,
    /// Stubs of the same net whose copper overlaps ([`crate::access::stub_clashes`]).
    sclash: Vec<Vec<u32>>,
    snode: Vec<NodeIdx>,
    /// Per node: nets with a track there, and nets that keep others' tracks off it.
    nb: Vec<u16>,
    occ: Vec<u16>,
    /// The same for vias.
    via_nb: Vec<u16>,
    via_occ: Vec<u16>,
    /// Vias per planar node.
    hole_nb: Vec<u16>,
    /// Per group of [`Plan::apart`].
    apart: Vec<Sides>,
    hist: Vec<f32>,
}

/// Occupancy of the two sides of a group that keeps apart, per node: nets of the side with
/// copper there, and nets of the side with a ring there against the other.
#[derive(Clone)]
struct Sides {
    nb: [Vec<u16>; 2],
    occ: [Vec<u16>; 2],
}

impl Sides {
    /// Whether copper of one side stands in a ring of the other.
    fn clash(&self, n: usize) -> bool {
        (self.nb[0][n] > 0 && self.occ[1][n] > 0) || (self.nb[1][n] > 0 && self.occ[0][n] > 0)
    }
}

fn union_box(a: IBox, b: IBox) -> IBox {
    (a.0.min(b.0), a.1.min(b.1), a.2.max(b.2), a.3.max(b.3))
}

fn inflate(b: IBox, r: u32, g: &Grid) -> IBox {
    (
        b.0.saturating_sub(r),
        b.1.saturating_sub(r),
        b.2.saturating_add(r).min(g.nx - 1),
        b.3.saturating_add(r).min(g.ny - 1),
    )
}

fn disjoint(a: IBox, b: IBox) -> bool {
    a.2 < b.0 || b.2 < a.0 || a.3 < b.1 || b.3 < a.1
}

/// Computes reserved nodes / via sites of a route.
#[allow(clippy::too_many_arguments)]
fn reserve(
    grid: &Grid,
    plan: &Plan,
    vm: &ViaModel,
    leg: &ClassLegality,
    net: NetId,
    class: usize,
    stubs: &[Stub],
    r: &mut NetRoute,
) {
    let rings = &plan.classes[class].rings;
    // Nodes round `(i, j)` on layer `l`.
    let round = |out: &mut Vec<NodeIdx>, (i, j): (u32, u32), l: u32, offs: &[(i32, i32)]| {
        out.extend(offs.iter().filter_map(|&(di, dj)| {
            let (x, y) = (i.checked_add_signed(di)?, j.checked_add_signed(dj)?);
            (x < grid.nx && y < grid.ny).then(|| grid.idx(x, y, l))
        }));
    };
    let tidy = |mut nodes: Vec<NodeIdx>| {
        nodes.sort_unstable();
        nodes.dedup();
        nodes
    };
    let (mut base, mut set) = (Vec::new(), Vec::new());
    let (mut via_base, mut via_set) = (Vec::new(), Vec::new());
    // Beside the middles of diagonal steps.
    let mut sides: Vec<NodeIdx> = Vec::new();
    let mut vias: Vec<u32> = Vec::new();
    let mut sites: Vec<ViaSite> = Vec::new();
    for path in &r.paths {
        for (k, &n) in path.iter().enumerate() {
            let (i, j, l) = grid.coords(n);
            base.push(n);
            round(&mut set, (i, j), l, &rings.track);
            round(&mut via_set, (i, j), l, &rings.track_via);
            if let Some(&m) = path.get(k + 1) {
                let (mi, mj, ml) = grid.coords(m);
                if ml != l {
                    vias.push(grid.planar(n));
                    sites.push(vm.site(leg, net, grid.planar(n), l, ml));
                } else if mi != i && mj != j {
                    sides.extend([grid.idx(mi, j, l), grid.idx(i, mj, l)]);
                    let nodes = |count| {
                        beside(grid, (i, j), (mi, mj), count).map(|(x, y)| grid.idx(x, y, l))
                    };
                    set.extend(nodes(rings.beside_track));
                    via_set.extend(nodes(rings.beside_via));
                }
            }
        }
    }
    let vias = tidy(vias);
    sites.sort_unstable();
    sites.dedup();
    for s in &sites {
        let (i, j) = (s.planar % grid.nx, s.planar / grid.nx);
        // Through vias occupy every grid layer, the others only the layers they span.
        let (lo, hi) = if s.kind == ViaKind::Through { (0, grid.nl() - 1) } else { (s.lo, s.hi) };
        for l in lo..=hi {
            via_base.push(grid.idx(i, j, l));
            round(&mut set, (i, j), l, &rings.via_track);
            round(&mut via_set, (i, j), l, &rings.via);
        }
    }
    for &s in &r.stubs {
        set.extend_from_slice(&stubs[s as usize].reserved);
        via_set.extend_from_slice(&stubs[s as usize].via_reserved);
    }
    let (base, set) = (tidy(base), tidy(set));
    let (via_base, via_set) = (tidy(via_base), tidy(via_set));
    r.apart.clear();
    r.far_base.clear();
    for (g, group) in plan.apart.iter().enumerate() {
        let Some(side) = group.side[class] else { continue };
        let tracks = tidy(base.iter().chain(&sides).copied().collect());
        let mut ring: Vec<NodeIdx> = Vec::new();
        for (nodes, radius) in [(&tracks, group.k[class]), (&via_base, group.rv[class])] {
            if radius > 0 {
                let offs = ball(radius);
                for &n in nodes {
                    let (i, j, l) = grid.coords(n);
                    round(&mut ring, (i, j), l, &offs);
                }
            }
        }
        for &s in &r.stubs {
            let own = stubs[s as usize].apart.iter().filter(|(k, _)| *k == g);
            own.for_each(|(_, nodes)| ring.extend_from_slice(nodes));
        }
        r.apart.push((g, side, tidy(ring)));
        if r.far_base.is_empty() {
            r.far_base = tidy(tracks.into_iter().chain(via_base.iter().copied()).collect());
        }
    }
    let rings = r.apart.iter().flat_map(|(_, _, ring)| ring);
    r.bbox = set.iter().chain(&via_set).chain(rings).fold(None, |acc: Option<IBox>, &n| {
        let (i, j, _) = grid.coords(n);
        Some(acc.map_or((i, j, i, j), |b| union_box(b, (i, j, i, j))))
    });
    r.base = base;
    r.reserved = set;
    r.via_base = via_base;
    r.via_reserved = via_set;
    r.vias = vias;
    r.via_sites = sites;
}

fn bump(o: &mut u16, sign: i32) {
    *o = if sign > 0 { o.saturating_add(1) } else { o.saturating_sub(1) };
}

/// Occupancy counts a route contributes to (everything but `stub_used`).
struct Counts<'a> {
    sextra: &'a mut [u16],
    nb: &'a mut [u16],
    occ: &'a mut [u16],
    via_nb: &'a mut [u16],
    via_occ: &'a mut [u16],
    hole_nb: &'a mut [u16],
}

/// Adds (`sign > 0`) or removes the occupancy of route `r` to / from `c`.
fn apply_counts(
    c: &mut Counts<'_>,
    sconf: &[Vec<u32>],
    snode: &[NodeIdx],
    r: &NetRoute,
    sign: i32,
) {
    for &s in &r.stubs {
        for &t in &sconf[s as usize] {
            bump(&mut c.sextra[snode[t as usize] as usize], sign);
        }
    }
    for &n in &r.base {
        bump(&mut c.nb[n as usize], sign);
    }
    for &n in &r.reserved {
        bump(&mut c.occ[n as usize], sign);
    }
    for &n in &r.via_base {
        bump(&mut c.via_nb[n as usize], sign);
    }
    for &n in &r.via_reserved {
        bump(&mut c.via_occ[n as usize], sign);
    }
    for &v in &r.vias {
        bump(&mut c.hole_nb[v as usize], sign);
    }
}

fn commit(st: &mut State, r: &NetRoute, sign: i32) {
    for &s in &r.stubs {
        bump(&mut st.stub_used[s as usize], sign);
    }
    for (g, side, ring) in &r.apart {
        let (sides, s) = (&mut st.apart[*g], usize::from(*side));
        r.far_base.iter().for_each(|&n| bump(&mut sides.nb[s][n as usize], sign));
        ring.iter().for_each(|&n| bump(&mut sides.occ[s][n as usize], sign));
    }
    let mut c = Counts {
        sextra: &mut st.sextra,
        nb: &mut st.nb,
        occ: &mut st.occ,
        via_nb: &mut st.via_nb,
        via_occ: &mut st.via_occ,
        hole_nb: &mut st.hole_nb,
    };
    apply_counts(&mut c, &st.sconf, &st.snode, r, sign);
}

/// Batched mode: the frozen snapshot as one net sees it -- the current occupancy without
/// the net's own previous route (what sequential rip-up and re-route would show it).
struct Snapshot {
    sextra: Vec<u16>,
    nb: Vec<u16>,
    occ: Vec<u16>,
    via_nb: Vec<u16>,
    via_occ: Vec<u16>,
    hole_nb: Vec<u16>,
}

fn snapshot_without(st: &State, own: &NetRoute) -> Snapshot {
    let mut s = Snapshot {
        sextra: st.sextra.clone(),
        nb: st.nb.clone(),
        occ: st.occ.clone(),
        via_nb: st.via_nb.clone(),
        via_occ: st.via_occ.clone(),
        hole_nb: st.hole_nb.clone(),
    };
    let mut c = Counts {
        sextra: &mut s.sextra,
        nb: &mut s.nb,
        occ: &mut s.occ,
        via_nb: &mut s.via_nb,
        via_occ: &mut s.via_occ,
        hole_nb: &mut s.hole_nb,
    };
    apply_counts(&mut c, &st.sconf, &st.snode, own, -1);
    s
}

/// A node is overused when some net has a base node there and at least two nets
/// (hence another net) hold it in a ring; or a via there is too close to another net's stub.
fn overused(st: &State, n: usize) -> bool {
    crowded(st, n) || via_crowded(st, n)
}

fn crowded(st: &State, n: usize) -> bool {
    st.nb[n] >= 1 && st.occ[n] >= 2
}

fn via_crowded(st: &State, n: usize) -> bool {
    st.via_nb[n] >= 1 && st.via_occ[n] >= 2
}

/// The nodes a route has or reserves, for tracks and for vias; some come twice.
fn held(r: &NetRoute) -> impl Iterator<Item = NodeIdx> {
    r.reserved.iter().chain(&r.via_reserved).copied()
}

/// [`overused`], or copper of one side of a group stands in a ring of the other.
fn disputed(st: &State, n: usize) -> bool {
    overused(st, n) || st.apart.iter().any(|g| g.clash(n))
}

fn stub_conflict(st: &State, s: u32) -> bool {
    st.sconf[s as usize].iter().any(|&t| st.stub_used[t as usize] > 0)
}

fn conflicts(st: &State, grid: &Grid, plan: &Plan, r: &NetRoute) -> bool {
    if r.stubs.iter().any(|&s| stub_conflict(st, s)) {
        return true;
    }
    if held(r).any(|n| overused(st, n as usize)) {
        return true;
    }
    if r.apart.iter().any(|(g, side, ring)| {
        let (sides, other) = (&st.apart[*g], usize::from(1 - *side));
        r.far_base.iter().any(|&n| sides.occ[other][n as usize] > 0)
            || ring.iter().any(|&n| sides.nb[other][n as usize] > 0)
    }) {
        return true;
    }
    r.vias.iter().any(|&v| holes_near(st, grid, plan, v) > 1)
}

/// The planar nodes whose vias would be too close to one at `v` for their holes, itself
/// included.
fn hole_sites<'a>(grid: &'a Grid, plan: &'a Plan, v: u32) -> impl Iterator<Item = u32> + 'a {
    let (i, j) = (v % grid.nx, v / grid.nx);
    plan.holes.iter().filter_map(move |&(di, dj)| {
        let (x, y) = (i.checked_add_signed(di)?, j.checked_add_signed(dj)?);
        (x < grid.nx && y < grid.ny).then_some(y * grid.nx + x)
    })
}

/// How many vias, of any net, are that close to the planar node `v`.
fn holes_near(st: &State, grid: &Grid, plan: &Plan, v: u32) -> u16 {
    hole_sites(grid, plan, v).map(|s| st.hole_nb[s as usize]).sum()
}

/// The planar nodes of vias too close to others for their holes, each with how many others.
fn crowded_holes(st: &State, grid: &Grid, plan: &Plan) -> Vec<(usize, u16)> {
    let drilled = (0u32..).zip(&st.hole_nb).filter(|(_, n)| **n > 0);
    drilled
        .map(|(v, _)| (v as usize, holes_near(st, grid, plan, v) - 1))
        .filter(|&(_, others)| others > 0)
        .collect()
}

/// A small board is swapped only where less time is left than this many times what the
/// negotiation took. With more, routing it again in other ways and orders ends better.
const ONCE_MORE: u32 = 3;

/// Rounds without progress after which a negotiation counts as stalled, the share of the nets
/// in conflict (in percent) that counts as progress, and the fewest nets for it to matter.
const STALL_ROUNDS: usize = 12;
const STALL_PROGRESS: usize = 5;
const STALL_NETS: usize = 40;

/// Whether the negotiation goes round in circles, given the nets to route in each round so
/// far: on a board without room for all of them the conflicts wander about, and the time is
/// better spent on windows. A few nets in conflict may still sort themselves out late.
fn stalled(todo: &[usize]) -> bool {
    let (before, recent) = todo.split_at(todo.len().saturating_sub(STALL_ROUNDS));
    let (Some(&best), Some(&now)) = (before.iter().min(), recent.iter().min()) else {
        return false;
    };
    let least = STALL_NETS;
    now >= least && now * 100 > best * (100 - STALL_PROGRESS)
}

/// Side and index of the nets with copper on a node, and of those with a ring there.
type Disputants = [Vec<(u8, usize)>; 2];

/// What nets can be at odds over on a node ([`clashes`]).
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Claimed {
    Track,
    Via,
}

/// Per net, the nets it shares an overused node, a hole clearance or conflicting stubs with.
fn clashes(st: &State, grid: &Grid, plan: &Plan, routes: &[NetRoute]) -> Vec<BTreeSet<usize>> {
    // Per group that keeps apart and node in dispute: the nets with copper and with rings.
    let mut apart: BTreeMap<(usize, NodeIdx), Disputants> = BTreeMap::new();
    // Users of an overused node, as tracks or as vias see it, and of vias.
    let mut users: BTreeMap<(Claimed, usize), Vec<usize>> = BTreeMap::new();
    let mut drilled: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    let mut by_stub: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for (j, r) in routes.iter().enumerate() {
        for &n in r.reserved.iter().filter(|&&n| crowded(st, n as usize)) {
            users.entry((Claimed::Track, n as usize)).or_default().push(j);
        }
        for &n in r.via_reserved.iter().filter(|&&n| via_crowded(st, n as usize)) {
            users.entry((Claimed::Via, n as usize)).or_default().push(j);
        }
        for &v in &r.vias {
            drilled.entry(v).or_default().push(j);
        }
        for (g, side, ring) in &r.apart {
            let clash = |n: &&NodeIdx| st.apart[*g].clash(**n as usize);
            for (kind, nodes) in [&r.far_base, ring].into_iter().enumerate() {
                for &n in nodes.iter().filter(clash) {
                    apart.entry((*g, n)).or_default()[kind].push((*side, j));
                }
            }
        }
        for &s in &r.stubs {
            by_stub.entry(s).or_default().push(j);
        }
    }
    let mut out = vec![BTreeSet::new(); routes.len()];
    let mut join = |a: usize, b: usize| {
        if a != b {
            out[a].insert(b);
            out[b].insert(a);
        }
    };
    for nets in users.values() {
        for (k, &a) in nets.iter().enumerate() {
            nets[k + 1..].iter().for_each(|&b| join(a, b));
        }
    }
    for (&v, nets) in &drilled {
        for others in hole_sites(grid, plan, v).filter_map(|s| drilled.get(&s)) {
            nets.iter().for_each(|&a| others.iter().for_each(|&b| join(a, b)));
        }
    }
    for [copper, rings] in apart.values() {
        for &(side, a) in copper {
            rings.iter().filter(|(s, _)| *s != side).for_each(|&(_, b)| join(a, b));
        }
    }
    for (&s, nets) in &by_stub {
        for other in st.sconf[s as usize].iter().filter_map(|t| by_stub.get(t)) {
            for &a in nets {
                other.iter().for_each(|&b| join(a, b));
            }
        }
    }
    out
}

/// Union of the self keep-outs of the stubs in `used`.
fn keepout_of(
    stubs: &[Stub],
    used: &[u32],
) -> (rustc_hash::FxHashSet<NodeIdx>, rustc_hash::FxHashSet<(NodeIdx, NodeIdx)>) {
    let nodes =
        used.iter().flat_map(|&s| stubs[s as usize].keepout_nodes.iter().copied()).collect();
    let edges =
        used.iter().flat_map(|&s| stubs[s as usize].keepout_edges.iter().copied()).collect();
    (nodes, edges)
}

/// Lattice nodes and canonical `(min, max)` planar edges covered by `paths`.
fn tree_geometry(
    paths: &[Vec<NodeIdx>],
) -> (rustc_hash::FxHashSet<NodeIdx>, rustc_hash::FxHashSet<(NodeIdx, NodeIdx)>) {
    let nodes = paths.iter().flatten().copied().collect();
    let edges =
        paths.iter().flat_map(|p| p.windows(2).map(|w| (w[0].min(w[1]), w[0].max(w[1])))).collect();
    (nodes, edges)
}

/// A terminal as seen from its lattice node.
#[derive(Copy, Clone, Debug)]
struct TerminalRef {
    island: usize,
    stub: Option<u32>,
    /// Heading into the stub (towards the pad).
    heading: Option<Dir8>,
}

/// `true` when stub `s` cannot join the stubs `used` of its net: it duplicates a break-out
/// in use (same pad and direction), or its copper runs over or crosses one of them
/// (`clash`, see [`crate::access::stub_clashes`]).
fn unusable_breakout(stubs: &[Stub], clash: &[Vec<u32>], used: &[u32], s: Option<u32>) -> bool {
    let Some(s) = s else { return false };
    let (pad, dir) = (stubs[s as usize].pad, stubs[s as usize].dir);
    used.iter().any(|&u| {
        u != s
            && ((stubs[u as usize].pad == pad
                && stubs[u as usize].dir == dir
                && !stubs[u as usize].tap
                && !stubs[s as usize].tap)
                || clash[s as usize].contains(&u))
    })
}

/// Headings into the stubs a route uses, at their terminal nodes.
fn used_stub_heads(job: &NetJob, r: &NetRoute) -> Vec<(NodeIdx, Dir8)> {
    job.islands
        .iter()
        .flatten()
        .filter(|t| match t.stub {
            Some(s) => r.stubs.contains(&s),
            // An escape end (stub-less, with a heading) in use: a path starts or ends there.
            None => {
                t.heading.is_some()
                    && r.paths.iter().any(|p| p[0] == t.node || p[p.len() - 1] == t.node)
            }
        })
        .filter_map(|t| t.heading.map(|h| (t.node, h)))
        .collect()
}

/// Search sources for pad island `pad` of a plane net: the plane terminals near it (stub-less);
/// the search runs from the plane to the pad, so the dog-bone found is the cheapest one.
fn plane_sources(job: &NetJob, pad: usize) -> Vec<Endpoint> {
    let sites = job.plane.get(pad).or(job.plane.last()).map_or(&[][..], |&i| &job.islands[i]);
    let mut out: Vec<Endpoint> = sites
        .iter()
        .filter(|t| t.stub.is_none())
        .map(|t| Endpoint { cost: 0.0, node: t.node, heading: None, forbid: 0 })
        .collect();
    out.sort_unstable_by_key(|e| e.node);
    out.dedup_by_key(|e| e.node);
    out
}

/// Search sources for the next connection of a net: every lattice node of the tree built
/// so far (with the departures that would create an acid trap forbidden) plus the
/// terminals of connected islands (arriving with their stub heading). A terminal that is not
/// part of the tree yet also costs what `standing` says ([`Ctx::standing`]).
#[allow(clippy::too_many_arguments)]
fn tree_sources(
    grid: &Grid,
    job: &NetJob,
    connected: &[bool],
    paths: &[Vec<NodeIdx>],
    stub_heads: &[(NodeIdx, Dir8)],
    blocked: &dyn Fn(Option<u32>) -> bool,
    penalty: &dyn Fn(Option<u32>) -> f32,
    standing: &dyn Fn(NodeIdx) -> Option<f32>,
) -> Vec<Endpoint> {
    let inc = crate::junction::incident(grid, paths, stub_heads);
    let mut out: Vec<Endpoint> = Vec::new();
    for (isl, ts) in job.islands.iter().enumerate() {
        if !connected[isl] {
            continue;
        }
        for t in ts.iter().filter(|t| !blocked(t.stub)) {
            let on_tree = inc.contains_key(&t.node);
            let Some(price) = (if on_tree { Some(0.0) } else { standing(t.node) }) else {
                continue;
            };
            // Starting here uses this terminal's stub, so its copper counts too.
            let mask =
                inc.get(&t.node).copied().unwrap_or(0) | t.heading.map_or(0, crate::junction::bit);
            out.push(Endpoint {
                cost: penalty(t.stub) + price,
                node: t.node,
                heading: t.heading.map(Dir8::opposite),
                forbid: crate::junction::forbidden_departures(mask),
            });
        }
    }
    for (&n, &mask) in &inc {
        out.push(Endpoint {
            cost: 0.0,
            node: n,
            heading: None,
            forbid: crate::junction::forbidden_departures(mask),
        });
    }
    out
}

/// A path joins nothing where the break-outs at its two ends exclude each other. The next
/// search knows the first of them as used and mostly finds another way; after this many such
/// paths in a row the net gives up.
const MOST_IDLE: usize = 8;

/// What [`route_one`] adds to, instead of routing the net from scratch.
#[derive(Clone, Copy)]
struct Kept<'a> {
    route: &'a NetRoute,
    /// Connections to add at most.
    most: usize,
    /// Island to start from (modulo their number) where `route` has no copper.
    start: usize,
}

#[allow(clippy::too_many_arguments)]
fn route_one(
    grid: &Grid,
    legal: &[ClassLegality],
    plan: &Plan,
    stubs: &[Stub],
    st: &State,
    job: &NetJob,
    margin: u32,
    pres_fac: f32,
    vm: &ViaModel,
    pour: Option<&crate::pour::PourCosts>,
    near: Option<&[f32]>,
    lean: &[crate::lean::DirCosts],
    own_prev: Option<&NetRoute>,
    kept: Option<Kept<'_>>,
) -> (NetRoute, u64, crate::batch::BatchStats) {
    // Batched mode (`own_prev` = the net's route in the frozen snapshot): search against
    // the snapshot without the net's own previous copper.
    let batched = own_prev.is_some();
    let snap = own_prev.map(|r| snapshot_without(st, r));
    let mut bstats = crate::batch::BatchStats::default();
    // The net's step costs, shared by its searches (the snapshot is frozen meanwhile).
    let mut tables: Option<crate::batch::Tables> = None;
    // Rings against the nets it keeps farther from.
    let far = |r: u32| if r == 0 { Vec::new() } else { ball(r) };
    let groups = plan.apart.iter().zip(&st.apart);
    let mine: Vec<_> = groups
        .filter_map(|(g, sides)| {
            let other = usize::from(1 - g.side[job.class]?);
            Some((sides, other, far(g.k[job.class]), far(g.rv[job.class])))
        })
        .collect();
    let apart: Vec<ApartView<'_>> = mine
        .iter()
        .map(|(sides, other, k_offs, rv_offs)| ApartView {
            occ: &sides.occ[*other],
            nb: &sides.nb[*other],
            k_offs,
            rv_offs,
        })
        .collect();
    let no_nodes = rustc_hash::FxHashSet::default();
    let no_edges = rustc_hash::FxHashSet::default();
    let base = Ctx {
        own_nodes: &no_nodes,
        own_edges: &no_edges,
        grid,
        leg: &legal[job.class],
        occ: snap.as_ref().map_or(&st.occ, |s| &s.occ),
        nb: snap.as_ref().map_or(&st.nb, |s| &s.nb),
        sextra: snap.as_ref().map_or(&st.sextra, |s| &s.sextra),
        via_nb: snap.as_ref().map_or(&st.via_nb, |s| &s.via_nb),
        via_occ: snap.as_ref().map_or(&st.via_occ, |s| &s.via_occ),
        hole_nb: snap.as_ref().map_or(&st.hole_nb, |s| &s.hole_nb),
        apart: &apart,
        hist: &st.hist,
        pres_fac: if pres_fac.is_infinite() { 1.0 } else { pres_fac * job.cong_scale.max(0.0) },
        costs: job.costs,
        net: job.net,
        region: inflate(job.tbox, margin, grid),
        rings: &plan.classes[job.class].rings,
        holes: &plan.holes,
        vm,
        pour: pour.map(|c| crate::pour::PourView::new(c, job.net)),
        near,
        lean,
        via_gap: u8::try_from(plan.via_gap.min(7)).unwrap_or(7),
        layer_mul: &job.layer_mul,
        hist_scale: job.cong_scale.max(0.0),
        no_via: job.no_via,
        free_only: pres_fac.is_infinite(),
        ahead: &[],
    };
    // node → (island, stub, heading into the stub) for every terminal.
    let mut term_of: FxHashMap<NodeIdx, Vec<TerminalRef>> = FxHashMap::default();
    for (isl, ts) in job.islands.iter().enumerate() {
        for t in ts {
            term_of.entry(t.node).or_default().push(TerminalRef {
                island: isl,
                stub: t.stub,
                heading: t.heading,
            });
        }
    }
    let mut route = NetRoute::default();
    let mut connected = vec![false; job.islands.len()];
    if job.plane.is_empty() {
        connected[kept.map_or(0, |k| k.start % job.islands.len())] = true;
    } else {
        for &i in &job.plane {
            connected[i] = true;
        }
    }
    let mut searches = 0u64;
    let mut used_stubs: Vec<u32> = Vec::new();
    // Stub headings at terminals whose stub is part of the route (copper leaves there).
    let mut stub_heads: Vec<(NodeIdx, Dir8)> = Vec::new();
    let mut vias_used = 0u32;
    let most = kept.map_or(usize::MAX, |k| k.most);
    if let Some(r) = kept.map(|k| k.route).filter(|r| !r.paths.is_empty()) {
        connected.fill(false);
        job.plane.iter().for_each(|&i| connected[i] = true);
        joined_islands(job, r).into_iter().for_each(|i| connected[i] = true);
        used_stubs.clone_from(&r.stubs);
        stub_heads = used_stub_heads(job, r);
        route.paths.clone_from(&r.paths);
        vias_used = r.paths.iter().map(|p| path_vias(grid, p)).sum();
    }
    // Attaches the terminals at lattice node `n` whose islands satisfy `want`: a stub
    // becomes copper only if it does not duplicate a break-out in use and meets every copper
    // direction already at `n` (`mask`) at ≥ 90° (no acid trap). Returns the islands
    // actually connected.
    let attach = |n: NodeIdx,
                  want: &dyn Fn(usize) -> bool,
                  mut mask: crate::junction::DirMask,
                  used: &mut Vec<u32>,
                  heads: &mut Vec<(NodeIdx, Dir8)>|
     -> Vec<usize> {
        let mut got = Vec::new();
        for t in term_of.get(&n).map_or(&[][..], Vec::as_slice) {
            let Some(s) = t.stub else {
                // A plane terminal: arriving there joins the pour, no copper to add. An
                // escape end carries a heading: the other copper must not meet it at an
                // acute angle (acid trap).
                if !want(t.island) {
                    continue;
                }
                if let Some(h) = t.heading {
                    if crate::junction::forbidden_departures(mask) & crate::junction::bit(h) != 0 {
                        continue;
                    }
                    mask |= crate::junction::bit(h);
                    heads.push((n, h));
                }
                got.push(t.island);
                continue;
            };
            if !want(t.island) || unusable_breakout(stubs, &st.sclash, used, Some(s)) {
                continue;
            }
            if let Some(h) = t.heading {
                if crate::junction::forbidden_departures(mask) & crate::junction::bit(h) != 0 {
                    continue;
                }
                mask |= crate::junction::bit(h);
                heads.push((n, h));
            }
            used.push(s);
            got.push(t.island);
        }
        got
    };
    let before = route.paths.len();
    // Where nothing leads on from the tree, the islands left over may still join each other:
    // one that is shut in must not cost the net the rest. `given_up` are those of earlier
    // trees; the one being grown has the paths and stub headings from `tree` on.
    let single = kept.is_some_and(|k| !k.route.paths.is_empty());
    let mut given_up = vec![false; job.islands.len()];
    let mut tree = (0usize, 0usize);
    // Paths in a row that joined nothing ([`MOST_IDLE`]).
    let mut idle = 0;
    while route.paths.len() - before < most {
        let remaining: Vec<usize> =
            (0..job.islands.len()).filter(|&i| !connected[i] && !given_up[i]).collect();
        if remaining.is_empty() {
            break;
        }
        // Pads that look for their plane go one by one, each from the sites near it.
        let start = kept.map_or(0, |k| k.start);
        let goal = (!job.plane.is_empty()).then(|| remaining[start % remaining.len()]);
        let wanted = |i: usize| goal.map_or_else(|| !connected[i] && !given_up[i], |g| g == i);
        let tbox = remaining
            .iter()
            .filter(|&&i| wanted(i))
            .flat_map(|&isl| job.islands[isl].iter())
            .map(|t| {
                let (i, j, _) = grid.coords(t.node);
                (i, j, i, j)
            })
            .reduce(union_box)
            .unwrap_or(job.tbox);
        // Break-outs in use are copper of this net: later paths must not run over them,
        // and a candidate stub whose area the tree already covers can no longer be used.
        let (mut own_nodes, mut own_edges) = keepout_of(stubs, &used_stubs);
        own_nodes.extend(job.fixed_nodes.iter().copied());
        own_edges.extend(job.fixed_edges.iter().copied());
        // Copper of earlier trees: meeting it could only make an acid trap.
        let (nodes, edges) = tree_geometry(&route.paths[..tree.0]);
        own_nodes.extend(nodes);
        own_edges.extend(edges);
        // A spent via budget forbids layer changes for the rest of the net.
        let left = job.via_budget.map(|b| b.saturating_sub(vias_used));
        let ctx = Ctx {
            own_nodes: &own_nodes,
            own_edges: &own_edges,
            no_via: base.no_via || left == Some(0),
            ..base
        };
        let (tree_nodes, tree_edges) = tree_geometry(&route.paths);
        let blocked = |s: Option<u32>| {
            unusable_breakout(stubs, &st.sclash, &used_stubs, s)
                || s.is_some_and(|s| {
                    let st = &stubs[s as usize];
                    st.keepout_nodes.iter().any(|n| tree_nodes.contains(n))
                        || st.keepout_edges.iter().any(|e| tree_edges.contains(e))
                })
        };
        // Aesthetics yield to completion as negotiation pressure grows: kinked break-outs
        // are strongly discouraged early and accepted only where nets keep fighting.
        let stub_costs = Costs { kink: job.costs.kink / pres_fac.max(1.0), ..job.costs };
        let penalty = |st: Option<u32>| {
            st.filter(|s| !used_stubs.contains(s)).map_or(0.0, |s| {
                let stub = &stubs[s as usize];
                // A via in a pad costs a via, and more if it must be filled and capped.
                stub_penalty(&stub_costs, stub.bend, stub.kink || stub.neck.is_some(), stub.entry)
                    + match (stub.is_via(), stub.capped) {
                        (false, _) => 0.0,
                        (true, false) => job.costs.via,
                        (true, true) => job.costs.via * job.costs.pad_via,
                    }
            })
        };
        let mut sources = goal.map_or_else(Vec::new, |g| plane_sources(job, g));
        if job.plane.is_empty() || !route.paths.is_empty() {
            // Pads that look for their plane together may also join the copper of each other.
            // A via of its own is the better supply, so that costs as much as another via,
            // but as with kinked break-outs only until nets keep fighting for the room.
            let (shared, mut pads) = (!job.plane.is_empty(), connected.clone());
            job.plane.iter().for_each(|&i| pads[i] = false);
            let extra = if shared { job.costs.via / pres_fac.max(1.0) } else { 0.0 };
            let price = |n: NodeIdx| ctx.standing(n);
            let (paths, heads) = (&route.paths[tree.0..], &stub_heads[tree.1..]);
            let from = tree_sources(grid, job, &pads, paths, heads, &blocked, &penalty, &price);
            sources.extend(from.into_iter().map(|e| Endpoint { cost: e.cost + extra, ..e }));
        }
        // Targets: terminals of unconnected islands; the route must continue into the stub.
        let target = |n: NodeIdx| {
            term_of.get(&n).and_then(|v| {
                v.iter()
                    .find(|t| wanted(t.island) && !blocked(t.stub))
                    .map(|t| TargetInfo { heading: t.heading, cost: penalty(t.stub) })
            })
        };
        searches += 1;
        // The target set is fixed during one search: evaluate it once per terminal node
        // (`target` is pure) instead of on every relaxation.
        let tmap: FxHashMap<NodeIdx, TargetInfo> =
            term_of.keys().filter_map(|&n| target(n).map(|t| (n, t))).collect();
        let target_now = |n: NodeIdx| tmap.get(&n).copied();
        let nodes = term_of.iter().flat_map(|(&n, v)| {
            let mine = v.iter().filter(|t| wanted(t.island) && !blocked(t.stub));
            mine.map(move |t| (t.island, n))
        });
        let ahead = crate::search::boxes(grid, nodes);
        let ctx = Ctx { ahead: &ahead, ..ctx };
        let boxed_in = ctx.free_only && {
            let goals = tmap.iter().map(|(&n, t)| (n, t.heading));
            crate::search::boxed_in(&ctx, &sources, goals, swap::LOOK)
        };
        let found = if boxed_in {
            None
        } else if batched {
            let tlist: Vec<(NodeIdx, TargetInfo)> = tmap.iter().map(|(&n, &t)| (n, t)).collect();
            let o = crate::batch::search(&ctx, &sources, &tlist, tbox, &mut tables);
            if o.fallback {
                bstats.fallbacks += 1;
            } else {
                bstats.searches += 1;
                bstats.rounds_total += u64::from(o.rounds);
                bstats.rounds_max = bstats.rounds_max.max(o.rounds);
                bstats.peak_bytes = bstats.peak_bytes.max(o.bytes);
            }
            o.path
        } else {
            astar(&ctx, &sources, &target_now, tbox)
        };
        let found = match (found, left) {
            // Over budget: the same connection without layer changes, or none at all.
            (Some(p), Some(l)) if path_vias(grid, &p) > l => {
                searches += 1;
                let flat = Ctx { no_via: true, ..ctx };
                let tlist: Vec<(NodeIdx, TargetInfo)> =
                    tmap.iter().map(|(&n, &t)| (n, t)).collect();
                if batched {
                    crate::batch::search(&flat, &sources, &tlist, tbox, &mut tables).path
                } else {
                    astar(&flat, &sources, &target_now, tbox)
                }
            }
            (f, _) => f,
        };
        let Some(path) = found else {
            if let Some(pad) = goal {
                given_up[pad] = true;
                continue;
            }
            // A swap adds to one tree only.
            if single || remaining.len() < 2 || (kept.is_some() && !route.paths.is_empty()) {
                break;
            }
            for (g, c) in given_up.iter_mut().zip(&mut connected) {
                *g |= std::mem::take(c);
            }
            connected[remaining[0]] = true;
            tree = (route.paths.len(), stub_heads.len());
            continue;
        };
        if job.detour_cap && is_detour(grid, &path) {
            let Some(pad) = goal else { break };
            given_up[pad] = true;
            continue;
        }
        vias_used += path_vias(grid, &path);
        let (start, end) = (path[0], path[path.len() - 1]);
        let conn_now = connected.clone();
        // Starting on existing tree copper needs no stub; starting at a bare terminal does.
        if !tree_nodes.contains(&start) {
            let out_dir = path.windows(2).find_map(|w| crate::junction::step_dir(grid, w[0], w[1]));
            let mask = out_dir.map_or(0, crate::junction::bit);
            attach(start, &|isl| conn_now[isl], mask, &mut used_stubs, &mut stub_heads);
        }
        // Copper already leaving the end node: the path's last step (reversed), existing tree
        // copper and stubs attached there.
        let back = path.windows(2).rev().find_map(|w| crate::junction::step_dir(grid, w[1], w[0]));
        let inc = crate::junction::incident(grid, &route.paths, &stub_heads);
        let mask = inc.get(&end).copied().unwrap_or(0) | back.map_or(0, crate::junction::bit);
        let reached = attach(end, &|isl| !conn_now[isl], mask, &mut used_stubs, &mut stub_heads);
        idle = if reached.is_empty() { idle + 1 } else { 0 };
        for isl in reached {
            connected[isl] = true;
        }
        route.paths.push(path);
        if idle > MOST_IDLE {
            let Some(pad) = goal else { break };
            (given_up[pad], idle) = (true, 0);
        }
    }
    route.complete = connected.iter().all(|&c| c);
    used_stubs.sort_unstable();
    used_stubs.dedup();
    route.stubs = used_stubs;
    reserve(grid, plan, vm, &legal[job.class], job.net, job.class, stubs, &mut route);
    (route, searches, bstats)
}

/// Islands of `job` that the paths of `r` end at.
fn joined_islands(job: &NetJob, r: &NetRoute) -> Vec<usize> {
    let at =
        |t: &Terminal| t.stub.map_or_else(|| ends_at(&r.paths, t.node), |s| r.stubs.contains(&s));
    (0..job.islands.len()).filter(|&i| job.islands[i].iter().any(at)).collect()
}

/// Does a path of `paths` start or end at `node`?
fn ends_at(paths: &[Vec<NodeIdx>], node: NodeIdx) -> bool {
    paths.iter().any(|p| p[0] == node || p[p.len() - 1] == node)
}

/// The paths of `r` that stay when those in conflict go: `clash` judges a path with the
/// stubs at its ends. A path that branched off one that goes hangs in the air, so it goes
/// too, unless it starts at a pad.
fn clear_paths(
    job: &NetJob,
    r: &NetRoute,
    snode: &[NodeIdx],
    clash: impl Fn(Vec<NodeIdx>, Vec<u32>) -> bool,
) -> Vec<Vec<NodeIdx>> {
    let at_pad = |n: NodeIdx| {
        r.stubs.iter().any(|&s| snode[s as usize] == n)
            || job.islands.iter().flatten().any(|t| t.stub.is_none() && t.node == n)
    };
    let mut kept: Vec<Vec<NodeIdx>> = Vec::new();
    for p in &r.paths {
        let used = r.stubs.iter().copied();
        let used = used.filter(|&s| ends_at(std::slice::from_ref(p), snode[s as usize]));
        let held = at_pad(p[0]) || kept.iter().any(|k| k.contains(&p[0]));
        if held && !clash(p.clone(), used.collect()) {
            kept.push(p.clone());
        }
    }
    kept
}

/// Runs PathFinder. Returns one route per job (empty and `complete = false` for nets
/// that had to be dropped) and statistics. Post-condition (INV-ROUTE-1): no base node of
/// one net lies in a ring of another net, and no hole-channel cell holds two vias.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn negotiate(
    grid: &Grid,
    legal: &[ClassLegality],
    plan: &Plan,
    jobs: &[NetJob],
    stubs: &[Stub],
    stub_conflicts: &[Vec<u32>],
    cfg: &NegotiationConfig,
    order: &[usize],
) -> (Vec<NetRoute>, NegotiationStats) {
    let began = std::time::Instant::now();
    let mut st = State {
        stub_used: vec![0; stubs.len()],
        sextra: vec![0; grid.len()],
        sconf: stub_conflicts.to_vec(),
        sclash: crate::access::stub_clashes(stubs),
        snode: stubs.iter().map(|s| s.node).collect(),
        nb: vec![0; grid.len()],
        occ: vec![0; grid.len()],
        via_nb: vec![0; grid.len()],
        via_occ: vec![0; grid.len()],
        hole_nb: vec![0; grid.plane()],
        apart: plan
            .apart
            .iter()
            .map(|_| {
                let zeros = || [vec![0; grid.len()], vec![0; grid.len()]];
                Sides { nb: zeros(), occ: zeros() }
            })
            .collect(),
        hist: vec![0.0; grid.len()],
    };
    let mut routes: Vec<NetRoute> = vec![NetRoute::default(); jobs.len()];
    let mut margins: Vec<u32> = vec![cfg.batch.map_or(cfg.margin, |b| b.margin); jobs.len()];
    let mut bstats = cfg.batch.map(|_| crate::batch::BatchStats::default());
    let mut attempted: Vec<bool> = vec![false; jobs.len()];
    let mut stats = NegotiationStats::default();
    let rho = plan.max_radius() + 1;
    // A fast net with a gap in its plane near its straight way sees the way round it too.
    if let Some(pour) = cfg.pour.as_ref() {
        for (m, job) in margins.iter_mut().zip(jobs) {
            if pour.has_gap(grid, job.net, inflate(job.tbox, *m, grid)) {
                *m = (*m).max(crate::pour::way_round(grid));
            }
        }
    }
    // A net that should stay beside another sees the way over to it.
    for (m, job) in margins.iter_mut().zip(jobs) {
        for b in &job.beside {
            let (i0, j0, i1, j1) = job.tbox;
            let boxes = jobs.iter().filter(|o| o.net == b.net).map(|o| o.tbox);
            let fixed = b.fixed.iter().map(|n| (n % grid.nx, n / grid.nx));
            for (a0, b0, a1, b1) in boxes.chain(fixed.map(|(i, j)| (i, j, i, j))) {
                let away = [i0.saturating_sub(a0), j0.saturating_sub(b0)];
                let away = away.into_iter().chain([a1.saturating_sub(i1), b1.saturating_sub(j1)]);
                *m = (*m).max(away.max().unwrap_or(0) + cfg.margin);
            }
        }
    }
    let full_margin = grid.nx.max(grid.ny);
    let mut pres_fac = cfg.pres_fac_first;
    let mut rounds: Vec<usize> = Vec::new();
    // Swaps get more out of the second half of a short time than more rounds do.
    let half = (cfg.swaps != crate::Swaps::Off).then(|| cfg.deadline.half());
    for iter in 0..cfg.max_iterations {
        let late = || cfg.deadline.expired() || half.as_ref().is_some_and(|h| h.wraps_up());
        if iter > 0 && late() {
            tracing::warn!(iter, "deadline reached: negotiation stops early");
            break;
        }
        if iter > 0 && iter % 10 == 0 {
            tracing::info!(iter, "negotiation");
        }
        let todo: Vec<usize> = order
            .iter()
            .copied()
            .filter(|&j| {
                !attempted[j] || !routes[j].complete || conflicts(&st, grid, plan, &routes[j])
            })
            .filter(|&j| {
                !(attempted[j]
                    && !routes[j].complete
                    && margins[j] > full_margin
                    && !conflicts(&st, grid, plan, &routes[j]))
            })
            .collect();
        rounds.push(todo.len());
        if todo.is_empty() || (cfg.fewest_give_way && stalled(&rounds)) {
            break;
        }
        stats.iterations = iter + 1;
        crate::progress::detail(|| {
            format!(
                "negotiating, round {}: {} of {} nets to route",
                iter + 1,
                todo.len(),
                jobs.len()
            )
        });
        // Greedy order-preserving batches of mutually independent nets.
        let mut k = 0;
        while k < todo.len() {
            let mut batch: Vec<usize> = Vec::new();
            let mut boxes: Vec<IBox> = Vec::new();
            while k < todo.len() {
                let j = todo[k];
                if let Some(bc) = cfg.batch {
                    // Batched mode: a fixed number of nets per frozen snapshot, overlapping
                    // or not (conflicts are negotiated away in later iterations).
                    if batch.len() >= bc.size.max(1) as usize {
                        break;
                    }
                    batch.push(j);
                    k += 1;
                    continue;
                }
                let mut fb = inflate(jobs[j].tbox, margins[j].saturating_add(rho), grid);
                if let Some(b) = routes[j].bbox {
                    fb = union_box(fb, inflate(b, rho, grid));
                }
                if boxes.iter().all(|&b| disjoint(b, fb)) {
                    batch.push(j);
                    boxes.push(fb);
                    k += 1;
                } else {
                    break;
                }
            }
            stats.batches += 1;
            stats.max_batch = stats.max_batch.max(u32::try_from(batch.len()).unwrap_or(u32::MAX));
            // Sequential batches rip their nets up before searching; batched mode keeps the
            // snapshot frozen (each net excludes only its own previous route).
            if cfg.batch.is_none() {
                for &j in &batch {
                    let old = std::mem::take(&mut routes[j]);
                    commit(&mut st, &old, -1);
                }
            }
            if let Some(b) = bstats.as_mut() {
                b.batches += 1;
            }
            let results: Vec<(NetRoute, u64, crate::batch::BatchStats)> = batch
                .par_iter()
                .map(|&j| {
                    let near = near_field(grid, jobs, &routes, j);
                    route_one(
                        grid,
                        legal,
                        plan,
                        stubs,
                        &st,
                        &jobs[j],
                        margins[j],
                        pres_fac,
                        &cfg.vm,
                        cfg.pour.as_ref(),
                        near.as_deref(),
                        &cfg.lean,
                        cfg.batch.map(|_| &routes[j]),
                        None,
                    )
                })
                .collect();
            for (&j, (r, s, bs)) in batch.iter().zip(results) {
                stats.searches += s;
                if let Some(b) = bstats.as_mut() {
                    b.merge(&bs);
                    let old = std::mem::take(&mut routes[j]);
                    commit(&mut st, &old, -1);
                }
                commit(&mut st, &r, 1);
                attempted[j] = true;
                if !r.complete {
                    margins[j] = margins[j].saturating_mul(3).max(margins[j].saturating_add(8));
                }
                routes[j] = r;
            }
        }
        // History on terminals whose stub conflicts with another net's stub.
        for (sidx, &used) in st.stub_used.clone().iter().enumerate() {
            if used > 0 && stub_conflict(&st, u32::try_from(sidx).unwrap_or(u32::MAX)) {
                let n = st.snode[sidx] as usize;
                st.hist[n] += cfg.hist_fac;
            }
        }
        // History update on overused resources.
        for n in 0..st.occ.len() {
            if overused(&st, n) {
                let others = st.occ[n].max(st.via_occ[n]) - 1;
                st.hist[n] += cfg.hist_fac * f32::from(others);
            }
            if st.apart.iter().any(|g| g.clash(n)) {
                st.hist[n] += cfg.hist_fac;
            }
        }
        let plane = grid.plane();
        for (v, others) in crowded_holes(&st, grid, plan) {
            for l in 0..grid.layers.len() {
                st.hist[l * plane + v] += cfg.hist_fac * f32::from(others);
            }
        }
        pres_fac *= cfg.pres_fac_mult;
    }
    stats.batch = bstats;
    stats.overused_after_negotiation = (0..st.occ.len()).filter(|&n| disputed(&st, n)).count()
        + (0..st.stub_used.len())
            .filter(|&k| {
                st.stub_used[k] > 0 && stub_conflict(&st, u32::try_from(k).unwrap_or(u32::MAX))
            })
            .count()
        + crowded_holes(&st, grid, plan).len();
    stats.overused_sites = (0..st.occ.len())
        .filter(|&n| disputed(&st, n))
        .take(32)
        .map(|n| grid.coords(u32::try_from(n).unwrap_or(u32::MAX)))
        .collect();
    // Legalisation: from the lowest priority up, conflicting nets give up their routes, or
    // only the connections in conflict (and those that hang on them), until no resource is
    // shared.
    // Ordinary signals before drops to a plane: a pad has few places for its via, while a
    // signal may find another way in a window later. Critical nets give way last.
    let mut last: Vec<usize> = order.iter().rev().copied().collect();
    last.sort_by_key(|&j| match jobs[j].tier {
        0 | 1 => 2,
        _ => u8::from(!jobs[j].plane.is_empty()),
    });
    // The fewest connections go ([`giveway::cover`]); where that does not decide, that order.
    let claims: Vec<Claim> = jobs
        .iter()
        .zip(&routes)
        .map(|(job, r)| Claim { critical: job.tier <= 1, routed: r.paths.len() })
        .collect();
    let mut giving = if cfg.fewest_give_way {
        giveway::cover(&clashes(&st, grid, plan, &routes), &claims, &last)
    } else {
        Vec::new()
    };
    // A net can also be in conflict on its own (two of its vias too close for their holes).
    let picked: FxHashSet<usize> = giving.iter().copied().collect();
    giving.extend(last.into_iter().filter(|j| !picked.contains(j)));
    for &j in &giving {
        if routes[j].paths.is_empty() || !conflicts(&st, grid, plan, &routes[j]) {
            continue;
        }
        let (job, old) = (&jobs[j], std::mem::take(&mut routes[j]));
        let sized = |r: &mut NetRoute| {
            reserve(grid, plan, &cfg.vm, &legal[job.class], job.net, job.class, stubs, r);
        };
        let mut left = old.clone();
        left.paths = clear_paths(job, &old, &st.snode, |path, used| {
            if !cfg.keep_branches {
                return true;
            }
            let mut one = NetRoute { paths: vec![path], stubs: used, ..NetRoute::default() };
            sized(&mut one);
            conflicts(&st, grid, plan, &one)
        });
        left.stubs.retain(|&s| ends_at(&left.paths, st.snode[s as usize]));
        left.complete = false;
        sized(&mut left);
        commit(&mut st, &old, -1);
        commit(&mut st, &left, 1);
        if left.paths.is_empty() || conflicts(&st, grid, plan, &left) {
            commit(&mut st, &left, -1);
            stats.ripped_for_legality += 1;
        } else {
            stats.trimmed_for_legality += 1;
            routes[j] = left;
        }
    }
    let swaps = match cfg.swaps {
        crate::Swaps::Off => false,
        crate::Swaps::Timed => {
            let connections: usize = jobs.iter().map(|j| j.islands.len().max(1) - 1).sum();
            cfg.deadline.is_timed()
                && (connections > cfg.small_board
                    || cfg.deadline.short_of(began.elapsed() * ONCE_MORE))
        }
        crate::Swaps::Always => true,
    };
    if swaps {
        let problem = swap::Problem { grid, legal, plan, jobs, stubs, cfg };
        (st, stats.swaps) = swap::improve(&problem, &margins, order, st, &mut routes);
    }
    // Smoothing: straighten each route on the lattice; keep only conflict-free results.
    for _pass in 0..2 {
        for &j in order {
            if routes[j].paths.is_empty() {
                continue;
            }
            let job = &jobs[j];
            let pins: rustc_hash::FxHashSet<NodeIdx> =
                routes[j].paths.iter().flat_map(|p| [p[0], p[p.len() - 1]]).collect();
            let heads = used_stub_heads(job, &routes[j]);
            let head_at = |n: NodeIdx| heads.iter().find(|&&(m, _)| m == n).map(|&(_, h)| h);
            let near = near_field(grid, jobs, &routes, j);
            let fixed = (!job.fixed_nodes.is_empty() || !job.fixed_edges.is_empty()).then(|| {
                let nodes: FxHashSet<NodeIdx> = job.fixed_nodes.iter().copied().collect();
                let edges: FxHashSet<(NodeIdx, NodeIdx)> =
                    job.fixed_edges.iter().copied().collect();
                (nodes, edges)
            });
            // The search kept off the copper the net already has; so must the shortcuts.
            let runs_over = |p: &[NodeIdx]| {
                fixed.as_ref().is_some_and(|(nodes, edges)| {
                    p.windows(2).any(|w| {
                        nodes.contains(&w[1]) || edges.contains(&(w[0].min(w[1]), w[0].max(w[1])))
                    })
                })
            };
            let mut cand = routes[j].clone();
            cand.paths = routes[j]
                .paths
                .iter()
                .map(|p| {
                    let short = crate::smooth::smooth_path(
                        grid,
                        &legal[job.class],
                        job.net,
                        p,
                        &|n| pins.contains(&n),
                        &job.costs,
                        head_at(p[0]).map(Dir8::opposite),
                        head_at(p[p.len() - 1]),
                        cfg.pour.as_ref().map(|c| crate::pour::PourView::new(c, job.net)),
                        near.as_deref(),
                    );
                    if runs_over(&short) { p.clone() } else { short }
                })
                .collect();
            // Never trade a jog for an acid trap.
            if crate::junction::has_acute_or_overlap(grid, &cand.paths, &heads) {
                continue;
            }
            if cand.paths == routes[j].paths {
                continue;
            }
            reserve(grid, plan, &cfg.vm, &legal[job.class], job.net, job.class, stubs, &mut cand);
            commit(&mut st, &routes[j], -1);
            commit(&mut st, &cand, 1);
            if conflicts(&st, grid, plan, &cand) {
                commit(&mut st, &cand, -1);
                commit(&mut st, &routes[j], 1);
            } else {
                routes[j] = cand;
                stats.smoothed_nets += 1;
            }
        }
    }
    debug_assert!(
        (0..st.occ.len()).all(|n| !disputed(&st, n)) && crowded_holes(&st, grid, plan).is_empty()
    );
    (routes, stats)
}

#[cfg(test)]
mod tests {
    use super::{STALL_ROUNDS, stalled};

    #[test]
    fn a_negotiation_without_progress_stalls() {
        let mut todo = vec![300, 200, 150, 130];
        assert!(!stalled(&todo));
        for k in 0..STALL_ROUNDS {
            assert!(!stalled(&todo), "after {k} rounds without progress");
            todo.push(128 + k % 5);
        }
        assert!(stalled(&todo));
        todo.push(120);
        assert!(!stalled(&todo), "moving again");
    }

    #[test]
    fn a_few_nets_in_conflict_may_take_all_rounds() {
        assert!(!stalled(&[30; 49]));
    }
}
