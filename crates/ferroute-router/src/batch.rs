// SPDX-License-Identifier: AGPL-3.0-only
//! Batched, GPU-shaped path search (task #7, stage 1: CPU reference).
//!
//! Opt-in negotiation mode ([`BatchConfig`], `--batch <size>`): within one PathFinder
//! iteration, nets are taken in the iteration's order in batches of a fixed size; every net
//! of a batch is searched against the **frozen** occupancy / history / present-cost
//! snapshot taken at the start of the batch, minus the net's own previous route (what a
//! sequential rip-up would show it; batch members still see each other's previous
//! routes, which breaks the symmetric oscillation of a snapshot with the whole batch
//! ripped up), and the results are committed afterwards in batch order (PathFinder with
//! frozen congestion, as in parallel FPGA routers). Nets are searched in parallel (rayon);
//! nothing a search reads is written during the batch, so results never depend on the
//! thread count (INV-DET-1). With size 1 the outcome equals sequential exact search.
//!
//! ## The integer search graph (the contract the WGSL kernel reproduces)
//!
//! * **Window:** the search region `ctx.region` (net bbox inflated by the batch margin),
//!   all lattice layers. Local node `x = (l·h + jj)·w + ii`.
//! * **State:** `s = x·18 + a`, arrival `a = 2·hd + via` with `hd` the heading the node was
//!   entered with (`Dir8::index`, 8 = none) and `via` whether it was entered by a via.
//! * **Costs:** fixed point, `1` cost unit = [`SCALE`] = 256. Every f32 term of the
//!   existing policy (`search::Costs`, [`turn_cost`], `stub_penalty`, congestion and
//!   history terms, pour penalties) is evaluated exactly as `search::astar` evaluates it and
//!   quantised once per net and snapshot ([`Tables`]) with [`quantise`] (round half up, saturating at
//!   `u32::MAX − 1`; `u32::MAX` = illegal). Edge costs are `u32`, distances `u64`. No float
//!   arithmetic happens in the search itself; all costs are non-negative (INV-COST-1).
//!   - planar step into `x` heading `d` from arrival `a` at `x − δ(d)`:
//!     `pc[x·8 + d] + bendq[a][d]`, where `pc` is the quantised
//!     `len · lmul · (1 + hist_scale·hist + pour) · (1 + pres·cong)` and `bendq` the quantised
//!     bend (`turn_cost`, plus `via_turn` when arriving by via and bending);
//!   - via landing at `x` (layer `ll`) from `(x@l, hd, 0)`, `l ≠ ll`: `vc[x]` (through vias;
//!     the heading survives the via);
//!   - target nodes are absorbing (never expanded); finishing at target state `(x, a)` costs
//!     `bendq[a][t.heading]` (0 without a heading) `+ q(t.cost)`.
//!   - sources are virtual: their first steps (minus the `forbid` departures) seed the field.
//! * **Legality:** only the existing exact tables (`ClassLegality`, own stub keep-outs, layer
//!   factors); no new geometry decision (INV-GEOM-1, INV-ROUTE-1).
//! * **Field:** exact single-source shortest distances, computed by [`sweep_field`] —
//!   GAMER-style rounds of four directional wavefront sweeps (`+i, −i, +j, −j`; each column
//!   or row step reads only the previous column/row and is embarrassingly parallel) plus
//!   via relaxation per column, repeated until a round changes nothing. Integer costs ⇒ the
//!   fixed point is unique and equal to [`dijkstra_field`] (the test oracle). The search
//!   runs [`sweep_field_pruned`]: the same sweeps, writing a value only while it plus an
//!   admissible, consistent octile bound to the target box stays within the best terminal
//!   total found so far (read per line step). That never touches a state of an optimal
//!   path, so the terminal and the backtrace equal those of the exact field.
//! * **Backtrace:** from the cheapest terminal (ties: zero-length source first, then the
//!   lowest state index), each state takes the seed if it is tight, else the tight
//!   predecessor with the lowest state index.
//!
//! Spans (blind/buried/micro vias) are not modelled yet: such searches, and windows above
//! [`MAX_STATES`], fall back to `search::astar` and are counted in [`BatchStats`].

use crate::grid::{NodeIdx, forward_slot};
use crate::legality::allows;
use crate::search::{Ctx, Endpoint, TargetInfo, turn_cost};
use ferroute_geom::Dir8;
use serde::{Deserialize, Serialize};

/// Batched negotiation parameters (`RouterConfig::batch`).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct BatchConfig {
    /// Nets per batch (searched against one frozen snapshot).
    pub size: u32,
    /// Initial search-window margin around a net's terminals (lattice steps).
    pub margin: u32,
}

impl Default for BatchConfig {
    fn default() -> Self {
        Self { size: 8, margin: 8 }
    }
}

/// Batched-search statistics (deterministic).
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct BatchStats {
    /// Frozen-snapshot batches.
    pub batches: u64,
    /// Searches answered by the sweep field.
    pub searches: u64,
    /// Searches that fell back to A* (spans enabled or window too large).
    pub fallbacks: u64,
    /// Sum / maximum of sweep rounds (each = four directional sweeps) until convergence,
    /// including the final round that changed nothing.
    pub rounds_total: u64,
    pub rounds_max: u32,
    /// Largest per-search memory (distance field + cost tables), bytes.
    pub peak_bytes: u64,
}

impl BatchStats {
    /// Adds `o` into `self`.
    pub fn merge(&mut self, o: &Self) {
        self.batches += o.batches;
        self.searches += o.searches;
        self.fallbacks += o.fallbacks;
        self.rounds_total += o.rounds_total;
        self.rounds_max = self.rounds_max.max(o.rounds_max);
        self.peak_bytes = self.peak_bytes.max(o.peak_bytes);
    }
}

/// Fixed-point scale: one cost unit (an orthogonal lattice step) = 256.
pub const SCALE: f64 = 256.0;
/// Illegal edge.
pub const INF32: u32 = u32::MAX;
/// Unreached state.
pub const INF: u64 = u64::MAX;
/// Arrivals per node: 9 headings (8 = none) × {planar, via}.
pub const NA: usize = 18;
/// Largest state count searched by the sweep field (else A* fallback).
pub const MAX_STATES: usize = 1 << 25;

/// Quantises a non-negative f32 cost: `⌊x·256 + ½⌋` saturating at `u32::MAX − 1`;
/// `+∞`/NaN = illegal ([`INF32`]), negative values clamp to 0.
#[must_use]
pub fn quantise(x: f32) -> u32 {
    if x.is_nan() || x == f32::INFINITY {
        return INF32;
    }
    if x <= 0.0 {
        return 0;
    }
    let v = (f64::from(x) * SCALE + 0.5).floor();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    if v >= f64::from(INF32 - 1) { INF32 - 1 } else { v as u32 }
}

const fn arrival(hd: usize, via: bool) -> usize {
    hd * 2 + if via { 1 } else { 0 }
}

fn arrival_heading(a: usize) -> Option<Dir8> {
    Dir8::ALL.get(a / 2).copied()
}

/// The integer search graph of one search (see the module docs).
#[derive(Clone, Debug)]
pub struct Graph {
    /// Window origin and size (planar), layer count.
    pub i0: u32,
    pub j0: u32,
    pub w: u32,
    pub h: u32,
    pub nl: u32,
    /// Grid size (for global node indices).
    pub nx: u32,
    pub ny: u32,
    /// Per local node × Dir8: cost of the planar step into the node with that heading.
    pub pc: Vec<u32>,
    /// Per local node: cost of a via landing there.
    pub vc: Vec<u32>,
    /// Per local node: index into `tinfo` (`u32::MAX` = not a target).
    pub tgt: Vec<u32>,
    /// Target heading and quantised finishing cost.
    pub tinfo: Vec<(Option<Dir8>, u32)>,
    /// Quantised bend per arrival × new heading (`INF32` = acute / U-turn).
    pub bendq: [[u32; 8]; NA],
    /// Seeds `(state, cost, source node)`, sorted by state, one per state (cheapest, then
    /// lowest source node).
    pub seeds: Vec<(u32, u64, NodeIdx)>,
    /// Cheapest zero-length connection (a source that is also a target): cost, node.
    pub zero: Option<(u64, NodeIdx)>,
}

impl Graph {
    /// Local nodes in the window.
    #[must_use]
    pub fn nodes(&self) -> usize {
        self.w as usize * self.h as usize * self.nl as usize
    }

    /// States in the window.
    #[must_use]
    pub fn states(&self) -> usize {
        self.nodes() * NA
    }

    /// Bytes held by the graph tables plus one distance field (the per-cell sweep
    /// bookkeeping, ~32 B per planar cell, comes on top).
    #[must_use]
    pub fn bytes(&self) -> u64 {
        let n = self.nodes() as u64;
        n * 8 * 4 + n * 4 + n * 4 + self.states() as u64 * 8
    }

    fn local(&self, ii: u32, jj: u32, l: u32) -> usize {
        ((l * self.h + jj) * self.w + ii) as usize
    }

    fn coords(&self, x: usize) -> (u32, u32, u32) {
        let x = u32::try_from(x).unwrap_or(u32::MAX);
        (x % self.w, (x / self.w) % self.h, x / (self.w * self.h))
    }

    fn global(&self, x: usize) -> NodeIdx {
        let (ii, jj, l) = self.coords(x);
        (l * self.ny + jj + self.j0) * self.nx + ii + self.i0
    }

    /// Local node one step `d` from `x`, if inside the window.
    fn step(&self, x: usize, d: Dir8) -> Option<usize> {
        let (ii, jj, l) = self.coords(x);
        let (di, dj) = d.delta();
        let ni = i64::from(ii) + i64::from(di);
        let nj = i64::from(jj) + i64::from(dj);
        if ni < 0 || nj < 0 || ni >= i64::from(self.w) || nj >= i64::from(self.h) {
            return None;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        Some(self.local(ni as u32, nj as u32, l))
    }

    /// Admissible, consistent lower bound per planar cell on the cost to finish: the octile
    /// distance to the box of the window's targets with straight / diagonal weights `a ≤ b
    /// ≤ 2a`, `a` = the cheapest step of any kind and `b` = the cheapest diagonal step (so
    /// no edge lowers the bound by more than its cost). Vias and exits cost `≥ 0`.
    #[must_use]
    pub fn lower_bounds(&self) -> Vec<u64> {
        let cells = self.w as usize * self.h as usize;
        let mut tb: Option<(u32, u32, u32, u32)> = None;
        for x in (0..self.nodes()).filter(|&x| self.is_target(x)) {
            let (i, j, _) = self.coords(x);
            tb =
                Some(tb.map_or((i, j, i, j), |b| (b.0.min(i), b.1.min(j), b.2.max(i), b.3.max(j))));
        }
        let Some((ti0, tj0, ti1, tj1)) = tb else { return vec![0; cells] };
        let (mut lo, mut ld) = (INF32, INF32);
        for (k, &c) in self.pc.iter().enumerate() {
            if Dir8::ALL[k % 8].is_diagonal() {
                ld = ld.min(c);
            } else {
                lo = lo.min(c);
            }
        }
        let a = u64::from(lo.min(ld));
        let a = if a == u64::from(INF32) { 0 } else { a };
        let b = if ld == INF32 { 2 * a } else { u64::from(ld).min(2 * a) };
        (0..cells)
            .map(|c| {
                let c = u32::try_from(c).unwrap_or(u32::MAX);
                let (i, j) = (c % self.w, c / self.w);
                let dx = u64::from(ti0.saturating_sub(i).max(i.saturating_sub(ti1)));
                let dy = u64::from(tj0.saturating_sub(j).max(j.saturating_sub(tj1)));
                let (s, l) = if dx < dy { (dx, dy) } else { (dy, dx) };
                a * (l - s) + b * s
            })
            .collect()
    }

    fn is_target(&self, x: usize) -> bool {
        self.tgt[x] != u32::MAX
    }

    /// Cost of finishing at state `s` (`None` = not a terminal).
    #[must_use]
    pub fn terminal_cost(&self, s: usize) -> Option<u64> {
        let x = s / NA;
        let &(hd, cost) = self.tinfo.get(self.tgt[x] as usize)?;
        let turn = match hd {
            Some(d) => self.bendq[s % NA][d.index()],
            None => 0,
        };
        (turn != INF32 && cost != INF32).then(|| u64::from(turn) + u64::from(cost))
    }

    /// Cost of the planar edge from state `p` into node `x` with heading `d` (`None` =
    /// no such edge). `p` must be a state of `x − δ(d)`.
    fn planar_edge(&self, p: usize, x: usize, d: Dir8) -> Option<u64> {
        let pc = self.pc[x * 8 + d.index()];
        let b = self.bendq[p % NA][d.index()];
        (pc != INF32 && b != INF32 && !self.is_target(p / NA)).then(|| u64::from(pc) + u64::from(b))
    }

    fn seed(&self, s: usize) -> Option<(u64, NodeIdx)> {
        let s = u32::try_from(s).ok()?;
        self.seeds
            .binary_search_by_key(&s, |e| e.0)
            .ok()
            .map(|k| (self.seeds[k].1, self.seeds[k].2))
    }

    fn init_field(&self) -> Vec<u64> {
        let mut d = vec![INF; self.states()];
        for &(s, c, _) in &self.seeds {
            d[s as usize] = c;
        }
        d
    }

    /// Legal `(arrival, bend)` pairs per new heading (from `bendq`).
    fn turn_pairs(&self) -> [Vec<(usize, u64)>; 8] {
        std::array::from_fn(|d| {
            (0..NA)
                .filter(|&a| self.bendq[a][d] != INF32)
                .map(|a| (a, u64::from(self.bendq[a][d])))
                .collect()
        })
    }

    /// Pull-relaxes the planar state `(x, d, 0)` from its predecessor node `px`; returns
    /// whether it improved.
    fn relax_planar(
        &self,
        dist: &mut [u64],
        x: usize,
        px: usize,
        d: Dir8,
        pairs: &[(usize, u64)],
        limit: u64,
    ) -> bool {
        let pc = self.pc[x * 8 + d.index()];
        if pc == INF32 || self.is_target(px) {
            return false;
        }
        let pred = &dist[px * NA..(px + 1) * NA];
        let best = pairs.iter().fold(INF, |m, &(a, b)| m.min(pred[a].saturating_add(b)));
        if best == INF {
            return false;
        }
        let s = x * NA + arrival(d.index(), false);
        let c = best + u64::from(pc);
        if c < dist[s] && c <= limit {
            dist[s] = c;
            true
        } else {
            false
        }
    }

    /// Pull-relaxes every via state of the column through `(ii, jj)`.
    fn relax_vias(&self, dist: &mut [u64], ii: u32, jj: u32, limit: u64) -> bool {
        let mut changed = false;
        for ll in 0..self.nl {
            let x = self.local(ii, jj, ll);
            let vc = self.vc[x];
            if vc == INF32 {
                continue;
            }
            for hd in 0..9 {
                let mut best = INF;
                for l in (0..self.nl).filter(|&l| l != ll) {
                    let px = self.local(ii, jj, l);
                    let dp = dist[px * NA + arrival(hd, false)];
                    if dp != INF && !self.is_target(px) {
                        best = best.min(dp);
                    }
                }
                if best == INF {
                    continue;
                }
                let s = x * NA + arrival(hd, true);
                let c = best + u64::from(vc);
                if c < dist[s] && c <= limit {
                    dist[s] = c;
                    changed = true;
                }
            }
        }
        changed
    }
}

/// Planar steps whose `di` / `dj` component equals the sweep direction.
const SWEEP_DIRS: [[Dir8; 3]; 4] = [
    [Dir8::E, Dir8::NE, Dir8::SE],
    [Dir8::W, Dir8::NW, Dir8::SW],
    [Dir8::S, Dir8::SE, Dir8::SW],
    [Dir8::N, Dir8::NE, Dir8::NW],
];

/// Distance field by GAMER-style directional sweeps (the GPU algorithm), without pruning:
/// the exact field over the whole window. Returns the field and the rounds run.
#[must_use]
pub fn sweep_field(g: &Graph) -> (Vec<u64>, u32) {
    sweep(g, false)
}

/// [`sweep_field`] with bound pruning (what the search runs): a state is written only if
/// its value plus the admissible, consistent lower bound [`Graph::lower_bounds`] to the
/// target box does not exceed the best terminal total found so far. That bound is read at
/// the start of each line step and lowered at its end (so a line step is order-free).
/// States on any optimal path are never pruned and keep their exact value, so the chosen
/// terminal and the [`backtrace`] equal those of the unpruned field.
#[must_use]
pub fn sweep_field_pruned(g: &Graph) -> (Vec<u64>, u32) {
    sweep(g, true)
}

/// Best terminal total over the states of local node `x`.
fn terminal_best(g: &Graph, dist: &[u64], x: usize) -> u64 {
    (x * NA..(x + 1) * NA)
        .filter(|&s| dist[s] != INF)
        .filter_map(|s| g.terminal_cost(s).map(|e| dist[s] + e))
        .min()
        .unwrap_or(INF)
}

/// Sweeps; see [`sweep_field`] / [`sweep_field_pruned`].
///
/// Work skipping (a GPU worklist does the same): every line step has a tick; a planar cell
/// records the tick of its last change and, per sweep direction, the tick it was last
/// relaxed. A planar state is relaxed only if its predecessor cell changed since, and a
/// cell's via states only if one of its states changed since its last via relaxation. The
/// skipped relaxations could not change anything, so the field and the round count equal
/// those of the full sweeps.
#[allow(clippy::too_many_lines)]
fn sweep(g: &Graph, prune: bool) -> (Vec<u64>, u32) {
    let mut dist = g.init_field();
    let cells = g.w as usize * g.h as usize;
    let hcell = if prune { g.lower_bounds() } else { vec![0; cells] };
    let mut chg = vec![0u32; cells];
    let mut bound = if prune { g.zero.map_or(INF, |z| z.0) } else { INF };
    for &(st, _, _) in &g.seeds {
        let x = st as usize / NA;
        chg[x % cells] = 1;
        if prune && g.is_target(x) {
            bound = bound.min(terminal_best(g, &dist, x));
        }
    }
    let mut proc = vec![0u32; cells * 4];
    let mut vproc = vec![0u32; cells];
    let pairs = g.turn_pairs();
    let mut tick = 1u32;
    let mut rounds = 0u32;
    loop {
        rounds += 1;
        let mut changed = false;
        for (k, dirs) in SWEEP_DIRS.iter().enumerate() {
            // One wavefront line at a time: column ii (k < 2) or row jj (k >= 2). Every
            // state on a line reads only the previous line and its own cell, so a GPU
            // kernel can update a whole line in parallel.
            let lines = if k < 2 { g.w } else { g.h };
            let len = if k < 2 { g.h } else { g.w };
            for t in 0..lines {
                tick += 1;
                let line = if k % 2 == 0 { t } else { lines - 1 - t };
                let mut next_bound = bound;
                for u in 0..len {
                    let (ii, jj) = if k < 2 { (line, u) } else { (u, line) };
                    let c = (jj * g.w + ii) as usize;
                    let limit = bound.saturating_sub(hcell[c]);
                    if prune && hcell[c] > bound {
                        continue;
                    }
                    let since = proc[c * 4 + k];
                    let mut any = false;
                    for &d in dirs {
                        let (di, dj) = d.delta();
                        let (pi, pj) =
                            (i64::from(ii) - i64::from(di), i64::from(jj) - i64::from(dj));
                        if pi < 0 || pj < 0 || pi >= i64::from(g.w) || pj >= i64::from(g.h) {
                            continue;
                        }
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let pc = (pj as usize) * g.w as usize + pi as usize;
                        if chg[pc] <= since {
                            continue;
                        }
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        for l in 0..g.nl {
                            let x = g.local(ii, jj, l);
                            let px = g.local(pi as u32, pj as u32, l);
                            any |= g.relax_planar(&mut dist, x, px, d, &pairs[d.index()], limit);
                        }
                    }
                    proc[c * 4 + k] = tick;
                    if any {
                        chg[c] = tick;
                    }
                    if g.nl > 1 && chg[c] > vproc[c] {
                        vproc[c] = tick;
                        any |= g.relax_vias(&mut dist, ii, jj, limit);
                    }
                    if any {
                        chg[c] = tick;
                        changed = true;
                        if prune {
                            for l in 0..g.nl {
                                let x = g.local(ii, jj, l);
                                if g.is_target(x) {
                                    next_bound = next_bound.min(terminal_best(g, &dist, x));
                                }
                            }
                        }
                    }
                }
                bound = next_bound;
            }
        }
        if !changed {
            return (dist, rounds);
        }
    }
}

/// Distance field by Dijkstra over the same integer graph (test oracle).
#[must_use]
pub fn dijkstra_field(g: &Graph) -> Vec<u64> {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;
    let mut dist = g.init_field();
    let mut heap: BinaryHeap<Reverse<(u64, usize)>> =
        g.seeds.iter().map(|&(s, c, _)| Reverse((c, s as usize))).collect();
    while let Some(Reverse((c, s))) = heap.pop() {
        if c != dist[s] {
            continue;
        }
        let x = s / NA;
        if g.is_target(x) {
            continue;
        }
        let mut push = |t: usize, nc: u64, dist: &mut Vec<u64>| {
            if nc < dist[t] {
                dist[t] = nc;
                heap.push(Reverse((nc, t)));
            }
        };
        for d in Dir8::ALL {
            let Some(m) = g.step(x, d) else { continue };
            if let Some(e) = g.planar_edge(s, m, d) {
                push(m * NA + arrival(d.index(), false), c + e, &mut dist);
            }
        }
        if s % 2 == 0 && g.nl > 1 {
            let (ii, jj, l) = g.coords(x);
            for ll in (0..g.nl).filter(|&ll| ll != l) {
                let m = g.local(ii, jj, ll);
                if g.vc[m] != INF32 {
                    push(m * NA + (s % NA) + 1, c + u64::from(g.vc[m]), &mut dist);
                }
            }
        }
    }
    dist
}

/// Deterministic backtrace (see the module docs); the node sequence source → target.
#[must_use]
pub fn backtrace(g: &Graph, dist: &[u64]) -> Option<Vec<NodeIdx>> {
    // Cheapest terminal: zero-length first on ties, then the lowest state index.
    let mut best: Option<(u64, usize)> = None;
    for x in (0..g.nodes()).filter(|&x| g.is_target(x)) {
        for (s, &v) in dist.iter().enumerate().take((x + 1) * NA).skip(x * NA) {
            if v == INF {
                continue;
            }
            if let Some(e) = g.terminal_cost(s) {
                let c = v + e;
                if best.is_none_or(|(b, _)| c < b) {
                    best = Some((c, s));
                }
            }
        }
    }
    if let Some((zc, n)) = g.zero
        && best.is_none_or(|(b, _)| zc <= b)
    {
        return Some(vec![n]);
    }
    let (_, mut s) = best?;
    let mut rev = vec![g.global(s / NA)];
    for _ in 0..=g.states() {
        if let Some((c, src)) = g.seed(s)
            && c == dist[s]
        {
            rev.push(src);
            rev.reverse();
            return Some(rev);
        }
        let x = s / NA;
        let a = s % NA;
        let hd = arrival_heading(a);
        let pred = if a % 2 == 1 {
            let (ii, jj, ll) = g.coords(x);
            (0..g.nl).filter(|&l| l != ll).map(|l| g.local(ii, jj, l) * NA + (a - 1)).find(|&p| {
                dist[p] != INF
                    && g.vc[x] != INF32
                    && !g.is_target(p / NA)
                    && dist[p].checked_add(u64::from(g.vc[x])) == Some(dist[s])
            })
        } else {
            let d = hd?;
            let px = g.step(x, d.opposite())?;
            (px * NA..(px + 1) * NA).find(|&p| {
                dist[p] != INF && g.planar_edge(p, x, d).map(|e| dist[p] + e) == Some(dist[s])
            })
        };
        s = pred?;
        rev.push(g.global(s / NA));
    }
    None
}

/// Congestion-dependent step costs of one net's window: everything of a [`Graph`] that does
/// not change between the searches of one net (the snapshot is frozen while the net is
/// routed); own keep-outs, targets and sources are applied per search by [`build_from`].
#[derive(Clone, Debug)]
pub struct Tables {
    pub region: crate::search::IBox,
    /// Per local node × Dir8: planar step cost into the node (no own keep-outs applied).
    pub pc: Vec<u32>,
    /// Per local node: via landing cost (also on forbidden layers, see [`build_from`]).
    pub vc: Vec<u32>,
}

/// Builds the integer graph of one search ([`tables`] + [`build_from`]). `targets` are
/// the target nodes with their requirements (any order; nodes outside the window are
/// ignored). `None` when the search is not supported by the batched model (spans enabled)
/// or the window is too large.
#[must_use]
pub fn build(
    ctx: &Ctx<'_>,
    sources: &[Endpoint],
    targets: &[(NodeIdx, TargetInfo)],
) -> Option<Graph> {
    build_from(&tables(ctx)?, ctx, sources, targets)
}

/// Quantised step costs of `ctx.region` (exactly the f32 terms of `search::astar`,
/// quantised once). `None` as for [`build`].
#[must_use]
#[allow(clippy::too_many_lines)]
pub fn tables(ctx: &Ctx<'_>) -> Option<Tables> {
    if ctx.vm.spans_enabled() {
        return None;
    }
    let g = ctx.grid;
    let (i0, j0, i1, j1) = ctx.region;
    let (w, h, nl) = (i1 - i0 + 1, j1 - j0 + 1, g.nl());
    let nodes = w as usize * h as usize * nl as usize;
    if nodes.saturating_mul(NA) > MAX_STATES {
        return None;
    }
    let mut t = Tables { region: ctx.region, pc: vec![INF32; nodes * 8], vc: vec![INF32; nodes] };
    let costs = ctx.costs;
    let loc = move |ii: u32, jj: u32, l: u32| ((l * h + jj) * w + ii) as usize;
    // Planar step costs (exactly the f32 terms of `search::astar`, quantised once).
    let pres = ctx.pres_fac;
    let ring = |i: u32, j: u32, l: u32| -> u32 {
        let mut s = 0u32;
        for &(di, dj) in ctx.k_offs {
            let (x, y) = (i64::from(i) + i64::from(di), i64::from(j) + i64::from(dj));
            if x >= 0 && y >= 0 && x < i64::from(g.nx) && y < i64::from(g.ny) {
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                {
                    s += u32::from(ctx.nb[g.idx(x as u32, y as u32, l) as usize]);
                }
            }
        }
        let c = g.idx(i, j, l) as usize;
        s + u32::from(ctx.occ[c]) + u32::from(ctx.sextra[c])
    };
    let edge_ok = |a: NodeIdx, b: NodeIdx, d: Dir8| -> bool {
        let st = match forward_slot(d) {
            Some(s) => ctx.leg.edge_state(a, s),
            None => match forward_slot(d.opposite()) {
                Some(s) => ctx.leg.edge_state(b, s),
                None => return false,
            },
        };
        allows(st, ctx.net)
    };
    for l in 0..nl {
        let lmul = ctx.layer_factor(l);
        if !lmul.is_finite() {
            continue;
        }
        for mj in j0..=j1 {
            for mi in i0..=i1 {
                let m = g.idx(mi, mj, l);
                if !allows(ctx.leg.node[m as usize], ctx.net) {
                    continue;
                }
                let x = loc(mi - i0, mj - j0, l);
                #[allow(clippy::cast_precision_loss)]
                let cong0 = ring(mi, mj, l) as f32;
                for d in Dir8::ALL {
                    let (di, dj) = d.delta();
                    let (pi, pj) = (i64::from(mi) - i64::from(di), i64::from(mj) - i64::from(dj));
                    if pi < i64::from(i0)
                        || pj < i64::from(j0)
                        || pi > i64::from(i1)
                        || pj > i64::from(j1)
                    {
                        continue;
                    }
                    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                    let (i, j) = (pi as u32, pj as u32);
                    let n = g.idx(i, j, l);
                    if !edge_ok(n, m, d) {
                        continue;
                    }
                    let mut cong = cong0;
                    let len = if d.is_diagonal() {
                        let s1 = g.idx(mi, j, l);
                        let s2 = g.idx(i, mj, l);
                        cong += f32::from(ctx.occ[s1 as usize]) + f32::from(ctx.occ[s2 as usize]);
                        std::f32::consts::SQRT_2
                    } else {
                        1.0
                    };
                    let pen = ctx.pour.map_or(0.0, |p| p.track_pen(m, l, mi, mj));
                    let step = len
                        * lmul
                        * (1.0 + ctx.hist_scale * ctx.hist[m as usize] + pen)
                        * (1.0 + pres * cong);
                    t.pc[x * 8 + d.index()] = quantise(step);
                }
            }
        }
    }
    // Via landings (through vias; the column congestion is shared by every landing).
    if !ctx.no_via && nl > 1 && ctx.vm.policy.through {
        for j in j0..=j1 {
            for i in i0..=i1 {
                if !allows(ctx.leg.via[(j * g.nx + i) as usize], ctx.net) {
                    continue;
                }
                let mut hole = 0u32;
                for &(di, dj) in ctx.rh_offs {
                    let (x, y) = (i64::from(i) + i64::from(di), i64::from(j) + i64::from(dj));
                    if x >= 0 && y >= 0 && x < i64::from(g.nx) && y < i64::from(g.ny) {
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        {
                            hole += u32::from(ctx.hole_occ[(y as u32 * g.nx + x as u32) as usize]);
                        }
                    }
                }
                #[allow(clippy::cast_precision_loss)]
                let mut cong = hole as f32;
                for ll in 0..nl {
                    let mut s = 0u32;
                    for &(di, dj) in ctx.rv_offs {
                        let (x, y) = (i64::from(i) + i64::from(di), i64::from(j) + i64::from(dj));
                        if x >= 0 && y >= 0 && x < i64::from(g.nx) && y < i64::from(g.ny) {
                            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                            {
                                s += u32::from(ctx.nb[g.idx(x as u32, y as u32, ll) as usize]);
                            }
                        }
                    }
                    let c = g.idx(i, j, ll) as usize;
                    s += u32::from(ctx.occ[c]) + u32::from(ctx.sextra[c]);
                    #[allow(clippy::cast_precision_loss)]
                    {
                        cong += s as f32;
                    }
                }
                let pen = ctx.pour.map_or(0.0, |p| {
                    (0..nl).map(|x| p.via_pen(g.idx(i, j, x), x, i, j)).sum::<f32>()
                });
                for ll in 0..nl {
                    let m = g.idx(i, j, ll);
                    let x = loc(i - i0, j - j0, ll);
                    if !allows(ctx.leg.node[m as usize], ctx.net) {
                        continue;
                    }
                    let step = costs.via
                        * (1.0 + ctx.hist_scale * ctx.hist[m as usize] + pen)
                        * (1.0 + pres * cong);
                    t.vc[x] = quantise(step);
                }
            }
        }
    }
    Some(t)
}

/// The graph of one search from the net's [`Tables`] (which must cover `ctx.region`):
/// applies the own keep-outs (`ctx.own_nodes` / `own_edges`), the targets (a forbidden
/// layer is a via landing only at a target) and seeds the sources.
#[must_use]
#[allow(clippy::too_many_lines)]
pub fn build_from(
    t: &Tables,
    ctx: &Ctx<'_>,
    sources: &[Endpoint],
    targets: &[(NodeIdx, TargetInfo)],
) -> Option<Graph> {
    let g = ctx.grid;
    let (i0, j0, i1, j1) = t.region;
    let (w, h, nl) = (i1 - i0 + 1, j1 - j0 + 1, g.nl());
    let nodes = w as usize * h as usize * nl as usize;
    if ctx.region != t.region || t.vc.len() != nodes {
        return None;
    }
    let mut gr = Graph {
        i0,
        j0,
        w,
        h,
        nl,
        nx: g.nx,
        ny: g.ny,
        pc: t.pc.clone(),
        vc: t.vc.clone(),
        tgt: vec![u32::MAX; nodes],
        tinfo: Vec::new(),
        bendq: [[INF32; 8]; NA],
        seeds: Vec::new(),
        zero: None,
    };
    let costs = ctx.costs;
    for (a, row) in gr.bendq.iter_mut().enumerate() {
        let (hd, via) = (arrival_heading(a), a % 2 == 1);
        for d in Dir8::ALL {
            if let Some(mut b) = turn_cost(&costs, hd, d) {
                if via && b > 0.0 {
                    b += costs.via_turn;
                }
                row[d.index()] = quantise(b);
            }
        }
    }
    let loc = move |ii: u32, jj: u32, l: u32| ((l * h + jj) * w + ii) as usize;
    let inside = |n: NodeIdx| -> Option<usize> {
        let (i, j, l) = g.coords(n);
        (i >= i0 && i <= i1 && j >= j0 && j <= j1).then(|| loc(i - i0, j - j0, l))
    };
    let mut tlist: Vec<(usize, TargetInfo)> =
        targets.iter().filter_map(|&(n, t)| inside(n).map(|x| (x, t))).collect();
    tlist.sort_unstable_by_key(|e| e.0);
    tlist.dedup_by_key(|e| e.0);
    for (x, t) in &tlist {
        gr.tgt[*x] = u32::try_from(gr.tinfo.len()).unwrap_or(u32::MAX);
        gr.tinfo.push((t.heading, quantise(t.cost)));
    }
    // A forbidden layer is a via landing only where a target sits.
    for l in (0..nl).filter(|&l| !ctx.layer_factor(l).is_finite()) {
        for x in (0..w as usize * h as usize).map(|c| l as usize * w as usize * h as usize + c) {
            if !gr.is_target(x) {
                gr.vc[x] = INF32;
            }
        }
    }
    // Own keep-outs: nodes are never entered, edges never crossed.
    for &m in ctx.own_nodes {
        if let Some(x) = inside(m) {
            gr.pc[x * 8..(x + 1) * 8].fill(INF32);
            gr.vc[x] = INF32;
        }
    }
    for &(a, b) in ctx.own_edges {
        let ((ai, aj, al), (bi, bj, bl)) = (g.coords(a), g.coords(b));
        if al != bl {
            continue;
        }
        let d = Dir8::from_delta(i64::from(bi) - i64::from(ai), i64::from(bj) - i64::from(aj));
        if let (Some(d), Some(xa), Some(xb)) = (d, inside(a), inside(b)) {
            gr.pc[xb * 8 + d.index()] = INF32;
            gr.pc[xa * 8 + d.opposite().index()] = INF32;
        }
    }
    // A path starts at a source node and never passes one (the A* closes a source at its
    // source cost before anything can reach it): a path through tree copper could leave it
    // in a direction its forbidden departures exclude (acid trap).
    for s in sources {
        if let Some(x) = inside(s.node) {
            gr.pc[x * 8..x * 8 + 8].fill(INF32);
            gr.vc[x] = INF32;
        }
    }
    // Virtual sources: their first steps seed the field.
    let mut seeds: Vec<(u32, u64, NodeIdx)> = Vec::new();
    let mut forbid_at: Vec<(usize, u8)> = Vec::new();
    for s in sources {
        if let Some(x) = inside(s.node) {
            forbid_at.push((x, s.forbid));
        }
    }
    forbid_at.sort_unstable();
    let node_forbid =
        |x: usize| -> u8 { forbid_at.iter().filter(|e| e.0 == x).fold(0, |m, e| m | e.1) };
    for s in sources {
        let Some(x) = inside(s.node) else { continue };
        let c0 = quantise(s.cost);
        if c0 == INF32 {
            continue;
        }
        let c0 = u64::from(c0);
        let a0 = arrival(s.heading.map_or(8, Dir8::index), false);
        // A source on a target: zero-length connection if the target's heading is a legal
        // departure from that node.
        if let Some(&(hd, tc)) = gr.tinfo.get(gr.tgt[x] as usize)
            && tc != INF32
            && hd.is_none_or(|d| node_forbid(x) & (1 << d.index()) == 0)
        {
            let c = c0 + u64::from(tc);
            if gr.zero.is_none_or(|(b, n)| (c, s.node) < (b, n)) {
                gr.zero = Some((c, s.node));
            }
        }
        for d in Dir8::ALL {
            if s.forbid & (1 << d.index()) != 0 {
                continue;
            }
            let Some(m) = gr.step(x, d) else { continue };
            let (pc, b) = (gr.pc[m * 8 + d.index()], gr.bendq[a0][d.index()]);
            if pc != INF32 && b != INF32 {
                let st = m * NA + arrival(d.index(), false);
                seeds.push((u32::try_from(st).ok()?, c0 + u64::from(pc) + u64::from(b), s.node));
            }
        }
        let (ii, jj, l) = gr.coords(x);
        for ll in (0..nl).filter(|&ll| ll != l) {
            let m = gr.local(ii, jj, ll);
            if gr.vc[m] != INF32 {
                let st = m * NA + a0 + 1;
                seeds.push((u32::try_from(st).ok()?, c0 + u64::from(gr.vc[m]), s.node));
            }
        }
    }
    seeds.sort_unstable();
    seeds.dedup_by_key(|e| e.0);
    gr.seeds = seeds;
    Some(gr)
}

/// Outcome of one batched search.
#[derive(Clone, Debug, Default)]
pub struct Outcome {
    pub path: Option<Vec<NodeIdx>>,
    /// Sweep rounds (0 = fell back to A*).
    pub rounds: u32,
    pub bytes: u64,
    pub fallback: bool,
}

/// One search of the batched mode: sweep field + backtrace, or A* where the batched model
/// does not apply (see [`build`]). `cache` holds the net's [`Tables`] between its searches
/// (rebuilt when the region changes); pass the same cache only while the snapshot and the
/// net's cost policy stay unchanged.
#[must_use]
pub fn search(
    ctx: &Ctx<'_>,
    sources: &[Endpoint],
    targets: &[(NodeIdx, TargetInfo)],
    target_box: crate::search::IBox,
    cache: &mut Option<Tables>,
) -> Outcome {
    if cache.as_ref().is_none_or(|t| t.region != ctx.region) {
        *cache = tables(ctx);
    }
    let graph = cache.as_ref().and_then(|t| build_from(t, ctx, sources, targets));
    let Some(g) = graph else {
        let tf = |n: NodeIdx| targets.iter().find(|t| t.0 == n).map(|t| t.1);
        return Outcome {
            path: crate::search::astar(ctx, sources, &tf, target_box),
            fallback: true,
            ..Outcome::default()
        };
    };
    let (dist, rounds) = sweep_field_pruned(&g);
    let path = backtrace(&g, &dist);
    Outcome { path, rounds, bytes: g.bytes(), fallback: false }
}
