// SPDX-License-Identifier: AGPL-3.0-only
//! Coordinated rip-up & re-route (large-neighbourhood search, in the spirit of MAPF-LNS2 /
//! priority-based search).
//!
//! PathFinder and the detour-driven order refinement ([`crate::detour`]) fix one net at a
//! time, but detours, via jogs and kinks are often caused by a *few nets blocking each
//! other*: fixing one alone does not help. [`improve`] picks a small neighbourhood of nets
//! around a defect (detour, quality blemish or failed net), removes their copper, fixes
//! everything else as existing copper and re-routes just the neighbourhood in other
//! priority orders. A result is kept only if it is a Pareto improvement and passes the
//! oracle gate. Everything is deterministic: seeded by `RouterConfig::seed`, sequential
//! decisions, and `route_once` is itself independent of the thread count.
//!
//! [`improve_toward`] runs the same rounds under another acceptance rule: it steers a
//! result toward a rival's counts ([`Figures::closer_to`]; the engine's core guard gives a
//! losing topological result such refinements against the lattice's), optionally grafting
//! a donor routing's copper onto neighbourhoods its re-routes cannot improve.

use crate::blockers::Way;
use crate::detour;
use crate::plan::default_pitch;
use crate::{RouteError, RouteOutcome, RouterConfig, prepare, route_prepared_if, splitmix64};
use ferroute_board::{
    ArcTrack, Board, BoardEdit, LayerId, LayerSet, NetId, Origin, PadId, Track, Via,
};
use ferroute_drc::electrical::return_path_um;
use ferroute_drc::{DrcConfig, check, quality};
use ferroute_geom::rng::Rng;
use ferroute_geom::{Coord, Hull, Point, Rect};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::hash::{Hash, Hasher};

/// Large-neighbourhood-search settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct LnsConfig {
    /// Maximum number of neighbourhoods tried (0 disables the pass).
    pub rounds: u32,
    /// Neighbourhoods in a row without a gain after which the search stops.
    pub patience: u32,
    /// Boards with at most this many connections get `small_factor` times the rounds and
    /// the patience ([`LnsConfig::budget`]): every neighbourhood costs a whole-board
    /// legality build and oracle check, cheap on a small board and costly on a dense one.
    pub small_board: usize,
    pub small_factor: u32,
    /// Maximum number of nets re-routed together.
    pub max_neighbourhood: usize,
    /// Region-window re-routes for failed connections ([`crate::window`]): maximum number
    /// of windows tried (0 disables the stage; it also needs `rounds > 0`).
    pub window_rounds: u32,
    /// Windows in a row without a gain after which the stage stops.
    pub window_patience: u32,
    /// Maximum number of already-routed nets ripped per window.
    pub window_max_nets: usize,
    /// Sideways moves of the window stage: when no window completes more, it goes on from
    /// re-routes that left as many connections open elsewhere, at most this often.
    pub window_sideways: u32,
    /// Moves of a last, wider window search (0 = none). It tries more ways per connection,
    /// goes on from re-routes that leave one more connection open than the best result, and
    /// comes back to the same open connections up to three times: slow, for a board on which
    /// the other windows left a few connections open.
    #[serde(default)]
    pub window_detours: u32,
    /// Open connections whose local windows are searched side by side, from the same copper;
    /// results that touch different copper are merged. 1 = one after another. A fixed number,
    /// not the number of threads, so that the result does not depend on the machine.
    #[serde(default = "one_window")]
    pub window_batch: u32,
    /// Windows only give up the traces that cross them, from junction to junction, instead of
    /// whole nets, and are routed on a lattice of their surroundings alone.
    #[serde(default)]
    pub window_local: bool,
    /// Wall-clock cap of the window stage in ms (0 = off). Off by default: a time cap makes
    /// the result depend on the machine, the window and patience counts do not.
    pub window_time_ms: u64,
}

impl Default for LnsConfig {
    fn default() -> Self {
        Self {
            rounds: 12,
            patience: 3,
            small_board: 100,
            small_factor: 5,
            max_neighbourhood: 4,
            window_rounds: 40,
            window_patience: 8,
            window_max_nets: 12,
            window_sideways: 8,
            window_detours: 0,
            window_batch: one_window(),
            window_local: false,
            window_time_ms: 0,
        }
    }
}

impl LnsConfig {
    /// Rounds and patience for a board with `connections` connections: `small_factor`
    /// times more on a small board (at most `small_board` connections).
    #[must_use]
    pub fn budget(&self, connections: usize) -> (u32, u32) {
        let f = if connections <= self.small_board { self.small_factor.max(1) } else { 1 };
        (self.rounds.saturating_mul(f), self.patience.saturating_mul(f))
    }
}

/// Which kind of defect seeds a neighbourhood.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Kind {
    Detour,
    Quality,
    Conflict,
    /// Around a via of the result.
    Via,
    /// Around an s-jog or a self-overlap ([`crate::topology::defect_spots`]).
    Topology,
}

const KINDS: [Kind; 3] = [Kind::Detour, Kind::Quality, Kind::Conflict];
/// [`improve_toward`] also re-routes around vias, s-jogs and self-overlaps: counts the
/// rival may have fewer of.
const TOWARD_KINDS: [Kind; 5] =
    [Kind::Detour, Kind::Quality, Kind::Conflict, Kind::Via, Kind::Topology];

/// Everything the Pareto acceptance compares (lower is better, field-wise).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Metrics {
    pub failed: usize,
    pub vias: usize,
    pub slivers: usize,
    pub right_angles: usize,
    pub via_jogs: usize,
    pub near_pad_bends: usize,
    pub excess_um: u64,
    pub wire_um: u64,
    /// Fast nets' copper without a reference plane.
    pub gap_um: u64,
}

impl Metrics {
    #[allow(clippy::cast_possible_truncation)]
    fn arr(&self) -> [u64; 9] {
        [
            self.failed as u64,
            self.vias as u64,
            self.slivers as u64,
            self.right_angles as u64,
            self.via_jogs as u64,
            self.near_pad_bends as u64,
            self.excess_um,
            self.wire_um,
            self.gap_um,
        ]
    }

    /// The weighted cost of [`crate::RouteStats::quality_cost_um`].
    #[must_use]
    pub fn cost_um(&self) -> u64 {
        let defects = self.slivers + self.right_angles + self.via_jogs + self.near_pad_bends;
        self.wire_um
            + self.vias as u64 * crate::VIA_COST_UM
            + defects as u64 * crate::DEFECT_COST_UM
            + self.gap_um * crate::PLANE_GAP_WEIGHT
    }

    /// Pareto improvement: nothing worse, at least one strictly better.
    #[must_use]
    pub fn improves_on(&self, base: &Self) -> bool {
        let (a, b) = (self.arr(), base.arr());
        a.iter().zip(&b).all(|(x, y)| x <= y) && a.iter().zip(&b).any(|(x, y)| x < y)
    }
}

/// The weighted cost ([`Metrics::cost_um`]) of all copper on `board`.
#[must_use]
pub fn cost_of(board: &Board) -> u64 {
    let mut bare = board.clone();
    let all = BoardEdit {
        new_tracks: std::mem::take(&mut bare.tracks),
        new_arcs: std::mem::take(&mut bare.arcs),
        new_vias: std::mem::take(&mut bare.vias),
        ..BoardEdit::default()
    };
    measure(&bare, &all, &[]).cost_um()
}

/// Measures `edit` on `board` (failed nets contribute no detour excess).
#[must_use]
pub fn measure(board: &Board, edit: &BoardEdit, failed: &[NetId]) -> Metrics {
    let mut after = board.clone();
    after.apply(edit);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let wire_um =
        (edit.new_tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>() / 1e3).round() as u64;
    Metrics {
        failed: failed.len(),
        vias: edit.new_vias.len(),
        slivers: quality::slivers(&after).len(),
        right_angles: quality::right_angles(&after).len(),
        via_jogs: quality::via_jogs(&after).len(),
        near_pad_bends: quality::near_pad_bends(&after).len(),
        excess_um: detour::excess_um(&detour::net_detours(board, edit), failed),
        wire_um,
        gap_um: return_path_um(&after),
    }
}

/// Oracle gate figures of a result.
#[derive(Clone, Debug)]
pub(crate) struct Gate {
    /// Connections the board needs (complete or not).
    pub(crate) total: usize,
    pub(crate) missing: usize,
    pub(crate) acute: usize,
    /// Missing connections of critical nets (`policy::criticality` tier ≤ 1).
    pub(crate) critical_missing: usize,
    pub(crate) unconnected: Vec<ferroute_drc::connectivity::Unconnected>,
}

/// `None` if `edit` introduces any violation.
pub(crate) fn gate(board: &Board, edit: &BoardEdit) -> Option<Gate> {
    let mut after = board.clone();
    after.apply(edit);
    let rep = check(&after, &DrcConfig { courtyards: false, ..DrcConfig::default() });
    if rep.introduced().next().is_some() {
        return None;
    }
    let unconnected = rep.connectivity.unconnected;
    let critical_missing = unconnected
        .iter()
        .filter(|u| ferroute_board::policy::criticality(board, u.net).tier <= 1)
        .count();
    Some(Gate {
        total: rep.connectivity.connections_total,
        missing: rep.connectivity.connections_missing,
        acute: quality::acute_angles(&after).len(),
        critical_missing,
        unconnected,
    })
}

/// Bounding boxes of every new copper item with its net.
pub(crate) fn copper_boxes(edit: &BoardEdit) -> Vec<(NetId, Rect)> {
    let mut v = Vec::new();
    for t in &edit.new_tracks {
        v.push((t.net, Rect::new(t.start, t.start).include(t.end).inflate(t.width / 2)));
    }
    for a in &edit.new_arcs {
        v.push((
            a.net,
            Rect::new(a.start, a.start).include(a.mid).include(a.end).inflate(a.width / 2),
        ));
    }
    for x in &edit.new_vias {
        v.push((x.net, Rect::new(x.pos, x.pos).inflate(x.diameter / 2)));
    }
    v
}

/// Bounding box of a net's pad centres, inflated by `margin` (its ideal corridor).
pub(crate) fn corridor(
    board: &Board,
    pads: &[Vec<PadId>],
    net: NetId,
    margin: Coord,
) -> Option<Rect> {
    let pts: Vec<Point> = pads[net.idx()].iter().map(|&p| board.pad_position(p)).collect();
    Rect::from_points(&pts).map(|r| r.inflate(margin))
}

pub(crate) fn centre(r: Rect) -> Point {
    Point::new(r.min.x / 2 + r.max.x / 2, r.min.y / 2 + r.max.y / 2)
}

/// `seed` plus the nets whose copper touches `region`, closest to `anchor` first, capped
/// at `max` nets.
pub(crate) fn neighbourhood(
    seed: NetId,
    region: Rect,
    anchor: Point,
    boxes: &[(NetId, Rect)],
    max: usize,
) -> Vec<NetId> {
    let mut near: Vec<(f64, NetId)> = Vec::new();
    for &(net, r) in boxes {
        if net == seed || !r.intersects(region) {
            continue;
        }
        let d = anchor.dist(centre(r));
        match near.iter_mut().find(|e| e.1 == net) {
            Some(e) => e.0 = e.0.min(d),
            None => near.push((d, net)),
        }
    }
    near.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    std::iter::once(seed).chain(near.into_iter().map(|e| e.1)).take(max.max(1)).collect()
}

/// Candidate neighbourhoods of one kind, most promising first (seed net always first).
fn candidates(
    kind: Kind,
    board: &Board,
    cur: &RouteOutcome,
    pitch: Coord,
    max: usize,
) -> Vec<Vec<NetId>> {
    let boxes = copper_boxes(&cur.edit);
    let pads = board.pads_by_net();
    let corridor_hood = |net: NetId| {
        let r = corridor(board, &pads, net, 2 * pitch)?;
        Some(neighbourhood(net, r, centre(r), &boxes, max))
    };
    let spot_hoods = |spots: Vec<(Point, NetId)>| -> Vec<Vec<NetId>> {
        spots
            .into_iter()
            .filter(|&(_, n)| boxes.iter().any(|b| b.0 == n))
            .map(|(at, n)| neighbourhood(n, Rect::new(at, at).inflate(2 * pitch), at, &boxes, max))
            .collect()
    };
    match kind {
        Kind::Detour => {
            let d = detour::net_detours(board, &cur.edit);
            detour::worst_nets(&d, &cur.failed).into_iter().filter_map(corridor_hood).collect()
        }
        Kind::Conflict => cur.failed.iter().copied().filter_map(corridor_hood).collect(),
        Kind::Quality => {
            let mut after = board.clone();
            after.apply(&cur.edit);
            let mut spots: Vec<(Point, NetId)> = Vec::new();
            spots.extend(quality::via_jogs(&after).iter().map(|s| (s.at, s.net)));
            spots.extend(quality::right_angles(&after).iter().map(|s| (s.at, s.net)));
            spots.extend(quality::near_pad_bends(&after).iter().map(|s| (s.at, s.net)));
            spots.extend(quality::slivers(&after).iter().map(|s| (s.at, s.net)));
            spot_hoods(spots)
        }
        Kind::Via => spot_hoods(cur.edit.new_vias.iter().map(|v| (v.pos, v.net)).collect()),
        Kind::Topology => {
            let mut after = board.clone();
            after.apply(&cur.edit);
            spot_hoods(crate::topology::defect_spots(&after))
        }
    }
}

/// Priority orders to try for `hood`: all permutations for ≤ 3 nets, else three heuristics
/// (worst excess first, shortest HPWL first, longest HPWL first).
pub(crate) fn orders(board: &Board, cur: &RouteOutcome, hood: &[NetId]) -> Vec<Vec<NetId>> {
    if hood.len() <= 3 {
        let mut out = Vec::new();
        permute(&mut hood.to_vec(), 0, &mut out);
        out.sort_by_key(|o| o.iter().map(|n| hood.iter().position(|h| h == n)).collect::<Vec<_>>());
        return out;
    }
    let d = detour::net_detours(board, &cur.edit);
    let excess = |n: NetId| d.iter().find(|x| x.net == n).map_or(0.0, detour::NetDetour::excess_nm);
    let pads = board.pads_by_net();
    let hpwl = |n: NetId| {
        let pts: Vec<Point> = pads[n.idx()].iter().map(|&p| board.pad_position(p)).collect();
        Rect::from_points(&pts).map_or(0, |r| r.width() + r.height())
    };
    let mut by_excess = hood.to_vec();
    by_excess.sort_by(|&a, &b| excess(b).total_cmp(&excess(a)).then(a.cmp(&b)));
    let mut by_hpwl = hood.to_vec();
    by_hpwl.sort_by_key(|&n| (hpwl(n), n));
    let mut rev = by_hpwl.clone();
    rev.reverse();
    let mut out = vec![by_excess];
    for o in [by_hpwl, rev] {
        if !out.contains(&o) {
            out.push(o);
        }
    }
    out
}

fn permute(v: &mut Vec<NetId>, k: usize, out: &mut Vec<Vec<NetId>>) {
    if k + 1 >= v.len() {
        out.push(v.clone());
        return;
    }
    for i in k..v.len() {
        v.swap(k, i);
        permute(v, k + 1, out);
        v.swap(k, i);
    }
}

/// `board` with all copper of `cur` outside `hood` fixed as existing copper.
pub(crate) fn fixed_board(board: &Board, cur: &BoardEdit, hood: &[NetId]) -> Board {
    let mut b = board.clone();
    let keep = |n: NetId| !hood.contains(&n);
    b.tracks.extend(
        cur.new_tracks
            .iter()
            .filter(|t| keep(t.net))
            .map(|t| Track { origin: Origin::Existing, ..t.clone() }),
    );
    b.arcs.extend(
        cur.new_arcs
            .iter()
            .filter(|t| keep(t.net))
            .map(|t| ArcTrack { origin: Origin::Existing, ..t.clone() }),
    );
    b.vias.extend(
        cur.new_vias
            .iter()
            .filter(|t| keep(t.net))
            .map(|t| Via { origin: Origin::Existing, ..t.clone() }),
    );
    b
}

const fn one_window() -> u32 {
    1
}

/// `cur` with the change from `base` to `next` made too, where that touches none of the copper
/// that differs between `base` and `cur`, and completes more connections (or passes `mode`).
pub(crate) fn merged(
    board: &Board,
    base: &BoardEdit,
    cur: &Accepted,
    next: &BoardEdit,
    mode: Accept,
) -> Option<Accepted> {
    /// `cur` without what `next` lacks of `base`, plus what `next` adds to it. Both keep the
    /// order of `base`.
    fn patch<T: Clone + PartialEq>(base: &[T], cur: &[T], next: &[T]) -> Option<Vec<T>> {
        let mut added = next.iter().peekable();
        let gone: Vec<&T> = base.iter().filter(|&b| added.next_if(|&n| n == b).is_none()).collect();
        let mut out = cur.to_vec();
        for g in gone {
            out.remove(out.iter().position(|t| t == g)?);
        }
        out.extend(added.cloned());
        Some(out)
    }
    let mut edit = cur.out.edit.clone();
    edit.new_tracks = patch(&base.new_tracks, &edit.new_tracks, &next.new_tracks)?;
    edit.new_arcs = patch(&base.new_arcs, &edit.new_arcs, &next.new_arcs)?;
    edit.new_vias = patch(&base.new_vias, &edit.new_vias, &next.new_vias)?;
    let g = gate(board, &edit)?;
    if matches!(mode, Accept::Sideways { .. }) && g.missing >= cur.gate.missing {
        return None;
    }
    let mut failed: Vec<NetId> = g.unconnected.iter().map(|u| u.net).collect();
    failed.sort_unstable();
    failed.dedup();
    let m = measure(board, &edit, &failed);
    let g = accepts(board, mode, &edit, &m, &cur.metrics, &cur.gate)?;
    let mut out = cur.out.clone();
    (out.edit, out.failed) = (edit, failed);
    out.stats.nets_failed = out.failed.len();
    out.stats.lns_accepted += 1;
    Some(Accepted { out, metrics: m, gate: g })
}

/// An accepted improvement.
#[derive(Clone)]
pub(crate) struct Accepted {
    pub(crate) out: RouteOutcome,
    pub(crate) metrics: Metrics,
    pub(crate) gate: Gate,
}

/// When a re-routed neighbourhood replaces the current result.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum Accept {
    /// Pareto improvement of every quality figure, no more missing connections.
    Pareto,
    /// Closer to a rival result: see [`Figures::closer_to`] (`current` is the result the
    /// neighbourhood is re-routed from).
    Toward { rival: Figures, current: Figures },
    /// More connections complete (never fewer, no critical net loses one); on equal
    /// completion the Pareto rule decides.
    Completion,
    /// As many connections complete but other ones, or up to `up` fewer: not better, a place
    /// to go on from.
    Sideways { up: usize },
    /// A lower weighted cost ([`Metrics::cost_um`]), no fewer connections complete.
    Cheaper,
    /// The longest member of the board's match group with this index falls below this
    /// length; no fewer connections complete.
    Shorter { group: usize, below: Coord },
}

impl Accept {
    /// How many more connections a result may leave open.
    pub(crate) fn up(self) -> usize {
        if let Self::Sideways { up } = self { up } else { 0 }
    }
}

/// `hood` without the nets of coupled pairs (re-routing one net alone would break the
/// coupling).
pub(crate) fn coupled_free(board: &Board, cur: &RouteOutcome, hood: &[NetId]) -> Vec<NetId> {
    hood.iter()
        .copied()
        .filter(|&n| {
            !ferroute_board::pairs::pair_of(board, n)
                .is_some_and(|p| cur.stats.coupled_pairs.contains(&p.name(board)))
        })
        .collect()
}

/// `cur`'s copper and failed nets outside `hood`, with `edit`'s copper and `failed` (both
/// for nets of `hood`) in their place.
fn splice(
    cur: &RouteOutcome,
    hood: &[NetId],
    edit: &BoardEdit,
    failed: &[NetId],
) -> (BoardEdit, Vec<NetId>) {
    let out_hood = |n: NetId| !hood.contains(&n);
    let mut out = BoardEdit {
        moves: cur.edit.moves.clone(),
        new_tracks: cur.edit.new_tracks.iter().filter(|t| out_hood(t.net)).cloned().collect(),
        new_arcs: cur.edit.new_arcs.iter().filter(|t| out_hood(t.net)).cloned().collect(),
        new_vias: cur.edit.new_vias.iter().filter(|t| out_hood(t.net)).cloned().collect(),
        zone_fills: Vec::new(),
        new_zones: Vec::new(),
    };
    out.new_tracks.extend(edit.new_tracks.iter().cloned());
    out.new_arcs.extend(edit.new_arcs.iter().cloned());
    out.new_vias.extend(edit.new_vias.iter().cloned());
    let mut f: Vec<NetId> = cur.failed.iter().copied().filter(|&n| out_hood(n)).collect();
    f.extend(failed.iter().copied());
    f.sort_unstable();
    f.dedup();
    (out, f)
}

/// The oracle gate of `edit` (measured as `m`) if it replaces the current result (`cur_m`,
/// `cur_gate`) under `mode`.
fn accepts(
    board: &Board,
    mode: Accept,
    edit: &BoardEdit,
    m: &Metrics,
    cur_m: &Metrics,
    cur_gate: &Gate,
) -> Option<Gate> {
    let no_worse = |g: &Gate| {
        g.missing <= cur_gate.missing + mode.up()
            && g.acute <= cur_gate.acute
            && g.critical_missing <= cur_gate.critical_missing
    };
    match mode {
        Accept::Pareto => {
            if !m.improves_on(cur_m) {
                return None;
            }
            gate(board, edit).filter(no_worse)
        }
        Accept::Toward { rival, current } => {
            if !Figures::of(board, edit, m).closer_to(&rival, &current) {
                return None;
            }
            gate(board, edit).filter(no_worse)
        }
        Accept::Completion => {
            let g = gate(board, edit)?;
            let better = g.missing < cur_gate.missing
                || (g.missing == cur_gate.missing && m.improves_on(cur_m));
            (better && g.acute <= cur_gate.acute && g.critical_missing <= cur_gate.critical_missing)
                .then_some(g)
        }
        Accept::Sideways { .. } => gate(board, edit).filter(no_worse),
        Accept::Cheaper => {
            (m.cost_um() < cur_m.cost_um()).then(|| gate(board, edit))?.filter(no_worse)
        }
        Accept::Shorter { group, below } => {
            let mut after = board.clone();
            after.apply(edit);
            let shorter = crate::matched::longest(&after, group).is_some_and(|(_, l)| l < below);
            (shorter && m.failed <= cur_m.failed).then(|| gate(board, edit))?.filter(no_worse)
        }
    }
}

/// Widenings of a graft's neighbourhood by the nets its donor copper collides with
/// ([`graft`] with `closure`).
const CLOSURE_STEPS: usize = 3;
/// Largest neighbourhood a widened graft may reach.
const CLOSURE_MAX_NETS: usize = 12;

/// `cur` with the copper of the nets of `hood` taken from `donor` (another routing of the
/// same placed board), if that is accepted under `mode`. Nets of coupled pairs in either
/// routing keep `cur`'s copper.
///
/// With `closure`, a refused graft is widened by the nets of `cur` the donor's copper
/// collides with ([`conflicts`]) and tried again, up to [`CLOSURE_STEPS`] times and
/// [`CLOSURE_MAX_NETS`] nets: the donor's copper for a net often runs where `cur` has
/// other nets' copper, which then has to come from the donor too (an ejection chain).
#[allow(clippy::too_many_arguments)]
pub(crate) fn graft(
    board: &Board,
    cur: &RouteOutcome,
    cur_m: &Metrics,
    cur_gate: &Gate,
    hood: &[NetId],
    donor: &RouteOutcome,
    mode: Accept,
    closure: bool,
) -> Option<Accepted> {
    if let Some(a) = graft_once(board, cur, cur_m, cur_gate, hood, donor, mode) {
        return Some(a);
    }
    if !closure {
        return None;
    }
    let mut hood = hood.to_vec();
    for _ in 0..CLOSURE_STEPS {
        let more = conflicts(board, cur, &hood, donor);
        if more.is_empty() || hood.len() + more.len() > CLOSURE_MAX_NETS {
            return None;
        }
        hood.extend(more);
        if let Some(a) = graft_once(board, cur, cur_m, cur_gate, &hood, donor, mode) {
            return Some(a);
        }
    }
    None
}

/// The nets outside `hood` whose new copper in `cur` the new copper of `donor` for the nets
/// of `hood` comes within clearance of on a shared layer (exact hull predicates), sorted.
fn conflicts(
    board: &Board,
    cur: &RouteOutcome,
    hood: &[NetId],
    donor: &RouteOutcome,
) -> Vec<NetId> {
    let in_hood = |n: NetId| hood.contains(&n);
    let copper = |edit: &BoardEdit, keep: &dyn Fn(NetId) -> bool| -> Vec<(Hull, LayerSet, NetId)> {
        let tracks = edit.new_tracks.iter().filter(|t| keep(t.net)).map(|t| {
            (Hull::capsule(t.start, t.end, t.width / 2), LayerSet::single(t.layer), t.net)
        });
        let vias = edit
            .new_vias
            .iter()
            .filter(|v| keep(v.net))
            .map(|v| (Hull::disk(v.pos, v.diameter / 2), v.layers, v.net));
        tracks.chain(vias).collect()
    };
    let theirs = copper(&donor.edit, &in_hood);
    let mut out: Vec<NetId> = copper(&cur.edit, &|n| !in_hood(n))
        .into_iter()
        .filter(|(h, ls, net)| {
            theirs.iter().any(|(d, dl, dn)| {
                dl.intersects(*ls) && d.clearance_violated(h, board.clearance_between(*dn, *net))
            })
        })
        .map(|(_, _, net)| net)
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

fn graft_once(
    board: &Board,
    cur: &RouteOutcome,
    cur_m: &Metrics,
    cur_gate: &Gate,
    hood: &[NetId],
    donor: &RouteOutcome,
    mode: Accept,
) -> Option<Accepted> {
    let hood = coupled_free(board, cur, &coupled_free(board, donor, hood));
    if hood.is_empty() {
        return None;
    }
    let in_hood = |n: NetId| hood.contains(&n);
    let part = BoardEdit {
        moves: Vec::new(),
        new_tracks: donor.edit.new_tracks.iter().filter(|t| in_hood(t.net)).cloned().collect(),
        new_arcs: donor.edit.new_arcs.iter().filter(|t| in_hood(t.net)).cloned().collect(),
        new_vias: donor.edit.new_vias.iter().filter(|t| in_hood(t.net)).cloned().collect(),
        zone_fills: Vec::new(),
        new_zones: Vec::new(),
    };
    let part_failed: Vec<NetId> = donor.failed.iter().copied().filter(|&n| in_hood(n)).collect();
    let (edit, failed) = splice(cur, &hood, &part, &part_failed);
    let m = measure(board, &edit, &failed);
    let g = accepts(board, mode, &edit, &m, cur_m, cur_gate)?;
    let lost = |f: &[NetId]| f.iter().filter(|&&n| in_hood(n)).count();
    let mut out = cur.clone();
    out.stats.nets_routed =
        (cur.stats.nets_routed + lost(&cur.failed)).saturating_sub(lost(&failed));
    out.edit = edit;
    out.failed = failed;
    out.stats.nets_failed = out.failed.len();
    Some(Accepted { out, metrics: m, gate: g })
}

/// `cand`, a re-route of `hood` on the board with every other net's copper fixed, spliced
/// into `cur` if `mode` accepts the result.
/// Whether a re-routed candidate (`edit` and `failed` spliced into the current result,
/// before the gridless polish) can still pass [`accepts`]: the polish changes neither its
/// failed nets nor its connectivity, so one that already loses on them is refused before
/// it. Exact (a necessary condition of [`accepts`]), so results never change.
fn can_accept(
    board: &Board,
    mode: Accept,
    edit: &BoardEdit,
    failed: &[NetId],
    cur_m: &Metrics,
    cur_gate: &Gate,
) -> bool {
    match mode {
        Accept::Pareto | Accept::Shorter { .. } => failed.len() <= cur_m.failed,
        Accept::Toward { .. } => true,
        Accept::Completion | Accept::Sideways { .. } | Accept::Cheaper => {
            let mut after = board.clone();
            after.apply(edit);
            let items = ferroute_drc::copper_items(&after);
            let c = ferroute_drc::connectivity::analyse(&after, &items);
            let critical = c
                .unconnected
                .iter()
                .filter(|u| ferroute_board::policy::criticality(board, u.net).tier <= 1)
                .count();
            critical <= cur_gate.critical_missing
                && (c.connections_missing < cur_gate.missing
                    || (c.connections_missing <= cur_gate.missing + mode.up()
                        && (mode != Accept::Completion || failed.len() <= cur_m.failed)))
        }
    }
}

fn accept_reroute(
    board: &Board,
    cur: &RouteOutcome,
    cur_m: &Metrics,
    cur_gate: &Gate,
    hood: &[NetId],
    cand: &RouteOutcome,
    mode: Accept,
) -> Option<Accepted> {
    let (edit, failed) = splice(cur, hood, &cand.edit, &cand.failed);
    let m = measure(board, &edit, &failed);
    let g = accepts(board, mode, &edit, &m, cur_m, cur_gate)?;
    let old_failed_in_hood = cur.failed.iter().filter(|n| hood.contains(n)).count();
    let mut out = cur.clone();
    out.edit = edit;
    out.failed = failed;
    out.stats.nets_routed = (cur.stats.nets_routed + cand.stats.nets_routed)
        .saturating_sub(hood.len().saturating_sub(old_failed_in_hood));
    out.stats.nets_failed = out.failed.len();
    out.stats.drc_gate_rips += cand.stats.drc_gate_rips;
    Some(Accepted { out, metrics: m, gate: g })
}

/// Nets with more pads than this stay fixed copper in a topological window re-route
/// ([`replan_topo`]): re-routing a power or ground net wholly costs most of the call
/// (`bga_256_4l`: 4 s against 1 s per window, two more connections closed in all). A window
/// for an open connection of such a net gets no topological re-route at all: on
/// `bga_484_6l` those took 16 windows of about 100 s each, for one accepted that changed
/// nothing in the result.
const TOPO_WINDOW_MAX_PADS: usize = 16;

/// The nets of `hood` a topological window re-route takes (`pads`: pad count per net):
/// those of at most [`TOPO_WINDOW_MAX_PADS`] pads, none if the failed net `own` has more.
fn topo_window_nets(pads: &[usize], hood: Vec<NetId>, own: NetId) -> Vec<NetId> {
    let small = |n: NetId| pads[n.idx()] <= TOPO_WINDOW_MAX_PADS;
    if !small(own) {
        return Vec::new();
    }
    hood.into_iter().filter(|&n| small(n)).collect()
}

/// Re-routes `hood` with the topological core (one round on its own, then the lattice for
/// the nets it leaves incomplete) and returns the result if `mode` accepts it. Gridless
/// channels can pass where no lattice row fits: the window fallback of
/// [`crate::TopoConfig::windows`]. Nets of more than [`TOPO_WINDOW_MAX_PADS`] pads stay as
/// they are; if `own` (the open connection's net) is one of them, nothing is tried.
///
/// # Errors
/// [`RouteError`] from the router.
pub(crate) fn replan_topo(
    board: &Board,
    cfg: &RouterConfig,
    now: &Accepted,
    hood: &[NetId],
    own: NetId,
    side: Option<&mut Vec<Accepted>>,
) -> Result<Option<Accepted>, RouteError> {
    let Accepted { out: cur, metrics: cur_m, gate: cur_gate } = now;
    let pads: Vec<usize> = board.pads_by_net().iter().map(Vec::len).collect();
    let hood = topo_window_nets(&pads, coupled_free(board, cur, hood), own);
    if hood.is_empty() {
        return Ok(None);
    }
    let fixed = fixed_board(board, &cur.edit, &hood);
    let mut sub = RouterConfig {
        core: crate::Core::Topo,
        nets: Some(hood.clone()),
        order_rounds: 0,
        lns: LnsConfig { rounds: 0, ..cfg.lns },
        swaps: crate::Swaps::Off,
        // A few nets at a time: nothing to batch, and the plain search is faster.
        batch: None,
        ..cfg.clone()
    };
    sub.topo.best_of = false;
    sub.topo.windows = false;
    sub.topo.rounds = 1;
    let cand = crate::topo::route(&fixed, &sub)?;
    let Some(side) = side else {
        return Ok(accept_reroute(board, cur, cur_m, cur_gate, &hood, &cand, Accept::Completion));
    };
    let acc = accept_reroute(board, cur, cur_m, cur_gate, &hood, &cand, Accept::Sideways { up: 0 });
    Ok(acc.and_then(|a| better_or_aside(a, cur_m, cur_gate, side)))
}

/// `a` if it completes more than the current result (or as much with a Pareto gain),
/// else it goes to `side`.
fn better_or_aside(
    a: Accepted,
    cur_m: &Metrics,
    cur_gate: &Gate,
    side: &mut Vec<Accepted>,
) -> Option<Accepted> {
    if a.gate.missing < cur_gate.missing || a.metrics.improves_on(cur_m) {
        return Some(a);
    }
    side.push(a);
    None
}

/// Re-routes `hood` in each of the priority orders `tries` (nets not in `hood` are dropped
/// from them); returns the first result accepted under `mode`, in sequence. With `side`,
/// `mode` is [`Accept::Completion`], and refused results with as many connections open go
/// there.
pub(crate) fn replan_with(
    board: &Board,
    cfg: &RouterConfig,
    now: &Accepted,
    hood: &[NetId],
    tries: &[Vec<NetId>],
    mode: Accept,
    mut side: Option<&mut Vec<Accepted>>,
) -> Result<Option<Accepted>, RouteError> {
    let Accepted { out: cur, metrics: cur_m, gate: cur_gate } = now;
    let mode = if side.is_some() { Accept::Sideways { up: 0 } } else { mode };
    // Coupled pairs stay as built.
    let hood = coupled_free(board, cur, hood);
    let hood = hood.as_slice();
    if hood.is_empty() {
        return Ok(None);
    }
    let fixed = fixed_board(board, &cur.edit, hood);
    let sub = RouterConfig {
        nets: Some(hood.to_vec()),
        order_rounds: 0,
        lns: LnsConfig { rounds: 0, ..cfg.lns },
        swaps: crate::Swaps::Off,
        // A few nets at a time: nothing to batch, and the plain search is faster.
        batch: None,
        ..cfg.clone()
    };
    // Legality, lattice and direct links depend only on `fixed`: built once for all orders.
    let prep = prepare(&fixed, &sub)?;
    let viable = |edit: &BoardEdit, failed: &[NetId]| {
        let (edit, failed) = splice(cur, hood, edit, failed);
        can_accept(board, mode, &edit, &failed, cur_m, cur_gate)
    };
    let eval = |order: &Vec<NetId>| -> Result<Option<Accepted>, RouteError> {
        let order_cfg = RouterConfig { first: order.clone(), ..sub.clone() };
        let Some(cand) = route_prepared_if(&prep, &order_cfg, &viable)? else { return Ok(None) };
        Ok(accept_reroute(board, cur, cur_m, cur_gate, hood, &cand, mode))
    };
    // Each order is an independent pure evaluation: chunks run in parallel, but the first
    // accepted order *in sequence* wins, so the result never depends on the thread count.
    let chunk = rayon::current_num_threads().max(1);
    for batch in tries.chunks(chunk) {
        let results: Vec<Result<Option<Accepted>, RouteError>> =
            batch.par_iter().map(&eval).collect();
        for r in results {
            let Some(acc) = r? else { continue };
            let acc = match side.as_deref_mut() {
                Some(side) => better_or_aside(acc, cur_m, cur_gate, side),
                None => Some(acc),
            };
            if acc.is_some() {
                return Ok(acc);
            }
        }
    }
    Ok(None)
}

/// The last step for a routing that stays incomplete: whatever single connections of its open
/// nets fit between the finished copper are added. Negotiation gives up a net as a whole when
/// one of its connections is in conflict, and the re-routes compare whole nets too. Returns
/// `out` unless the oracle finds fewer open connections and nothing new.
///
/// # Errors
/// [`RouteError`] from the router.
pub fn add_branches(
    board: &Board,
    cfg: &RouterConfig,
    out: RouteOutcome,
) -> Result<RouteOutcome, RouteError> {
    let nets = coupled_free(board, &out, &out.failed);
    if nets.is_empty() || cfg.deadline.expired() {
        return Ok(out);
    }
    let sub = RouterConfig {
        core: crate::Core::Lattice,
        nets: Some(nets),
        keep_branches: true,
        order_rounds: 0,
        lns: LnsConfig { rounds: 0, ..cfg.lns },
        batch: None,
        ..cfg.clone()
    };
    let cand = crate::route(&fixed_board(board, &out.edit, &[]), &sub)?;
    let mut edit = out.edit.clone();
    edit.new_tracks.extend(cand.edit.new_tracks);
    edit.new_arcs.extend(cand.edit.new_arcs);
    edit.new_vias.extend(cand.edit.new_vias);
    let (Some(was), Some(now)) = (gate(board, &out.edit), gate(board, &edit)) else {
        return Ok(out);
    };
    if now.missing >= was.missing || now.acute > was.acute {
        return Ok(out);
    }
    tracing::info!(before = was.missing, after = now.missing, "single branches added");
    let mut better = out;
    better.edit = edit;
    better.failed.retain(|n| now.unconnected.iter().any(|u| u.net == *n));
    better.stats.nets_failed = better.failed.len();
    recount(board, &mut better);
    Ok(better)
}

/// [`add_branches`], and for what stays open once more on the lattice of the most common pin
/// raster ([`crate::lean::raster_pitch`]), which has lines midway between the pins.
///
/// # Errors
/// [`RouteError`] from the router.
pub fn add_branches_on_raster(
    board: &Board,
    cfg: &RouterConfig,
    out: RouteOutcome,
) -> Result<RouteOutcome, RouteError> {
    let out = add_branches(board, cfg, out)?;
    if out.failed.is_empty() || cfg.pitch.is_some() || cfg.deadline.expired() {
        return Ok(out);
    }
    let usual = crate::setup(board, cfg)?.pitch * Coord::from(cfg.split_pitch.max(1));
    match crate::lean::raster_pitch(board, usual) {
        Some(p) => add_branches(board, &RouterConfig { pitch: Some(p), ..cfg.clone() }, out),
        None => Ok(out),
    }
}

/// Room around a local window's ripped copper that its lattice covers, in pitches.
const LOCAL_MARGIN: Coord = 24;

/// The traces a local re-route gives up.
pub(crate) enum Crossing {
    /// Those that touch a box.
    Window(Rect),
    /// Those in the way of a connection, which would take the box.
    Way(Way, Rect),
    /// Those in the way of a net's better tree, and all of the net's own.
    Tree(Way, NetId, Rect),
}

impl Crossing {
    fn bbox(&self) -> Rect {
        let (Self::Window(r) | Self::Way(_, r) | Self::Tree(_, _, r)) = *self;
        r
    }

    fn hits(&self, board: &Board, net: NetId, hull: &Hull, layers: LayerSet) -> bool {
        match self {
            Self::Window(r) => {
                hull.bbox().intersects(*r)
                    && hull.clearance_violated(&Hull::polygon(&r.corners(), 0), 0)
            }
            Self::Way(w, _) => w.meets(board, net, hull, layers),
            Self::Tree(w, own, _) => net == *own || w.meets(board, net, hull, layers),
        }
    }
}

/// `edit` without the copper of `hood` that `crossing` hits, and without the dead ends that
/// leaves: branches go from junction to junction. Also the box of what went.
fn without_crossing(
    board: &Board,
    edit: &BoardEdit,
    hood: &[NetId],
    crossing: &Crossing,
) -> (BoardEdit, Option<Rect>) {
    let hit = |n: NetId, h: &Hull, layers: LayerSet| crossing.hits(board, n, h, layers);
    let on = LayerSet::single;
    // Dead ends of other nets are not this window's business.
    let ours = |n: NetId| hood.contains(&n);
    let mut left = edit.clone();
    left.new_tracks.retain(|t| ours(t.net) && !hit(t.net, &t.hull(), on(t.layer)));
    left.new_arcs.retain(|a| ours(a.net) && !a.hulls().iter().any(|h| hit(a.net, h, on(a.layer))));
    left.new_vias.retain(|v| ours(v.net) && !hit(v.net, &v.hull(), v.layers));
    let (left, ..) = crate::topology::trim_dangling(board, &left);
    let mut out = edit.clone();
    out.new_tracks.retain(|t| !ours(t.net) || left.new_tracks.contains(t));
    out.new_arcs.retain(|a| !ours(a.net) || left.new_arcs.contains(a));
    out.new_vias.retain(|v| !ours(v.net) || left.new_vias.contains(v));
    let tracks = edit.new_tracks.iter().filter(|t| ours(t.net) && !out.new_tracks.contains(t));
    let arcs = edit.new_arcs.iter().filter(|a| ours(a.net) && !out.new_arcs.contains(a));
    let vias = edit.new_vias.iter().filter(|v| ours(v.net) && !out.new_vias.contains(v));
    let gone = tracks
        .map(|t| t.hull().bbox())
        .chain(arcs.flat_map(|a| a.hulls()).map(|h| h.bbox()))
        .chain(vias.map(|v| v.hull().bbox()))
        .reduce(Rect::union);
    (out, gone)
}

/// What the local re-routes of a window search came to that were refused.
#[derive(Clone, Default)]
pub(crate) struct Aside {
    /// Results worth going on from, latest last.
    pub results: Vec<Accepted>,
    /// The re-routes made ([`redo_key`]). The same one again has the same result.
    done: BTreeSet<u64>,
}

impl Aside {
    /// Adds what `other` has beyond a copy of `self` without results.
    pub fn extend(&mut self, other: Self) {
        self.results.extend(other.results);
        self.done.extend(other.done);
    }

    /// A copy for a search beside this one.
    pub fn beside(&self) -> Self {
        Self { results: Vec::new(), done: self.done.clone() }
    }
}

/// Stands for a local re-route: the copper that stays, in any order, and what is routed how.
/// (Two different ones with one key would only cost an attempt.)
fn redo_key(left: &BoardEdit, sub: &RouterConfig, tries: &[Vec<NetId>]) -> u64 {
    let on = |l: LayerId| LayerSet::single(l).0;
    let mut copper: Vec<(NetId, u64, [Coord; 8])> = Vec::new();
    for t in &left.new_tracks {
        let (a, b) = (t.start, t.end);
        copper.push((t.net, on(t.layer), [a.x, a.y, b.x, b.y, t.width, 0, 0, 0]));
    }
    for t in &left.new_arcs {
        let (a, m, b) = (t.start, t.mid, t.end);
        copper.push((t.net, on(t.layer), [a.x, a.y, b.x, b.y, t.width, m.x, m.y, 1]));
    }
    for v in &left.new_vias {
        copper.push((v.net, v.layers.0, [v.pos.x, v.pos.y, v.diameter, v.drill, 0, 0, 0, 2]));
    }
    copper.sort_unstable();
    let mut h = rustc_hash::FxHasher::default();
    copper.hash(&mut h);
    let how = (sub.split_pitch, sub.all_round, sub.side_entries, sub.off_centre_ends);
    (&sub.nets, sub.area, tries, how, sub.exposed_via_pad).hash(&mut h);
    h.finish()
}

/// Re-routes the branches of `hood` that `crossing` hits together with the open connection
/// there, all other copper being fixed: [`replan_with`] for [`LnsConfig::window_local`]. New
/// traces may join what is left of their nets. Under [`Accept::Cheaper`] the cheapest of the
/// orders counts, otherwise the first that completes more.
#[allow(clippy::too_many_arguments)]
pub(crate) fn replan_local(
    board: &Board,
    cfg: &RouterConfig,
    now: &Accepted,
    hood: &[NetId],
    tries: &[Vec<NetId>],
    crossing: &Crossing,
    mode: Accept,
    mut side: Option<&mut Aside>,
) -> Result<Option<Accepted>, RouteError> {
    let Accepted { out: cur, metrics: cur_m, gate: cur_gate } = now;
    let hood = coupled_free(board, cur, hood);
    let (left, gone) = without_crossing(board, &cur.edit, &hood, crossing);
    if gone.is_none() && cfg.split_pitch <= 1 && !cfg.all_round {
        return Ok(None); // The same routes as before, on the same lattice.
    }
    let gone = gone.unwrap_or(crossing.bbox());
    let pitch = if cur.stats.pitch > 0 { cur.stats.pitch } else { default_pitch(&board.rules) };
    let fixed = fixed_board(board, &left, &[]);
    let sub = RouterConfig {
        nets: Some(hood),
        keep_branches: true,
        area: Some(crossing.bbox().union(gone).inflate(LOCAL_MARGIN * pitch)),
        order_rounds: 0,
        lns: LnsConfig { rounds: 0, ..cfg.lns },
        swaps: crate::Swaps::Off,
        batch: None,
        ..cfg.clone()
    };
    if side.as_deref_mut().is_some_and(|s| !s.done.insert(redo_key(&left, &sub, tries))) {
        return Ok(None);
    }
    let prep = prepare(&fixed, &sub)?;
    let eval = |order: &Vec<NetId>| -> Result<Option<Accepted>, RouteError> {
        let with = |new: &BoardEdit| {
            let mut edit = left.clone();
            edit.new_tracks.extend(new.new_tracks.iter().cloned());
            edit.new_arcs.extend(new.new_arcs.iter().cloned());
            edit.new_vias.extend(new.new_vias.iter().cloned());
            edit
        };
        let viable = |new: &BoardEdit, _: &[NetId]| {
            can_accept(board, mode, &with(new), &[], cur_m, cur_gate)
        };
        let first = RouterConfig { first: order.clone(), ..sub.clone() };
        let Some(cand) = route_prepared_if(&prep, &first, &viable)? else { return Ok(None) };
        let edit = with(&cand.edit);
        let Some(g) = gate(board, &edit) else { return Ok(None) };
        let mut failed: Vec<NetId> = g.unconnected.iter().map(|u| u.net).collect();
        failed.sort_unstable();
        failed.dedup();
        let m = measure(board, &edit, &failed);
        let Some(g) = accepts(board, mode, &edit, &m, cur_m, cur_gate) else {
            return Ok(None);
        };
        let mut out = cur.clone();
        (out.edit, out.failed) = (edit, failed);
        out.stats.nets_failed = out.failed.len();
        Ok(Some(Accepted { out, metrics: m, gate: g }))
    };
    let results: Vec<_> = tries.par_iter().map(eval).collect();
    if mode == Accept::Cheaper {
        let all: Vec<Option<Accepted>> = results.into_iter().collect::<Result<_, _>>()?;
        return Ok(all.into_iter().flatten().min_by_key(|a| (a.gate.missing, a.metrics.cost_um())));
    }
    for r in results {
        let Some(acc) = r? else { continue };
        if acc.gate.missing < cur_gate.missing {
            return Ok(Some(acc));
        }
        if let Some(side) = side.as_deref_mut() {
            side.results.push(acc);
        }
    }
    Ok(None)
}

/// Improves `out` (a routing of `board`) by re-routing small neighbourhoods of nets
/// together; see the module docs. Never returns anything worse than `out`.
///
/// # Errors
/// [`RouteError`] from the underlying router.
pub fn improve(
    board: &Board,
    cfg: &RouterConfig,
    out: RouteOutcome,
) -> Result<RouteOutcome, RouteError> {
    let lc = cfg.lns;
    if lc.rounds == 0 {
        return Ok(out);
    }
    // These rounds tidy the copper and seldom close a connection. After swaps, and wherever there
    // is a time limit, the windows go first; a small board is quick enough for both.
    let large = || {
        let pads = board.pads_by_net();
        pads.iter().skip(1).map(|p| p.len().saturating_sub(1)).sum::<usize>() > lc.small_board
    };
    let mut out = out;
    if !out.failed.is_empty() && (out.swapped() || cfg.deadline.is_timed() && large()) {
        if lc.window_rounds > 0 {
            out = crate::window::improve_windows(board, cfg, out)?;
        }
        if !out.failed.is_empty() {
            return Ok(out);
        }
    }
    let (mut out, m) =
        rounds(board, cfg, out, 0x4C4E_5332, &KINDS, Grafts::None, |_, _| Some(Accept::Pareto))?;
    let Some(m) = m else { return Ok(out) };
    refresh_stats(board, &mut out, &m);
    if lc.window_rounds > 0 {
        out = crate::window::improve_windows(board, cfg, out)?;
    }
    Ok(out)
}

/// The counts a routed result is ranked on against a rival (the engine's core guard),
/// lower is better: failed nets, vias, slivers, right angles, via jogs, near-pad bends,
/// s-jogs, self-overlaps and wirelength (µm).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Figures(pub [u64; 10]);

impl Figures {
    /// The figures of a result's statistics.
    #[must_use]
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn of_stats(s: &crate::RouteStats) -> Self {
        Self([
            s.nets_failed as u64,
            s.vias as u64,
            s.slivers as u64,
            s.right_angle_bends as u64,
            s.via_jogs as u64,
            s.near_pad_bends as u64,
            s.s_jogs as u64,
            s.self_overlaps as u64,
            (s.wirelength_nm / 1e3).round() as u64,
            s.plane_gap_um,
        ])
    }

    /// The figures of `edit` on `board`, measured as `m` (the counts [`refresh_stats`]
    /// reports).
    pub(crate) fn of(board: &Board, edit: &BoardEdit, m: &Metrics) -> Self {
        let mut after = board.clone();
        after.apply(edit);
        let audit = crate::topology::audit(&after);
        Self([
            m.failed as u64,
            m.vias as u64,
            m.slivers as u64,
            m.right_angles as u64,
            m.via_jogs as u64,
            m.near_pad_bends as u64,
            audit.s_jogs as u64,
            audit.self_overlaps as u64,
            m.wire_um,
            m.gap_um,
        ])
    }

    /// By how much each figure exceeds `rival`'s.
    fn excess(&self, rival: &Self) -> [u64; 10] {
        std::array::from_fn(|i| self.0[i].saturating_sub(rival.0[i]))
    }

    /// Whether `self` is within `rival` on every figure (no worse anywhere).
    #[must_use]
    pub fn within(&self, rival: &Self) -> bool {
        self.excess(rival) == [0; 10]
    }

    /// Is `self` closer to `rival` than `current` is? Its excess over the rival is a Pareto
    /// improvement of `current`'s: no figure exceeds the rival by more, one by less. A
    /// figure within the rival may grow up to the rival's, so counts the result has to
    /// spare pay for the ones it lacks (fewer vias for a shorter path); it never ends
    /// worse than both `current` and the rival.
    #[must_use]
    pub fn closer_to(&self, rival: &Self, current: &Self) -> bool {
        let (e, c) = (self.excess(rival), current.excess(rival));
        e.iter().zip(&c).all(|(a, b)| a <= b) && e != c
    }
}

/// Re-routes neighbourhoods of `out` toward `rival`'s figures (the lattice pipeline's
/// result in the engine's core guard): a neighbourhood's re-route replaces the current
/// result when it is [closer to the rival](Figures::closer_to) and passes the oracle gate
/// with no more missing connections or acute angles. Once the result is within the rival
/// on every figure, a tie the guard cannot keep, the rounds go on under the strict rule:
/// no figure higher, one lower ([`toward`]). Never more failed nets, and no figure past
/// both `out`'s and the rival's.
///
/// With a `donor` (another routing of the same placed board, e.g. the rival itself), a
/// neighbourhood whose re-routes are all refused may take the donor's copper for its nets
/// instead, under the same rule and gate: the result can mix both routings.
///
/// # Errors
/// [`RouteError`] from the underlying router.
pub fn improve_toward(
    board: &Board,
    cfg: &RouterConfig,
    out: RouteOutcome,
    rival: &Figures,
    donor: Option<&RouteOutcome>,
) -> Result<RouteOutcome, RouteError> {
    let mode = |out: &RouteOutcome, m: &Metrics| Some(toward(board, out, m, rival));
    let grafts = donor.map_or(Grafts::None, Grafts::Fallback);
    let (mut out, m) = rounds(board, cfg, out, 0x544F_5744, &TOWARD_KINDS, grafts, mode)?;
    let Some(m) = m else { return Ok(out) };
    refresh_stats(board, &mut out, &m);
    Ok(out)
}

/// Like [`improve_toward`] with `donor`'s copper, but grafts only (no re-routes), each graft
/// widened by the nets its copper collides with ([`graft`] with `closure`): the engine's last
/// try for a topological result that loses to `donor` (the lattice pipeline's candidate on
/// the same placement) on a small board.
///
/// # Errors
/// [`RouteError`] from the underlying router.
pub fn graft_toward(
    board: &Board,
    cfg: &RouterConfig,
    out: RouteOutcome,
    rival: &Figures,
    donor: &RouteOutcome,
) -> Result<RouteOutcome, RouteError> {
    let mode = |out: &RouteOutcome, m: &Metrics| Some(toward(board, out, m, rival));
    let (mut out, m) =
        rounds(board, cfg, out, 0x4C41_5354, &TOWARD_KINDS, Grafts::Only(donor), mode)?;
    let Some(m) = m else { return Ok(out) };
    refresh_stats(board, &mut out, &m);
    Ok(out)
}

/// Largest part whose subsets [`cross_toward`] enumerates; a larger part is taken whole or
/// not at all.
const CROSS_MAX_PART_NETS: usize = 12;
/// Most mixes [`cross_toward`] enumerates; past that each part is taken whole or not at all.
const CROSS_MAX_MIXES: usize = 1 << 20;

/// Partition crossover (after Whitley's GPX) of `out` with `donor`, another routing of the
/// same placed board, toward `rival`'s figures. A net whose copper differs may take
/// `donor`'s copper if every net its `donor` copper comes within clearance of in `out`
/// (or whose `donor` copper comes within clearance of its copper in `out`) does too
/// ([`conflicts`]): the nets so linked form parts, and within a part of at most
/// [`CROSS_MAX_PART_NETS`] nets every set closed under that rule is a legal choice (a
/// larger part is taken whole or not at all). Every count but connectivity belongs to one
/// net, so a mix's figures are `out`'s plus the change of each net it takes, measured once
/// per net. Of the mixes that beat `rival` under the strict rule (no figure higher, one
/// lower) the one of the lowest weighted cost is measured whole and kept if it still beats
/// `rival` and passes the oracle gate with no more missing connections or acute angles.
/// Otherwise `out` is returned as it is. Parts holding a coupled pair net keep `out`'s
/// copper.
#[must_use]
pub fn cross_toward(
    board: &Board,
    mut out: RouteOutcome,
    rival: &Figures,
    donor: &RouteOutcome,
) -> RouteOutcome {
    let Some(cur_gate) = gate(board, &out.edit) else { return out };
    let cur_m = measure(board, &out.edit, &out.failed);
    let base = Figures::of(board, &out.edit, &cur_m);
    let mut nets: Vec<NetId> = copper_nets(&out.edit).chain(copper_nets(&donor.edit)).collect();
    nets.extend(out.failed.iter().chain(&donor.failed));
    nets.sort_unstable();
    nets.dedup();
    let diff: Vec<NetId> = nets
        .into_iter()
        .filter(|&n| {
            !same_copper(&out.edit, &donor.edit, n)
                || out.failed.contains(&n) != donor.failed.contains(&n)
        })
        .collect();
    let at = |n: NetId| diff.binary_search(&n).ok();
    let mut uf = ferroute_drc::connectivity::UnionFind::new(diff.len());
    let mut blocked = vec![false; diff.len()];
    // needs[i]: the nets that must come from `donor` too if net i does (net i's copper in
    // `donor` comes within clearance of theirs in `out`, or theirs in `donor` of net i's
    // in `out`).
    let mut needs: Vec<Vec<usize>> = vec![Vec::new(); diff.len()];
    for (i, &n) in diff.iter().enumerate() {
        let theirs = conflicts(board, &out, &[n], donor).into_iter().map(|m| (m, true));
        let ours = conflicts(board, donor, &[n], &out).into_iter().map(|m| (m, false));
        for (m, forward) in theirs.chain(ours) {
            let Some(j) = at(m) else {
                blocked[i] = true;
                continue;
            };
            #[allow(clippy::cast_possible_truncation)]
            uf.union(i as u32, j as u32);
            if forward { needs[i].push(j) } else { needs[j].push(i) }
        }
    }
    let free = coupled_free(board, &out, &coupled_free(board, donor, &diff));
    #[allow(clippy::cast_possible_truncation)]
    let roots: Vec<u32> = (0..diff.len()).map(|i| uf.find(i as u32)).collect();
    let bad: BTreeSet<u32> = (0..diff.len())
        .filter(|&i| blocked[i] || !free.contains(&diff[i]))
        .map(|i| roots[i])
        .collect();
    let mut parts: Vec<(u32, Vec<usize>)> = Vec::new();
    for (i, &r) in roots.iter().enumerate().filter(|(_, r)| !bad.contains(r)) {
        match parts.iter_mut().find(|(q, _)| *q == r) {
            Some((_, v)) => v.push(i),
            None => parts.push((r, vec![i])),
        }
    }
    let parts: Vec<Vec<usize>> = parts.into_iter().map(|(_, v)| v).collect();
    if parts.is_empty() {
        return out;
    }
    let take = |hood: &[NetId]| {
        let in_hood = |n: NetId| hood.contains(&n);
        let part = BoardEdit {
            moves: Vec::new(),
            new_tracks: donor.edit.new_tracks.iter().filter(|t| in_hood(t.net)).cloned().collect(),
            new_arcs: donor.edit.new_arcs.iter().filter(|t| in_hood(t.net)).cloned().collect(),
            new_vias: donor.edit.new_vias.iter().filter(|t| in_hood(t.net)).cloned().collect(),
            zone_fills: Vec::new(),
            new_zones: Vec::new(),
        };
        let failed: Vec<NetId> = donor.failed.iter().copied().filter(|&n| in_hood(n)).collect();
        splice(&out, hood, &part, &failed)
    };
    // Every count but connectivity belongs to one net: each net's change is measured once.
    let used: Vec<usize> = parts.iter().flatten().copied().collect();
    let measured: Vec<[i64; 10]> = used
        .par_iter()
        .map(|&i| {
            let (edit, failed) = take(&[diff[i]]);
            let f = Figures::of(board, &edit, &measure(board, &edit, &failed));
            #[allow(clippy::cast_possible_wrap)]
            std::array::from_fn(|k| f.0[k] as i64 - base.0[k] as i64)
        })
        .collect();
    let mut delta = vec![[0i64; 10]; diff.len()];
    for (&i, d) in used.iter().zip(measured) {
        delta[i] = d;
    }
    let sum = |nets: &[usize]| -> [i64; 10] {
        let mut f = [0i64; 10];
        for &i in nets {
            for (a, b) in f.iter_mut().zip(&delta[i]) {
                *a += b;
            }
        }
        f
    };
    // Each part's options: the sets of its nets that may come from `donor` (closed under
    // `needs`), the whole part when it is too large to enumerate; dominated ones dropped.
    let options_of = |p: &[usize], whole: bool| -> Vec<(Vec<usize>, [i64; 10])> {
        let mut opts: Vec<(Vec<usize>, [i64; 10])> = vec![(Vec::new(), [0; 10])];
        if whole || p.len() > CROSS_MAX_PART_NETS {
            opts.push((p.to_vec(), sum(p)));
        } else {
            for mask in 1u32..(1 << p.len()) {
                let set: Vec<usize> =
                    (0..p.len()).filter(|&k| mask >> k & 1 == 1).map(|k| p[k]).collect();
                if set.iter().all(|&i| needs[i].iter().all(|j| set.contains(j))) {
                    let d = sum(&set);
                    opts.push((set, d));
                }
            }
        }
        let dominated = |a: &[i64; 10], b: &[i64; 10]| a.iter().zip(b).all(|(x, y)| x >= y);
        let mut keep: Vec<(Vec<usize>, [i64; 10])> = Vec::new();
        for (set, d) in opts {
            if !keep.iter().any(|(_, e)| dominated(&d, e)) {
                keep.retain(|(_, e)| !dominated(e, &d));
                keep.push((set, d));
            }
        }
        keep
    };
    let mut options: Vec<Vec<(Vec<usize>, [i64; 10])>> =
        parts.iter().map(|p| options_of(p, false)).collect();
    let combos = |o: &[Vec<(Vec<usize>, [i64; 10])>]| {
        o.iter().try_fold(1usize, |n, v| n.checked_mul(v.len()).filter(|&n| n <= CROSS_MAX_MIXES))
    };
    if combos(&options).is_none() {
        options = parts.iter().map(|p| options_of(p, true)).collect();
    }
    if combos(&options).is_none() {
        return out;
    }
    #[allow(clippy::cast_possible_wrap)]
    let cost = |f: &[i64; 10]| {
        let gap = crate::PLANE_GAP_WEIGHT as i64;
        f[0] * 1_000_000_000 + f[1] * 4000 + f[2..8].iter().sum::<i64>() * 2000 + f[8] + f[9] * gap
    };
    #[allow(clippy::cast_possible_wrap)]
    let r: [i64; 10] = std::array::from_fn(|k| rival.0[k] as i64);
    let mut pick = vec![0usize; options.len()];
    let mut best: Option<(i64, Vec<usize>)> = None;
    loop {
        #[allow(clippy::cast_possible_wrap)]
        let mut f: [i64; 10] = std::array::from_fn(|k| base.0[k] as i64);
        for (o, &k) in options.iter().zip(&pick) {
            for (a, b) in f.iter_mut().zip(&o[k].1) {
                *a += b;
            }
        }
        let wins = f.iter().zip(&r).all(|(a, b)| a <= b) && f != r;
        if wins && best.as_ref().is_none_or(|(c, _)| cost(&f) < *c) {
            best = Some((cost(&f), pick.clone()));
        }
        // Next mix (mixed-radix counter).
        let Some(k) = (0..pick.len()).find(|&k| pick[k] + 1 < options[k].len()) else { break };
        pick[k] += 1;
        pick[..k].iter_mut().for_each(|p| *p = 0);
    }
    let Some((_, pick)) = best else { return out };
    let hood: Vec<NetId> =
        options.iter().zip(&pick).flat_map(|(o, &k)| o[k].0.iter().map(|&i| diff[i])).collect();
    let (edit, failed) = take(&hood);
    let m = measure(board, &edit, &failed);
    let f = Figures::of(board, &edit, &m);
    if !f.within(rival) || f == *rival {
        return out;
    }
    let Some(g) = gate(board, &edit) else { return out };
    if g.missing > cur_gate.missing || g.acute > cur_gate.acute {
        return out;
    }
    let lost = |fl: &[NetId]| fl.iter().filter(|&&n| hood.contains(&n)).count();
    out.stats.nets_routed =
        (out.stats.nets_routed + lost(&out.failed)).saturating_sub(lost(&failed));
    out.edit = edit;
    out.failed = failed;
    out.stats.nets_failed = out.failed.len();
    out.stats.lns_accepted += 1;
    refresh_stats(board, &mut out, &m);
    out
}

/// The nets of `edit`'s new copper (with repeats).
fn copper_nets(edit: &BoardEdit) -> impl Iterator<Item = NetId> + '_ {
    edit.new_tracks
        .iter()
        .map(|t| t.net)
        .chain(edit.new_arcs.iter().map(|a| a.net))
        .chain(edit.new_vias.iter().map(|v| v.net))
}

/// Whether `a` and `b` hold the same new copper for `net` (as multisets).
fn same_copper(a: &BoardEdit, b: &BoardEdit, net: NetId) -> bool {
    fn same<T: PartialEq>(x: &[T], y: &[T], of: impl Fn(&T) -> bool) -> bool {
        let (xs, ys): (Vec<&T>, Vec<&T>) =
            (x.iter().filter(|t| of(t)).collect(), y.iter().filter(|t| of(t)).collect());
        xs.len() == ys.len()
            && xs.iter().all(|t| {
                xs.iter().filter(|u| u == &t).count() == ys.iter().filter(|u| *u == t).count()
            })
    }
    same(&a.new_tracks, &b.new_tracks, |t| t.net == net)
        && same(&a.new_arcs, &b.new_arcs, |t| t.net == net)
        && same(&a.new_vias, &b.new_vias, |t| t.net == net)
}

/// The acceptance rule toward `rival` for `out` (measured as `m`): [closer to the
/// rival](Figures::closer_to), or, once `out` is within the rival on every figure, a strict
/// improvement of its own figures (closer to all zeros).
fn toward(board: &Board, out: &RouteOutcome, m: &Metrics, rival: &Figures) -> Accept {
    let current = Figures::of(board, &out.edit, m);
    let rival = if current.within(rival) { Figures([0; 10]) } else { *rival };
    Accept::Toward { rival, current }
}

/// Where [`rounds`] takes another routing's copper.
#[derive(Clone, Copy)]
enum Grafts<'a> {
    /// Nowhere: re-routes only.
    None,
    /// For a neighbourhood whose re-routes are all refused.
    Fallback(&'a RouteOutcome),
    /// Instead of re-routing, each graft widened by the nets it collides with.
    Only(&'a RouteOutcome),
}

/// The neighbourhood rounds of [`improve`], [`improve_toward`] and [`graft_toward`]:
/// re-routes neighbourhood after neighbourhood under the acceptance rule `mode` gives for
/// the current result (asked at the start and after each accepted re-route; `None` stops),
/// taking another routing's copper as `grafts` says. Returns the result and its metrics (`None`: the
/// oracle gate refused `out` itself, nothing ran).
#[allow(clippy::cast_possible_truncation)]
fn rounds(
    board: &Board,
    cfg: &RouterConfig,
    out: RouteOutcome,
    salt: u64,
    kinds: &[Kind],
    grafts: Grafts<'_>,
    mode: impl Fn(&RouteOutcome, &Metrics) -> Option<Accept>,
) -> Result<(RouteOutcome, Option<Metrics>), RouteError> {
    let lc = cfg.lns;
    let pitch = if out.stats.pitch > 0 { out.stats.pitch } else { default_pitch(&board.rules) };
    let Some(first) = gate(board, &out.edit) else { return Ok((out, None)) };
    let metrics = measure(board, &out.edit, &out.failed);
    let mut accept = mode(&out, &metrics);
    let mut cur = Accepted { out, metrics, gate: first };
    let mut rng = Rng::new(splitmix64(cfg.seed ^ salt));
    let mut tried: BTreeSet<Vec<NetId>> = BTreeSet::new();
    let mut fails = 0u32;
    let (rounds, patience) = lc.budget(cur.gate.total);
    for round in 0..rounds {
        let Some(rule) = accept else { break };
        if fails >= patience || cfg.deadline.expired() {
            break;
        }
        crate::progress::tick(|| {
            format!("improving: {} connections open, attempt {}", cur.gate.missing, round + 1)
        });
        let kind = kinds[round as usize % kinds.len()];
        let mut seen = BTreeSet::new();
        let cands: Vec<Vec<NetId>> = candidates(kind, board, &cur.out, pitch, lc.max_neighbourhood)
            .into_iter()
            .filter(|h| {
                let mut key = h.clone();
                key.sort_unstable();
                !tried.contains(&key) && seen.insert(key)
            })
            .collect();
        if cands.is_empty() {
            fails += 1;
            continue;
        }
        let pick = rng.below(cands.len().min(3) as u64) as usize;
        let hood = &cands[pick];
        let mut key = hood.clone();
        key.sort_unstable();
        tried.insert(key);
        cur.out.stats.lns_rounds_run += 1;
        let replanned = if let Grafts::Only(_) = grafts {
            None
        } else {
            let tries = orders(board, &cur.out, &coupled_free(board, &cur.out, hood));
            replan_with(board, cfg, &cur, hood, &tries, rule, None)?
        };
        let acc = replanned.or_else(|| match grafts {
            Grafts::None => None,
            Grafts::Fallback(d) => {
                graft(board, &cur.out, &cur.metrics, &cur.gate, hood, d, rule, false)
            }
            Grafts::Only(d) => graft(board, &cur.out, &cur.metrics, &cur.gate, hood, d, rule, true),
        });
        if let Some(mut acc) = acc {
            acc.out.stats.lns_rounds_run = cur.out.stats.lns_rounds_run;
            acc.out.stats.lns_accepted = cur.out.stats.lns_accepted + 1;
            cur = acc;
            accept = mode(&cur.out, &cur.metrics);
            tried.clear();
            fails = 0;
        } else {
            fails += 1;
        }
    }
    Ok((cur.out, Some(cur.metrics)))
}

/// Sets the statistics of `out` that depend on its copper (a routing of `board`).
pub fn recount(board: &Board, out: &mut RouteOutcome) {
    let m = measure(board, &out.edit, &out.failed);
    refresh_stats(board, out, &m);
}

/// Re-derives the statistics that depend on the copper from `out.edit` (a routing of
/// `board`), the topology counts included.
#[allow(clippy::cast_precision_loss)]
pub(crate) fn refresh_stats(board: &Board, out: &mut RouteOutcome, m: &Metrics) {
    let mut after = board.clone();
    after.apply(&out.edit);
    let audit = crate::topology::audit(&after);
    let s = &mut out.stats;
    s.self_loops = audit.self_loops;
    s.self_overlaps = audit.self_overlaps;
    s.s_jogs = audit.s_jogs;
    s.tracks = out.edit.new_tracks.len();
    s.vias = out.edit.new_vias.len();
    s.right_angle_bends = m.right_angles;
    s.near_pad_bends = m.near_pad_bends;
    s.slivers = m.slivers;
    s.via_jogs = m.via_jogs;
    s.plane_gap_um = m.gap_um;
    s.wirelength_nm = out.edit.new_tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>() + 0.0;
    s.detour_excess_mm = m.excess_um as f64 / 1000.0;
}

#[cfg(test)]
mod tests {
    use super::Figures;

    /// The same local re-route is made once per search, in whatever order the copper is listed.
    #[test]
    fn a_local_re_route_is_made_once() {
        use super::{Accept, Accepted, Aside, Crossing, gate, measure, replan_local};
        use crate::{RouterConfig, route};
        use ferroute_board::builder::{BoardBuilder, mm, pt10};
        let mut b = BoardBuilder::new(mm(30), mm(40), 2);
        let (na, nb) = (b.net("A"), b.net("B"));
        b.smd2("R1", pt10(100, 100), 0.0, na, nb);
        b.smd2("R2", pt10(150, 300), 90.0, nb, na);
        let board = b.build();
        let cfg = RouterConfig::default();
        let out = route(&board, &cfg).unwrap();
        let metrics = measure(&board, &out.edit, &out.failed);
        let mut now = Accepted { metrics, gate: gate(&board, &out.edit).unwrap(), out };
        assert_eq!(now.gate.missing, 0);
        let mut aside = Aside::default();
        let crossing = Crossing::Window(board.outline.outer.bbox().unwrap());
        for made in [1, 1, 2] {
            let hood = if made == 1 { vec![na, nb] } else { vec![na] };
            let (mode, side) = (Accept::Sideways { up: 0 }, Some(&mut aside));
            let tries = std::slice::from_ref(&hood);
            let gain = replan_local(&board, &cfg, &now, &hood, tries, &crossing, mode, side);
            assert!(gain.unwrap().is_none());
            assert_eq!(aside.results.len(), made);
            now.out.edit.new_tracks.reverse();
        }
    }

    /// Two two-pad nets 20 mm apart, each routed straight in one routing and with a
    /// U-detour in the other: the crossover takes each net's straight copper, which beats
    /// both routings.
    #[test]
    fn crossover_takes_each_independent_part_from_the_better_routing() {
        use crate::RouteOutcome;
        use ferroute_board::builder::{BoardBuilder, mm, pt10};
        use ferroute_board::{BoardEdit, LayerId, NetId, Origin, Track};
        use ferroute_geom::Point;
        let mut b = BoardBuilder::new(mm(30), mm(40), 2);
        let (na, nb) = (b.net("A"), b.net("B"));
        b.smd2("R1", pt10(100, 100), 0.0, na, na);
        b.smd2("R2", pt10(100, 300), 0.0, nb, nb);
        let board = b.build();
        let t = |a: Point, z: Point, net: NetId| Track {
            start: a,
            end: z,
            width: 250_000,
            layer: LayerId(0),
            net,
            locked: false,
            origin: Origin::Routed,
        };
        let straight = |y: i64, net| vec![t(pt10(92, y), pt10(108, y), net)];
        let detour = |y: i64, net| {
            vec![
                t(pt10(92, y), pt10(92, y + 20), net),
                t(pt10(92, y + 20), pt10(108, y + 20), net),
                t(pt10(108, y + 20), pt10(108, y), net),
            ]
        };
        let outcome = |tracks: Vec<Track>| RouteOutcome {
            edit: BoardEdit { new_tracks: tracks, ..BoardEdit::default() },
            ..RouteOutcome::default()
        };
        let out = outcome([straight(100, na), detour(300, nb)].concat());
        let donor = outcome([detour(100, na), straight(300, nb)].concat());
        let figures = |o: &RouteOutcome| {
            Figures::of(&board, &o.edit, &super::measure(&board, &o.edit, &o.failed))
        };
        let rival = figures(&donor);
        let mixed = super::cross_toward(&board, out.clone(), &rival, &donor);
        let f = figures(&mixed);
        assert!(f.within(&rival) && f != rival, "{f:?} vs {rival:?}");
        assert_eq!(mixed.stats.lns_accepted, 1);
        let mut want = [straight(100, na), straight(300, nb)].concat();
        let mut got = mixed.edit.new_tracks;
        let key = |t: &Track| (t.net, t.start.x, t.start.y, t.end.x, t.end.y);
        want.sort_by_key(key);
        got.sort_by_key(key);
        assert_eq!(got, want);
        // No mix can reach all-zero figures: `out` comes back as it was.
        let none = super::cross_toward(&board, out.clone(), &Figures([0; 10]), &donor);
        assert_eq!(none.edit, out.edit);
        assert_eq!(none.stats.lns_accepted, 0);
    }

    /// Figures in the guard's order: failed, vias, slivers, right angles, via jogs,
    /// near-pad bends, s-jogs, self-overlaps, wirelength and plane gaps (µm).
    fn f(vias: u64, s_jogs: u64, wire_um: u64) -> Figures {
        Figures([0, vias, 0, 0, 0, 0, s_jogs, 0, wire_um, 0])
    }

    #[test]
    fn topological_windows_take_small_nets_only_and_none_for_a_large_failed_net() {
        use super::{TOPO_WINDOW_MAX_PADS, topo_window_nets};
        use ferroute_board::NetId;
        let mut pads = vec![2; 4];
        pads[3] = TOPO_WINDOW_MAX_PADS + 1;
        let hood = vec![NetId(0), NetId(1), NetId(3)];
        assert_eq!(topo_window_nets(&pads, hood.clone(), NetId(0)), vec![NetId(0), NetId(1)]);
        assert!(topo_window_nets(&pads, hood, NetId(3)).is_empty());
    }

    #[test]
    fn candidates_that_lose_on_connectivity_or_failed_nets_are_refused_before_their_polish() {
        use super::{Accept, can_accept, gate, measure};
        use ferroute_board::BoardEdit;
        use ferroute_board::builder::{BoardBuilder, mm, pt10};
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let (x, y) = (b.net("A"), b.net("B"));
        b.smd2("R1", pt10(100, 50), 0.0, x, y);
        b.smd2("R2", pt10(200, 150), 90.0, y, x);
        let board = b.build();
        let cur = crate::route(&board, &crate::RouterConfig::default()).expect("route");
        let cur_gate = gate(&board, &cur.edit).expect("clean");
        let cur_m = measure(&board, &cur.edit, &cur.failed);
        let ok = |mode, edit: &BoardEdit, failed: &[_]| {
            can_accept(&board, mode, edit, failed, &cur_m, &cur_gate)
        };
        // No copper: connections lost.
        assert!(!ok(Accept::Completion, &BoardEdit::default(), &[x, y]));
        // The same copper may still win on its polished quality.
        assert!(ok(Accept::Completion, &cur.edit, &cur.failed));
        assert!(ok(Accept::Pareto, &cur.edit, &cur.failed));
        // One more failed net is never a Pareto improvement.
        assert!(!ok(Accept::Pareto, &cur.edit, &[x]));
        assert!(!ok(Accept::Completion, &cur.edit, &[x]));
    }

    #[test]
    fn spare_counts_pay_for_missing_ones_up_to_the_rival() {
        let (rival, current) = (f(7, 1, 340_000), f(5, 0, 346_000));
        // Two more vias (still within the rival's seven) for 4 mm less wire.
        assert!(f(7, 0, 342_000).closer_to(&rival, &current));
        // An eighth via goes past both the rival and the current result.
        assert!(!f(8, 0, 340_000).closer_to(&rival, &current));
        // An s-jog the rival has too is spare as well.
        assert!(f(5, 1, 345_000).closer_to(&rival, &current));
    }

    #[test]
    fn the_excess_must_shrink_and_never_grow() {
        let (rival, current) = (f(7, 1, 340_000), f(9, 0, 346_000));
        // Equal excess everywhere: no progress.
        assert!(!f(9, 1, 346_000).closer_to(&rival, &current));
        // Shorter, but one more excess via.
        assert!(!f(10, 0, 341_000).closer_to(&rival, &current));
        // Fewer excess vias at equal wire.
        assert!(f(8, 0, 346_000).closer_to(&rival, &current));
    }

    #[test]
    fn a_result_within_the_rival_has_nothing_left_to_gain() {
        let rival = f(7, 1, 340_000);
        assert!(f(7, 1, 340_000).within(&rival));
        assert!(f(3, 0, 339_000).within(&rival));
        assert!(!f(3, 0, 340_001).within(&rival));
        let current = f(3, 0, 339_000);
        assert!(!f(2, 0, 338_000).closer_to(&rival, &current));
    }

    #[test]
    fn figures_of_stats_round_the_wirelength_to_micrometres() {
        let s = crate::RouteStats {
            nets_failed: 1,
            vias: 2,
            slivers: 3,
            right_angle_bends: 4,
            via_jogs: 5,
            near_pad_bends: 6,
            s_jogs: 7,
            self_overlaps: 8,
            wirelength_nm: 1_234_567.0,
            plane_gap_um: 9,
            ..crate::RouteStats::default()
        };
        assert_eq!(Figures::of_stats(&s), Figures([1, 2, 3, 4, 5, 6, 7, 8, 1235, 9]));
    }

    /// A pair found by its names is protected like one from the rules once it is coupled.
    #[test]
    fn coupled_pairs_are_left_out_of_re_routes() {
        use super::coupled_free;
        use ferroute_board::builder::{BoardBuilder, mm};
        use ferroute_geom::Point;
        let mut b = BoardBuilder::new(mm(10), mm(10), 2);
        let nets = ["D+", "D-", "X"].map(|n| b.net(n));
        for (part, x) in [("U1", 2), ("U2", 8)] {
            b.smd2(part, Point::new(mm(x), mm(3)), 0.0, nets[0], nets[1]);
        }
        let mut board = b.build();
        ferroute_board::autopair::resolve_auto_pairs(&mut board);
        assert_eq!(board.auto_pairs.len(), 1);
        let edit = ferroute_board::BoardEdit::default();
        let mut out = crate::RouteOutcome {
            edit,
            failed: Vec::new(),
            stats: crate::RouteStats::default(),
            timings: crate::Timings::default(),
        };
        assert_eq!(coupled_free(&board, &out, &nets), nets);
        out.stats.coupled_pairs = vec!["D+/D-".into()];
        assert_eq!(coupled_free(&board, &out, &nets), nets[2..]);
    }
}
