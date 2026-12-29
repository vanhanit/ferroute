// SPDX-License-Identifier: AGPL-3.0-only
//! Region-window rip-up & re-route for connections the router left open.
//!
//! The coordinated re-route in [`crate::lns`] picks neighbourhoods around whole nets. A
//! failed *connection* is a local problem: the nets that block it are the ones whose copper
//! crosses the box spanned by its two terminals. [`improve_windows`] takes every missing
//! connection (most critical net first), defines a window around its terminals (growing
//! 2 → 6 → 12 lattice pitches on retry), rips the routed nets whose copper crosses the
//! window and re-routes them together with the failed net under the usual PathFinder
//! negotiation, everything else being fixed copper. The failed net is routed first (its
//! partial corridor is then free), in two other orders as fallbacks. With
//! [`crate::TopoConfig::windows`] a window no order completes gets one more re-route by the
//! topological core ([`crate::lns::replan_topo`]): its gridless channels pass where no
//! lattice row fits. Power and ground nets (more than 16 pads) stay fixed in it, and their
//! own open connections get none.
//!
//! With [`crate::LnsConfig::window_local`] only the traces that cross the window are ripped,
//! and before its windows a connection is probed without the traces of other nets: those its
//! path then runs into move, wherever they are ([`crate::blockers`]).
//!
//! * Acceptance: strictly more connections complete, none lost by a critical net
//!   (tier ≤ 1), no new acute angle, oracle gate clean; on equal completion the Pareto rule
//!   of [`crate::lns`]. A result is never worse than the input.
//! * Criticality: windows of critical failures come first; non-critical failures never rip
//!   critical nets; in a window critical nets route before the others, and the per-tier
//!   congestion scale of [`crate::crit`] makes low tiers yield.
//! * Sideways moves (as in local search for satisfiability): a re-route that left as many
//!   connections open, but other ones, is no gain, yet the new ones may be easier. When no
//!   window gains, the search goes on from the latest such result, never twice with the
//!   same connections open, up to `window_sideways` times in a row without a gain. The
//!   result is the input, or one with more connections complete.
//! * Detours ([`crate::LnsConfig::window_detours`]): the same search once more, wider. A net
//!   that fits only where another one is may leave both open for a while, until the second
//!   finds another way.
//! * With [`crate::LnsConfig::window_batch`] the local windows of that many connections are
//!   searched side by side from the same copper. The first gain in queue order stands, the
//!   others are merged into it where they touch other copper and the oracle agrees. The
//!   queue goes on after a gain instead of starting over.
//! * Budget: `window_rounds` windows at most, stop after `window_patience` consecutive
//!   connections without a gain, both counted anew after a sideways move (optional wall-clock cap `window_time_ms`, off by default
//!   because it makes the result machine dependent).
//! * Deterministic: fixed candidate order, first accepted order in sequence wins.

use crate::blockers::{Pitch, Way, probe};
use crate::lns::{
    Accept, Accepted, Aside, Crossing, Gate, LnsConfig, centre, copper_boxes, coupled_free,
    fixed_board, gate, measure, merged, refresh_stats, replan_local, replan_topo, replan_with,
};
use crate::plan::default_pitch;
use crate::{RouteError, RouteOutcome, RouterConfig};
use ferroute_board::policy::criticality;
use ferroute_board::{Board, NetId, PadId};
use ferroute_drc::connectivity::Unconnected;
use ferroute_geom::{Coord, Rect};
use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet};
use std::time::Instant;

/// Ways past the traces of other nets that are tried per open connection, and with
/// [`LnsConfig::window_detours`].
const WAYS: usize = 3;
const DETOUR_WAYS: usize = 8;
/// How often a search with detours starts from the same open connections.
const DETOUR_VISITS: u32 = 3;

/// Window growth in lattice pitches on successive retries.
pub const GROWTH: [Coord; 3] = [2, 6, 12];

fn tier_of(board: &Board, net: NetId) -> u8 {
    criticality(board, net).tier
}

fn hpwl(board: &Board, pads: &[Vec<ferroute_board::PadId>], n: NetId) -> Coord {
    let pts: Vec<_> = pads[n.idx()].iter().map(|&p| board.pad_position(p)).collect();
    Rect::from_points(&pts).map_or(0, |r| r.width() + r.height())
}

/// The window of connection `c`: its terminal box grown by `k` pitches.
#[must_use]
pub fn window_of(c: &Unconnected, k: Coord, pitch: Coord) -> Rect {
    Rect::new(c.a, c.a).include(c.b).inflate(k * pitch)
}

/// The failed net first, then the nets whose routed copper crosses `window`: critical
/// nets only for a critical failure; closest to the window centre first; at most `max`.
fn hood_of(
    board: &Board,
    out: &RouteOutcome,
    c: &Unconnected,
    window: Rect,
    max: usize,
) -> Vec<NetId> {
    let critical = tier_of(board, c.net) <= 1;
    let boxes = copper_boxes(&out.edit);
    let mut near: Vec<(f64, NetId)> = Vec::new();
    for &(net, r) in &boxes {
        if net == c.net || !r.intersects(window) {
            continue;
        }
        if !critical && tier_of(board, net) <= 1 {
            continue;
        }
        let d = centre(window).dist(centre(r));
        match near.iter_mut().find(|e| e.1 == net) {
            Some(e) => e.0 = e.0.min(d),
            None => near.push((d, net)),
        }
    }
    near.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    std::iter::once(c.net).chain(near.into_iter().map(|e| e.1)).take(max.max(2)).collect()
}

/// Priority orders for a window: failed net first (critical neighbours, then HPWL), the
/// same with the neighbours reversed, and the failed net behind the critical neighbours.
pub(crate) fn orders(board: &Board, failed: NetId, hood: &[NetId]) -> Vec<Vec<NetId>> {
    let pads = board.pads_by_net();
    let mut rest: Vec<NetId> = hood.iter().copied().filter(|&n| n != failed).collect();
    rest.sort_by_key(|&n| (tier_of(board, n), hpwl(board, &pads, n), n));
    let mut rev = rest.clone();
    rev.reverse();
    let crit_rest = rest.iter().take_while(|&&n| tier_of(board, n) <= 1).count();
    let mut behind = rest.clone();
    behind.insert(crit_rest, failed);
    let first = |tail: &[NetId]| std::iter::once(failed).chain(tail.iter().copied()).collect();
    let mut out: Vec<Vec<NetId>> = vec![first(&rest), first(&rev), behind];
    out.dedup();
    let mut seen = BTreeSet::new();
    out.retain(|o| seen.insert(o.clone()));
    out
}

/// Missing connections, most critical net first, then by net and position (deterministic).
fn queue(board: &Board, g: &Gate) -> Vec<Unconnected> {
    let mut v = g.unconnected.clone();
    v.sort_by_key(|u| (tier_of(board, u.net), u.net, u.a.x, u.a.y, u.b.x, u.b.y));
    v
}

/// The exposed pad ([`Board::is_exposed_pad`]) of `conn`'s net at one of its ends, if
/// [`RouterConfig::via_in_exposed_pads`]: its window re-route may put a via into it.
fn exposed_end(board: &Board, cfg: &RouterConfig, conn: &Unconnected) -> Option<PadId> {
    if !cfg.via_in_exposed_pads {
        return None;
    }
    board.pad_ids().find(|&id| {
        board.pad(id).net == conn.net
            && board.is_exposed_pad(id)
            && [conn.a, conn.b].iter().any(|&p| board.pad_hull(id).contains_disk(p, 0))
    })
}

/// An open connection: its net and ends.
type Hole = (NetId, [Coord; 4]);

fn hole(u: &Unconnected) -> Hole {
    (u.net, [u.a.x, u.a.y, u.b.x, u.b.y])
}

/// Which connections a result leaves open.
fn holes(g: &Gate) -> Vec<Hole> {
    let mut v: Vec<_> = g.unconnected.iter().map(hole).collect();
    v.sort_unstable();
    v
}

/// Improves `out` (a routing of `board`) by window re-routes of its missing connections;
/// see the module docs. Never returns anything worse than `out`.
///
/// # Errors
/// [`RouteError`] from the underlying router.
pub fn improve_windows(
    board: &Board,
    cfg: &RouterConfig,
    out: RouteOutcome,
) -> Result<RouteOutcome, RouteError> {
    if cfg.lns.window_local || out.failed.is_empty() {
        return search(board, cfg, out);
    }
    // Moving only the traces in the way is cheap and mostly enough; whole nets are for what
    // that leaves open. A small board has the time for whole nets first: they leave tidier
    // copper there.
    let lns = LnsConfig { window_local: true, ..cfg.lns };
    let local = RouterConfig { lns, ..cfg.clone() };
    let small = gate(board, &out.edit).is_some_and(|g| g.total <= cfg.lns.small_board);
    let (first, then) = if small { (cfg, &local) } else { (&local, cfg) };
    search(board, then, search(board, first, out)?)
}

impl LnsConfig {
    /// What a window may leave open for the search to go on from it.
    fn sideways(&self) -> Accept {
        Accept::Sideways { up: usize::from(self.window_detours > 0) }
    }
}

/// One pass of windows, all local or all of whole nets.
fn search(
    board: &Board,
    cfg: &RouterConfig,
    out: RouteOutcome,
) -> Result<RouteOutcome, RouteError> {
    let lc = cfg.lns;
    if lc.window_rounds == 0 || out.failed.is_empty() {
        return Ok(out);
    }
    let Some(first) = gate(board, &out.edit) else { return Ok(out) };
    let metrics = measure(board, &out.edit, &out.failed);
    let accepted = out.stats.lns_accepted;
    let mut search = Search {
        board,
        cfg,
        start: Instant::now(),
        aside: Aside::default(),
        weight: BTreeMap::new(),
        moved: BTreeSet::new(),
        ways: BTreeMap::new(),
        last_resorts: false,
    };
    let mut best = search.run(Accepted { out, metrics, gate: first })?;
    let mut seen = BTreeSet::from([holes(&best.gate)]);
    let detours = lc.window_detours > 0;
    let budget = if detours { lc.window_detours } else { lc.window_sideways };
    let mut moves = budget;
    let mut visits: BTreeMap<Vec<Hole>, u32> = BTreeMap::new();
    let mut run = best.out.stats.lns_rounds_run;
    while moves > 0 && best.gate.missing > 0 && !search.over_time() {
        // The latest of those with the fewest connections open.
        let latest =
            search.aside.results.iter().enumerate().rev().min_by_key(|(_, a)| a.gate.missing);
        let Some(at) = latest.map(|(i, _)| i) else { break };
        let mut next = search.aside.results.remove(at);
        if next.gate.missing > best.gate.missing + lc.sideways().up() {
            continue;
        }
        let open = holes(&next.gate);
        let new = seen.insert(open.clone());
        let visit = visits.entry(open).or_default();
        *visit += 1;
        if !new && (!detours || *visit > DETOUR_VISITS) {
            continue;
        }
        if detours {
            // Other copper by now: what gained nothing before may do so here.
            search.moved.clear();
        }
        moves -= 1;
        next.out.stats.lns_rounds_run = run;
        let cand = search.run(next)?;
        run = cand.out.stats.lns_rounds_run;
        seen.insert(holes(&cand.gate));
        if cand.gate.missing < best.gate.missing {
            tracing::info!(
                missing_before = best.gate.missing,
                missing_after = cand.gate.missing,
                "sideways windows gained"
            );
            best = cand;
            moves = budget;
        }
    }
    best.out.stats.lns_rounds_run = run;
    if best.out.stats.lns_accepted > accepted {
        refresh_stats(board, &mut best.out, &best.metrics);
    }
    Ok(best.out)
}

/// What the windows of one connection of a batch came to.
struct Tried<'a> {
    search: Search<'a>,
    keys: BTreeSet<Vec<NetId>>,
    attempts: u32,
    gain: Option<Accepted>,
}

/// The window search of one board.
#[derive(Clone)]
struct Search<'a> {
    board: &'a Board,
    cfg: &'a RouterConfig,
    start: Instant,
    /// Refused re-routes that left as many connections open, latest last.
    aside: Aside,
    /// How often moving a net's traces out of the way gained nothing.
    weight: BTreeMap<NetId, u32>,
    /// Connections and the nets moved out of their way so far.
    moved: BTreeSet<(Hole, Vec<NetId>)>,
    /// The lattice on which a connection has a way at all, by its first probes.
    ways: BTreeMap<Hole, Option<Pitch>>,
    /// Whether connections that fit only as a last resort have their turn.
    last_resorts: bool,
}

impl Search<'_> {
    fn over_time(&self) -> bool {
        let cap = self.cfg.lns.window_time_ms;
        self.cfg.deadline.wraps_up() || (cap > 0 && self.start.elapsed().as_millis() as u64 >= cap)
    }

    /// Windows from `cur` on until none gains any more. Connections that fit only as a last
    /// resort wait until the others are done, whose room they would take.
    fn run(&mut self, cur: Accepted) -> Result<Accepted, RouteError> {
        let mut tried = BTreeSet::new();
        self.last_resorts = false;
        let cur = self.run_stage(cur, &mut tried)?;
        let waits =
            |u| self.ways.get(&hole(u)).is_some_and(|w| w.is_some_and(Pitch::is_last_resort));
        if !cur.gate.unconnected.iter().any(waits) {
            return Ok(cur);
        }
        self.last_resorts = true;
        self.run_stage(cur, &mut tried)
    }

    fn run_stage(
        &mut self,
        mut cur: Accepted,
        tried: &mut BTreeSet<Vec<NetId>>,
    ) -> Result<Accepted, RouteError> {
        let lc = self.cfg.lns;
        if lc.window_local && lc.window_batch > 1 {
            return self.run_batches(cur, tried);
        }
        let (mut attempts, mut stuck) = (0u32, 0u32);
        'search: loop {
            for conn in queue(self.board, &cur.gate) {
                if stuck >= lc.window_patience || attempts >= lc.window_rounds || self.over_time() {
                    return Ok(cur);
                }
                let open = cur.gate.missing;
                crate::progress::tick(|| {
                    format!("moving copper for what is left: {open} connections open")
                });
                if self.reroute(&mut cur, &conn, tried, &mut attempts)? {
                    if cur.gate.missing == open {
                        // Tidier copper only: no reason to try the same windows again.
                        stuck += 1;
                        continue 'search;
                    }
                    tried.clear();
                    stuck = 0;
                    continue 'search;
                }
                stuck += 1;
            }
            return Ok(cur);
        }
    }

    /// [`Self::run`] with [`LnsConfig::window_batch`] connections at a time.
    fn run_batches(
        &mut self,
        mut cur: Accepted,
        keys: &mut BTreeSet<Vec<NetId>>,
    ) -> Result<Accepted, RouteError> {
        let lc = self.cfg.lns;
        let mut done: BTreeSet<Hole> = BTreeSet::new();
        let (mut attempts, mut stuck, mut gained) = (0u32, 0u32, false);
        loop {
            let open = cur.gate.missing;
            let mut batch = queue(self.board, &cur.gate);
            batch.retain(|c| !done.contains(&hole(c)));
            batch.truncate(lc.window_batch as usize);
            if batch.is_empty() && std::mem::take(&mut gained) {
                // Once round with a gain: the others may fit now.
                done.clear();
                continue;
            }
            if batch.is_empty()
                || stuck >= lc.window_patience
                || attempts >= lc.window_rounds
                || self.over_time()
            {
                return Ok(cur);
            }
            crate::progress::tick(|| {
                format!("moving copper for what is left: {open} connections open")
            });
            done.extend(batch.iter().map(hole));
            let results: Vec<Result<Tried<'_>, RouteError>> = batch
                .par_iter()
                .map(|conn| {
                    let mut t = Tried {
                        search: Self { aside: self.aside.beside(), ..self.clone() },
                        keys: keys.clone(),
                        attempts,
                        gain: None,
                    };
                    let mut next = cur.clone();
                    if t.search.reroute(&mut next, conn, &mut t.keys, &mut t.attempts)? {
                        t.gain = Some(next);
                    }
                    Ok(t)
                })
                .collect();
            let (base, rounds) = (cur.out.edit.clone(), cur.out.stats.lns_rounds_run);
            let (known, at) = (self.weight.clone(), attempts);
            let mut changed = false;
            for t in results {
                let t = t?;
                // Side by side a batch takes as long as its longest member.
                attempts = attempts.max(t.attempts);
                keys.extend(t.keys);
                self.moved.extend(t.search.moved);
                self.ways.extend(t.search.ways);
                self.aside.extend(t.search.aside);
                for (n, w) in t.search.weight {
                    *self.weight.entry(n).or_default() += w - known.get(&n).unwrap_or(&0);
                }
                match t.gain {
                    Some(gain) if !changed => (cur, changed) = (gain, true),
                    Some(gain) => {
                        if let Some(both) =
                            merged(self.board, &base, &cur, &gain.out.edit, lc.sideways())
                        {
                            cur = both;
                        }
                    }
                    None => {}
                }
            }
            cur.out.stats.lns_rounds_run = rounds + attempts - at;
            if cur.gate.missing < open {
                keys.clear();
                (stuck, gained) = (0, true);
            } else {
                stuck += u32::try_from(batch.len()).unwrap_or(u32::MAX);
            }
        }
    }

    /// The windows of one missing connection, smallest first, until one gains: `cur` is then
    /// the new result.
    fn reroute(
        &mut self,
        cur: &mut Accepted,
        conn: &Unconnected,
        tried: &mut BTreeSet<Vec<NetId>>,
        attempts: &mut u32,
    ) -> Result<bool, RouteError> {
        let (board, cfg, lc) = (self.board, self.cfg, self.cfg.lns);
        let pitch = match cur.out.stats.pitch {
            p if p > 0 => p,
            _ => default_pitch(&board.rules),
        };
        // A window of the failed net alone re-routes nothing new, unless its exposed pad
        // may now take a via.
        let exposed = exposed_end(board, cfg, conn);
        let wcfg = &RouterConfig { exposed_via_pad: exposed, ..cfg.clone() };
        let Some(way) = self.way(cur, conn, wcfg)? else { return Ok(false) };
        if way.is_last_resort() && !self.last_resorts {
            return Ok(false);
        }
        let wcfg = &way.of(wcfg);
        if lc.window_local && self.unblock(cur, conn, attempts, wcfg)? {
            return Ok(true);
        }
        for &k in &GROWTH {
            let window = window_of(conn, k, pitch);
            let hood = hood_of(board, &cur.out, conn, window, lc.window_max_nets);
            if hood.len() < 2 - usize::from(exposed.is_some()) {
                continue;
            }
            let mut key = hood.clone();
            key.sort_unstable();
            if !tried.insert(key) {
                continue;
            }
            if *attempts >= lc.window_rounds || self.over_time() {
                break;
            }
            *attempts += 1;
            cur.out.stats.lns_rounds_run += 1;
            let t_try = Instant::now();
            let tries = orders(board, conn.net, &coupled_free(board, &cur.out, &hood));
            let mut aside = (lc.window_sideways + lc.window_detours > 0).then_some(&mut self.aside);
            let mut acc = if lc.window_local {
                replan_local(
                    board,
                    wcfg,
                    cur,
                    &hood,
                    &tries,
                    &Crossing::Window(window),
                    lc.sideways(),
                    aside.as_deref_mut(),
                )?
            } else {
                {
                    let side = aside.as_deref_mut().map(|a| &mut a.results);
                    replan_with(board, wcfg, cur, &hood, &tries, Accept::Completion, side)?
                }
            };
            if acc.is_none() && cfg.topo.windows && !lc.window_local && crate::one_width_each(board)
            {
                acc =
                    replan_topo(board, wcfg, cur, &hood, conn.net, aside.map(|a| &mut a.results))?;
            }
            tracing::info!(
                net = conn.net.0,
                k,
                nets = hood.len(),
                missing_before = cur.gate.missing,
                missing_after = acc.as_ref().map(|a| a.gate.missing),
                ms = t_try.elapsed().as_millis() as u64,
                "window {}",
                if acc.is_some() { "accepted" } else { "rejected" }
            );
            if let Some(mut acc) = acc {
                acc.out.stats.lns_accepted = cur.out.stats.lns_accepted + 1;
                acc.out.stats.lns_rounds_run = cur.out.stats.lns_rounds_run;
                *cur = acc;
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// The nets whose traces may move for `conn`.
    fn loose(&self, cur: &Accepted, conn: &Unconnected) -> Vec<NetId> {
        let board = self.board;
        let nets: BTreeSet<NetId> = copper_boxes(&cur.out.edit).iter().map(|b| b.0).collect();
        let critical = tier_of(board, conn.net) <= 1;
        let nets: Vec<NetId> = nets
            .into_iter()
            .filter(|&n| n != conn.net && (critical || tier_of(board, n) > 1))
            .collect();
        coupled_free(board, &cur.out, &nets)
    }

    /// The coarsest lattice on which `conn` can be routed with every trace gone that may move.
    /// If there is none, no window can help it. Only a local window can afford the finer one.
    fn way(
        &mut self,
        cur: &Accepted,
        conn: &Unconnected,
        cfg: &RouterConfig,
    ) -> Result<Option<Pitch>, RouteError> {
        if let Some(&known) = self.ways.get(&hole(conn)) {
            return Ok(known);
        }
        let bare = fixed_board(self.board, &cur.out.edit, &self.loose(cur, conn));
        let mut known = None;
        for pitch in Pitch::ALL {
            if pitch != Pitch::Whole && !cfg.lns.window_local {
                break;
            }
            let way = probe(&bare, conn, &pitch.of(cfg))?;
            if !way.new_tracks.is_empty() || !way.new_vias.is_empty() {
                known = Some(pitch);
                break;
            }
        }
        if known.is_none() {
            tracing::info!(net = conn.net.0, "no way even without the traces that may move");
        }
        self.ways.insert(hole(conn), known);
        Ok(known)
    }

    /// Re-routes the traces that are in the way of `conn`, and only those: the connection is
    /// probed without the traces of other nets, and what it then runs into moves. Where that
    /// gains nothing, the net that most often refused to move is held in place, and the
    /// probe looks for another way (weights, as in local search for satisfiability).
    fn unblock(
        &mut self,
        cur: &mut Accepted,
        conn: &Unconnected,
        attempts: &mut u32,
        cfg: &RouterConfig,
    ) -> Result<bool, RouteError> {
        let (board, lc) = (self.board, self.cfg.lns);
        let mut loose = self.loose(cur, conn);
        for _ in 0..if lc.window_detours > 0 { DETOUR_WAYS } else { WAYS } {
            if *attempts >= lc.window_rounds || self.over_time() {
                break;
            }
            let t_try = Instant::now();
            let way = probe(&fixed_board(board, &cur.out.edit, &loose), conn, cfg)?;
            let way = Way::of(conn.net, &way);
            let edit = &cur.out.edit;
            let hit = way.nets(board, &edit.new_tracks, &edit.new_arcs, &edit.new_vias);
            // With nothing in the way the net alone gets a window only on the finer lattice,
            // which it has not been routed on, or for a way beyond its own surroundings.
            let new = cfg.split_pitch > 1 || cfg.all_round || !hit.is_empty();
            let Some(bbox) = way.bbox().filter(|_| new) else { break };
            let hood: Vec<NetId> = std::iter::once(conn.net).chain(hit.iter().copied()).collect();
            if self.moved.insert((hole(conn), hood.clone())) {
                *attempts += 1;
                cur.out.stats.lns_rounds_run += 1;
                let tries = orders(board, conn.net, &hood);
                let side = (lc.window_sideways + lc.window_detours > 0).then_some(&mut self.aside);
                let crossing = Crossing::Way(way, bbox);
                let acc =
                    replan_local(board, cfg, cur, &hood, &tries, &crossing, lc.sideways(), side)?;
                tracing::info!(
                    net = conn.net.0,
                    nets = hood.len(),
                    missing_before = cur.gate.missing,
                    missing_after = acc.as_ref().map(|a| a.gate.missing),
                    ms = t_try.elapsed().as_millis() as u64,
                    "blockers {}",
                    if acc.is_some() { "moved" } else { "stay" }
                );
                if let Some(mut acc) = acc {
                    acc.out.stats.lns_accepted = cur.out.stats.lns_accepted + 1;
                    acc.out.stats.lns_rounds_run = cur.out.stats.lns_rounds_run;
                    *cur = acc;
                    return Ok(true);
                }
            }
            hit.iter().for_each(|&n| *self.weight.entry(n).or_default() += 1);
            let Some(&held) = hit.iter().max_by_key(|n| (self.weight[n], n.0)) else { break };
            loose.retain(|&n| n != held);
        }
        Ok(false)
    }
}
