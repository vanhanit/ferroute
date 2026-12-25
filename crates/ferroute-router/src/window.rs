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
//! * Budget: `window_rounds` windows at most, stop after `window_patience` consecutive
//!   connections without a gain, both counted anew after a sideways move (optional wall-clock cap `window_time_ms`, off by default
//!   because it makes the result machine dependent).
//! * Deterministic: fixed candidate order, first accepted order in sequence wins.

use crate::lns::{
    Accept, Accepted, Gate, centre, copper_boxes, coupled_free, gate, measure, refresh_stats,
    replan_local, replan_topo, replan_with,
};
use crate::plan::default_pitch;
use crate::{RouteError, RouteOutcome, RouterConfig};
use ferroute_board::policy::criticality;
use ferroute_board::{Board, NetId, PadId};
use ferroute_drc::connectivity::Unconnected;
use ferroute_geom::{Coord, Rect};
use std::collections::BTreeSet;
use std::time::Instant;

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
fn orders(board: &Board, failed: NetId, hood: &[NetId]) -> Vec<Vec<NetId>> {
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

/// Which connections a result leaves open.
fn holes(g: &Gate) -> Vec<(NetId, [Coord; 4])> {
    let ends = |u: &Unconnected| (u.net, [u.a.x, u.a.y, u.b.x, u.b.y]);
    let mut v: Vec<_> = g.unconnected.iter().map(ends).collect();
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
    let lc = cfg.lns;
    if lc.window_rounds == 0 || out.failed.is_empty() {
        return Ok(out);
    }
    let Some(first) = gate(board, &out.edit) else { return Ok(out) };
    let metrics = measure(board, &out.edit, &out.failed);
    let accepted = out.stats.lns_accepted;
    let mut search = Search { board, cfg, start: Instant::now(), aside: Vec::new() };
    let mut best = search.run(Accepted { out, metrics, gate: first })?;
    let mut seen = BTreeSet::from([holes(&best.gate)]);
    let mut moves = lc.window_sideways;
    let mut run = best.out.stats.lns_rounds_run;
    while moves > 0 && best.gate.missing > 0 && !search.over_time() {
        let Some(mut next) = search.aside.pop() else { break };
        if next.gate.missing > best.gate.missing || !seen.insert(holes(&next.gate)) {
            continue;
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
            moves = lc.window_sideways;
        }
    }
    best.out.stats.lns_rounds_run = run;
    if best.out.stats.lns_accepted > accepted {
        refresh_stats(board, &mut best.out, &best.metrics);
    }
    Ok(best.out)
}

/// The window search of one board.
struct Search<'a> {
    board: &'a Board,
    cfg: &'a RouterConfig,
    start: Instant,
    /// Refused re-routes that left as many connections open, latest last.
    aside: Vec<Accepted>,
}

impl Search<'_> {
    fn over_time(&self) -> bool {
        let cap = self.cfg.lns.window_time_ms;
        self.cfg.deadline.expired() || (cap > 0 && self.start.elapsed().as_millis() as u64 >= cap)
    }

    /// Windows from `cur` on until none gains any more.
    fn run(&mut self, mut cur: Accepted) -> Result<Accepted, RouteError> {
        let lc = self.cfg.lns;
        let mut tried: BTreeSet<Vec<NetId>> = BTreeSet::new();
        let (mut attempts, mut stuck) = (0u32, 0u32);
        'search: loop {
            for conn in queue(self.board, &cur.gate) {
                if stuck >= lc.window_patience || attempts >= lc.window_rounds || self.over_time() {
                    return Ok(cur);
                }
                if self.reroute(&mut cur, &conn, &mut tried, &mut attempts)? {
                    tried.clear();
                    stuck = 0;
                    continue 'search;
                }
                stuck += 1;
            }
            return Ok(cur);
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
            let mut aside = (lc.window_sideways > 0).then_some(&mut self.aside);
            let side = aside.as_deref_mut();
            let mut acc = if lc.window_local {
                replan_local(board, wcfg, cur, &hood, &tries, window, side)?
            } else {
                replan_with(board, wcfg, cur, &hood, &tries, Accept::Completion, side)?
            };
            if acc.is_none() && cfg.topo.windows && !lc.window_local {
                acc = replan_topo(board, wcfg, cur, &hood, conn.net, aside)?;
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
}
