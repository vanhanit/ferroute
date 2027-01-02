// SPDX-License-Identifier: AGPL-3.0-only
//! Swaps: a legal routing that leaves connections open gets better one move at a time.
//!
//! A negotiation that stalls has most nets in conflict with some other one, and the nets that
//! then give way take many connections with them. From there on this search keeps the routing
//! legal: one more connection of an open net is routed through the others at a price, the nets
//! it runs into lose the connections in its way and look for another way that is free. The
//! move stays if no more connections are open than before; moves that change nothing in number
//! lead on to other routings with as many open ones. Where nets fight, the lattice gets
//! dearer, move by move, so that the next try goes elsewhere (ejection chains, with the
//! growing prices of the breakout method for constraint problems).
//!
//! A batch of moves is tried side by side on copies of the same state; those that stay are
//! the first ones in order that do not touch each other's surroundings. The batch does not
//! depend on the number of threads, so neither does the result.

use super::{
    IBox, Kept, NegotiationConfig, NetJob, NetRoute, State, clear_paths, commit, conflicts,
    disjoint, ends_at, held, inflate, joined_islands, near_field, overused, reserve, route_one,
    union_box,
};
use crate::access::Stub;
use crate::grid::{Grid, NodeIdx};
use crate::legality::ClassLegality;
use crate::plan::Plan;
use rayon::prelude::*;
use rustc_hash::FxHashSet;
use std::cmp::Reverse;
use std::collections::{BTreeSet, VecDeque};

/// Moves tried side by side.
const BATCH: usize = 8;
/// Price of a node another net holds, as the negotiation's present factor.
const PRICE: f32 = 12.0;
/// What a fight adds to the price of a node for good.
const HISTORY: f32 = 2.0;
/// Nodes a look round a displaced net's goals takes in before a full search
/// ([`crate::search::boxed_in`]).
pub(super) const LOOK: usize = 3000;
/// Moves per open net without a gain before the search ends.
const PATIENCE: usize = 15;
/// A net without any way in its window looks in a wider one this often.
const WIDER: u8 = 4;
/// Weight of an open connection of a critical net: more than any number of others.
const CRITICAL: usize = 1000;

/// What is to be routed on what.
pub(super) struct Problem<'a> {
    pub grid: &'a Grid,
    pub legal: &'a [ClassLegality],
    pub plan: &'a Plan,
    pub jobs: &'a [NetJob],
    pub stubs: &'a [Stub],
    pub cfg: &'a NegotiationConfig,
}

/// How a net is searched for.
#[derive(Clone, Copy)]
struct Search {
    margin: u32,
    /// Infinite: only free nodes.
    price: f32,
    /// Connections to add at most.
    most: usize,
    /// Pad island a net without copper starts from.
    start: usize,
}

/// What a tried move found.
#[derive(Default)]
struct Move {
    /// New routes of the nets that change; empty where the move is refused.
    changes: Vec<(usize, NetRoute)>,
    /// Open connections (weighted) more than before.
    more: isize,
    /// Nodes the nets fought about.
    fought: Vec<NodeIdx>,
    /// Displaced nets without another way.
    stuck: Vec<usize>,
    /// The net has no way at all in its window.
    no_way: bool,
    /// Planar box of everything old and new.
    area: Option<IBox>,
}

/// Where the search stands besides the routes.
struct Standing {
    /// Open connections (weighted) per net.
    open: Vec<usize>,
    /// Search margin per net.
    margins: Vec<u32>,
    /// How often each net was displaced and found no other way.
    stuck: Vec<u32>,
    /// Moves tried per net: each starts from another pad while the net has no copper. From one
    /// pad alone, a net would get nothing where that pad cannot be reached.
    tried: Vec<usize>,
}

impl Problem<'_> {
    /// Connections (weighted) that `r` leaves open.
    fn open(&self, j: usize, r: &NetRoute) -> usize {
        if r.complete {
            return 0;
        }
        let job = &self.jobs[j];
        let have: BTreeSet<usize> =
            joined_islands(job, r).into_iter().chain(job.plane.iter().copied()).collect();
        let weight = if job.tier <= 1 { CRITICAL } else { 1 };
        (job.islands.len() - have.len().max(1)).max(1) * weight
    }

    fn sized(&self, j: usize, r: &mut NetRoute) {
        let job = &self.jobs[j];
        let (legal, vm) = (&self.legal[job.class], &self.cfg.vm);
        reserve(self.grid, self.plan, vm, legal, job.net, job.class, self.stubs, r);
    }

    /// Adds connections of net `j` to `kept`.
    fn route(
        &self,
        st: &State,
        routes: &[NetRoute],
        j: usize,
        kept: &NetRoute,
        how: Search,
    ) -> NetRoute {
        let near = near_field(self.grid, self.jobs, routes, j);
        route_one(
            self.grid,
            self.legal,
            self.plan,
            self.stubs,
            st,
            &self.jobs[j],
            how.margin,
            how.price,
            &self.cfg.vm,
            self.cfg.pour.as_ref(),
            near.as_deref(),
            &self.cfg.lean,
            None,
            Some(Kept { route: kept, most: how.most, start: how.start }),
        )
        .0
    }

    /// The part of `r` that is not in conflict and hangs together.
    fn clear_part(&self, st: &State, j: usize, r: &NetRoute) -> NetRoute {
        let job = &self.jobs[j];
        let mut left = r.clone();
        left.paths = clear_paths(job, r, &st.snode, |path, used| {
            let mut one = NetRoute { paths: vec![path], stubs: used, ..NetRoute::default() };
            self.sized(j, &mut one);
            conflicts(st, self.grid, self.plan, &one)
        });
        left.stubs.retain(|&s| ends_at(&left.paths, st.snode[s as usize]));
        left.complete = false;
        one_tree(job, &st.snode, &mut left);
        self.sized(j, &mut left);
        left
    }

    /// Nets (without `j`) that `r`, just added to `st`, is in conflict with.
    fn victims(&self, st: &State, routes: &[NetRoute], j: usize, r: &NetRoute) -> Vec<usize> {
        let Some(at) = r.bbox else { return Vec::new() };
        let by = self.plan.max_radius() + 1;
        let at = inflate(at, by, self.grid);
        (0..routes.len())
            .filter(|&v| v != j)
            .filter(|&v| routes[v].bbox.is_some_and(|b| !disjoint(at, inflate(b, by, self.grid))))
            .filter(|&v| conflicts(st, self.grid, self.plan, &routes[v]))
            .collect()
    }

    /// Routes one more connection of net `j` through the others, and what that displaces
    /// anew. `st` is as before after the call.
    fn attempt(&self, st: &mut State, routes: &[NetRoute], j: usize, now: &Standing) -> Move {
        let (grid, plan) = (self.grid, self.plan);
        let mut mv = Move::default();
        commit(st, &routes[j], -1);
        let mut kept = routes[j].clone();
        one_tree(&self.jobs[j], &st.snode, &mut kept);
        let through = Search { margin: now.margins[j], price: PRICE, most: 1, start: now.tried[j] };
        let mut r = self.route(st, routes, j, &kept, through);
        if r.paths.len() == kept.paths.len() {
            commit(st, &routes[j], 1);
            mv.no_way = true;
            return mv;
        }
        commit(st, &r, 1);
        if conflicts(st, grid, plan, &r) {
            mv.fought = held(&r).filter(|&n| overused(st, n as usize)).collect();
            for v in self.victims(st, routes, j, &r) {
                let mut left = self.clear_part(st, v, &routes[v]);
                commit(st, &routes[v], -1);
                commit(st, &left, 1);
                if left.paths.is_empty() || conflicts(st, grid, plan, &left) {
                    commit(st, &left, -1);
                    left = NetRoute::default();
                }
                mv.changes.push((v, left));
            }
            // In conflict with itself (two of its own holes too close).
            if conflicts(st, grid, plan, &r) {
                commit(st, &r, -1);
                r = NetRoute::default();
            }
        }
        let signed = |n: usize| isize::try_from(n).unwrap_or(isize::MAX);
        mv.more = signed(self.open(j, &r)) - signed(now.open[j]);
        // The displaced ones look for another way that is free, the hardest first: once too
        // many have none, the move is refused anyway.
        mv.changes.sort_by_key(|&(v, _)| Reverse((now.stuck[v], v)));
        for (v, route) in &mut mv.changes {
            if mv.more > 0 {
                break;
            }
            let v = *v;
            commit(st, route, -1);
            let (margin, price) = (now.margins[v], f32::INFINITY);
            let free = Search { margin, price, most: usize::MAX, start: 0 };
            let mut new = self.route(st, routes, v, route, free);
            commit(st, &new, 1);
            if conflicts(st, grid, plan, &new) {
                commit(st, &new, -1);
                new = std::mem::take(route);
                commit(st, &new, 1);
            }
            let open = self.open(v, &new);
            if open > now.open[v] {
                mv.stuck.push(v);
            }
            mv.more += signed(open) - signed(now.open[v]);
            *route = new;
        }
        mv.changes.push((j, r));
        for (v, r) in &mv.changes {
            commit(st, r, -1);
            commit(st, &routes[*v], 1);
            for b in r.bbox.iter().chain(&routes[*v].bbox) {
                mv.area = Some(mv.area.map_or(*b, |a| union_box(a, *b)));
            }
        }
        if mv.more > 0 {
            mv.changes.clear();
        }
        mv
    }
}

/// Moves on from the legal `routes` until no move has closed a connection for a while.
/// Returns the state that belongs to them and the number of moves tried.
pub(super) fn improve(
    pb: &Problem<'_>,
    margins: &[u32],
    order: &[usize],
    st: State,
    routes: &mut [NetRoute],
) -> (State, usize) {
    let (grid, plan, jobs) = (pb.grid, pb.plan, pb.jobs);
    let mut now = Standing {
        open: (0..jobs.len()).map(|j| pb.open(j, &routes[j])).collect(),
        margins: margins.to_vec(),
        stuck: vec![0; jobs.len()],
        tried: vec![0; jobs.len()],
    };
    let mut queue: VecDeque<usize> = order.iter().copied().filter(|&j| now.open[j] > 0).collect();
    // What follows needs time too: smoothing, the pours, the windows.
    let deadline = pb.cfg.deadline.half();
    if queue.is_empty() || deadline.wraps_up() {
        return (st, 0);
    }
    let before: usize = now.open.iter().sum();
    let mut wider = vec![0u8; jobs.len()];
    let mut states = vec![st; BATCH.min(queue.len())];
    states.par_iter_mut().for_each(|s| s.hist.fill(0.0));
    let (mut steps, mut idle) = (0usize, 0usize);
    while !queue.is_empty() && idle <= PATIENCE * queue.len() && !deadline.wraps_up() {
        let batch: Vec<usize> = queue.drain(..states.len().min(queue.len())).collect();
        let moves: Vec<Move> = states
            .par_iter_mut()
            .zip(&batch)
            .map(|(st, &j)| pb.attempt(st, routes, j, &now))
            .collect();
        steps += batch.len();
        idle += batch.len();
        let mut areas: Vec<IBox> = Vec::new();
        let mut again: Vec<usize> = Vec::new();
        for (j, mv) in batch.into_iter().zip(moves) {
            now.tried[j] += 1;
            if mv.no_way {
                let wide = now.margins[j].saturating_mul(3).saturating_add(8);
                now.margins[j] = wide.min(grid.nx.max(grid.ny));
                wider[j] += 1;
                if wider[j] <= WIDER {
                    queue.push_back(j);
                }
                continue;
            }
            mv.stuck.iter().for_each(|&v| now.stuck[v] += 1);
            states.par_iter_mut().for_each(|st| {
                mv.fought.iter().for_each(|&n| st.hist[n as usize] += HISTORY);
            });
            let area = mv.area.map(|a| inflate(a, 2 * plan.max_radius() + 1, grid));
            if !mv.changes.is_empty()
                && area.is_some_and(|a| areas.iter().any(|&b| !disjoint(a, b)))
            {
                again.push(j);
                continue;
            }
            if !mv.changes.is_empty() {
                areas.extend(area);
                if mv.more < 0 {
                    idle = 0;
                }
            }
            states.par_iter_mut().for_each(|st| {
                for (v, r) in &mv.changes {
                    commit(st, &routes[*v], -1);
                    commit(st, r, 1);
                }
            });
            for (v, r) in mv.changes {
                let open = pb.open(v, &r);
                if open > 0 && now.open[v] == 0 {
                    queue.push_back(v);
                }
                now.open[v] = open;
                routes[v] = r;
            }
            if now.open[j] > 0 {
                queue.push_back(j);
            }
        }
        queue.retain(|&j| now.open[j] > 0);
        again.into_iter().rev().filter(|&j| now.open[j] > 0).for_each(|j| queue.push_front(j));
    }
    let after: usize = now.open.iter().sum();
    tracing::info!(before, after, steps, "swaps");
    (states.swap_remove(0), steps)
}

/// Leaves the largest connected part of the paths of `r`.
fn one_tree(job: &NetJob, snode: &[NodeIdx], r: &mut NetRoute) {
    let n = r.paths.len();
    if n < 2 {
        return;
    }
    let nodes: Vec<FxHashSet<NodeIdx>> =
        r.paths.iter().map(|p| p.iter().copied().collect()).collect();
    let islands: Vec<Vec<usize>> = r
        .paths
        .iter()
        .map(|p| {
            let used = r.stubs.iter().copied();
            let used = used.filter(|&s| ends_at(std::slice::from_ref(p), snode[s as usize]));
            let one =
                NetRoute { paths: vec![p.clone()], stubs: used.collect(), ..NetRoute::default() };
            joined_islands(job, &one)
        })
        .collect();
    let meet = |a: usize, b: usize| {
        let ends = |p: &[NodeIdx], on: &FxHashSet<NodeIdx>| {
            on.contains(&p[0]) || on.contains(&p[p.len() - 1])
        };
        ends(&r.paths[b], &nodes[a])
            || ends(&r.paths[a], &nodes[b])
            || islands[a].iter().any(|i| islands[b].contains(i))
    };
    let mut part = vec![usize::MAX; n];
    for a in 0..n {
        if part[a] != usize::MAX {
            continue;
        }
        part[a] = a;
        let mut open = vec![a];
        while let Some(x) = open.pop() {
            for (b, p) in part.iter_mut().enumerate() {
                if *p == usize::MAX && meet(x, b) {
                    *p = a;
                    open.push(b);
                }
            }
        }
    }
    let count = |a: usize| part.iter().filter(|&&p| p == a).count();
    let best = (0..n).max_by_key(|&a| (count(a), Reverse(a))).unwrap_or(0);
    let mut k = 0;
    r.paths.retain(|_| {
        k += 1;
        part[k - 1] == best
    });
    r.stubs.retain(|&s| ends_at(&r.paths, snode[s as usize]));
}
