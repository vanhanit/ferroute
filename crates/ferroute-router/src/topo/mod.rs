// SPDX-License-Identifier: AGPL-3.0-only
//! Topological (rubber-band) routing core — `docs/ARCHITECTURE_RFC.md` §4.8.
//!
//! **Topology first.** Every copper layer becomes a Delaunay channel graph over the
//! obstacles' octagon corners, the pads' break-out points and candidate via sites
//! ([`tri`]). Connections are searched in a planar *sketch* ([`sketch`]): a wire is a
//! sequence of channel crossings in a fixed order among the other wires, so which side of
//! every obstacle it passes is decided — and no two wires of a layer can cross — before any
//! coordinate exists. Negotiated congestion (present cost and history on channels and via
//! sites, PathFinder-style) spreads the wires until the channels hold them.
//!
//! **Geometry second.** Each sketched wire is realised as the cheapest exactly legal
//! octilinear path inside its sleeve of triangles ([`realize`], [`vis`]), outermost wires
//! first, in parallel batches of disjoint regions; Gauss–Seidel relaxation then pulls the
//! rubber bands taut together. Legality is the oracle's own rules with exact predicates
//! ([`space`]), so realised copper never introduces a violation (INV-TOPO-1).
//!
//! Differential pairs, direct pad links and area-array escapes are placed first as fixed
//! copper (the pair centre-lines with the same gridless search). Whatever the core leaves
//! open — and nets it does not take — is completed by the lattice router on top of the
//! topological copper; if the result is still incomplete, a pure lattice pass is run and
//! the more complete outcome wins, so completion never drops below the lattice's.

pub mod realize;
pub mod sketch;
pub mod space;
pub mod tri;
pub mod vis;

use crate::diffpair::CentreSearch;
use crate::{Core, Prestage, RouteError, RouteOutcome, RouteStats, RouterConfig, Setup};
use ferroute_board::{Board, BoardEdit, LayerId, LayerSet, NetId, Origin, PadId, Track, Via};
use ferroute_geom::oct::Oct;
use ferroute_geom::{Coord, Dir8, Hull, Point, Rect};
use realize::{Conn, Ctx, NetGeom};
use serde::{Deserialize, Serialize};
use sketch::{Params, Request, Route, Sketch, Source, Target};
use space::Space;
use std::collections::BTreeSet;
use std::time::Instant;
use tri::{Graph, NONE, TermSpec};
use vis::{off, steps};

/// Settings of the topological core.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TopoConfig {
    /// Gauss–Seidel rubber-band relaxation rounds after realisation.
    pub relax_rounds: u32,
    /// Obstacle sides longer than this (nm) get extra channel-graph vertices.
    pub sample: i64,
    /// Complete what the topological core leaves open with the lattice router.
    pub fallback: bool,
    /// Also route with the lattice alone and keep the better result: more complete, fewer
    /// hard-rule violations, then the lower [`crate::RouteStats::quality_cost_um`].
    pub best_of: bool,
    /// Topological rounds (each re-sketches the nets still incomplete around the copper
    /// realised before).
    pub rounds: u32,
    /// Window re-routes of open connections ([`crate::window`]) also try the topological
    /// core where no lattice order is accepted (with either core; off by default, the
    /// engine's core guard turns it on for both of its pipelines).
    pub windows: bool,
}

impl Default for TopoConfig {
    fn default() -> Self {
        Self {
            relax_rounds: 3,
            sample: 2_000_000,
            fallback: true,
            best_of: true,
            rounds: 3,
            windows: false,
        }
    }
}

/// What the topological core did (deterministic).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TopoStats {
    /// Connections the core attempted.
    pub connections: usize,
    /// Of those, found in the sketch.
    pub sketched: usize,
    /// Of those, realised as copper.
    pub realised: usize,
    /// Negotiation rounds run.
    pub iterations: u32,
    /// Channel and via-site overflow left after negotiation (wires).
    pub overflow: f64,
    pub triangles: usize,
    pub via_sites: usize,
    pub wires: usize,
    /// Wires the relaxation rounds shortened.
    pub relaxed: usize,
    /// Parallel realisation batches.
    pub batches: usize,
    /// Nets the lattice fallback routed or completed.
    pub fallback_nets: usize,
    /// The pure lattice pass was better (see [`TopoConfig::best_of`]) and was kept instead.
    pub lattice_kept: bool,
    /// Topological rounds run.
    pub rounds: u32,
    /// Connections given up in realisation because their sketched via site was taken.
    pub via_conflicts: usize,
}

/// A place where a wire of a pad island starts or ends.
#[derive(Clone, Debug)]
pub struct Term {
    pub net: NetId,
    pub island: usize,
    pub pad: Option<PadId>,
    /// The terminal vertex (a pad break-out, an escape end or a pad centre).
    pub at: Point,
    /// Routable layers on which it exists.
    pub layers: LayerSet,
    /// Direction a wire leaves along.
    pub heading: Option<Dir8>,
    /// Copper anchor the stub starts from (the pad centre).
    pub anchor: Option<Point>,
    /// A via-in-pad terminal (needs a via at `at`).
    pub via_in_pad: bool,
    /// Entry axes of the terminal's pad (bit per [`Dir8`]).
    pub axes: u8,
    /// Channel-graph piece it belongs to.
    pub core: u32,
}

/// Entry directions of `pad` along which a trace of `width` can leave straight for one
/// pitch (`width + clearance`) past the break-out, clear of every pad of another net on the
/// same part: the others would turn the wire in the gap between the part's pads. A pad
/// whose directions are all blocked keeps them all.
fn open_entry_dirs(
    board: &Board,
    pad: PadId,
    hull: &Hull,
    width: Coord,
    clearance: Coord,
) -> Vec<(i64, i64)> {
    let all = crate::access::entry_dirs(board, pad);
    let p = board.pad(pad);
    let c = board.pad_position(pad);
    let foreign: Vec<(Hull, NetId)> = board
        .footprint(p.footprint)
        .pads
        .iter()
        .filter(|&&q| q != pad && board.pad(q).net != p.net)
        .map(|&q| (board.pad_hull(q), board.pad(q).net))
        .collect();
    let open: Vec<(i64, i64)> = all
        .iter()
        .copied()
        .filter(|&d| {
            let Some(dir) = Dir8::from_delta(d.0, d.1) else { return true };
            let b = breakout(hull, c, d);
            let leg = Hull::capsule(b, off(b, dir, steps(dir, width + clearance)), width / 2);
            !foreign.iter().any(|(h, n)| {
                leg.clearance_violated(h, clearance.max(board.clearance_between(p.net, *n)))
            })
        })
        .collect();
    if open.is_empty() { all } else { open }
}

/// Where the ray from the pad centre `c` along `d` leaves the octagon of `hull` (on or just
/// outside its boundary).
#[must_use]
pub fn breakout(hull: &Hull, c: Point, d: (i64, i64)) -> Point {
    let o = Oct::of_hull(hull, 0);
    let forms = [((1, 0), o.x), ((0, 1), o.y), ((1, 1), o.s), ((1, -1), o.d)];
    // Smallest t ≥ 0 (as num / den) at which some constraint is reached.
    let mut best: Option<(i64, i64)> = None;
    for ((a, b), [lo, hi]) in forms {
        let fd = a * d.0 + b * d.1;
        let fc = a * c.x + b * c.y;
        let (num, den) = match fd.cmp(&0) {
            std::cmp::Ordering::Greater => (hi - fc, fd),
            std::cmp::Ordering::Less => (fc - lo, -fd),
            std::cmp::Ordering::Equal => continue,
        };
        if best.is_none_or(|(bn, bd)| {
            i128::from(num) * i128::from(bd) < i128::from(bn) * i128::from(den)
        }) {
            best = Some((num, den));
        }
    }
    let (num, den) = best.unwrap_or((0, 1));
    let t = (num.max(0) + den - 1).div_euclid(den);
    Point::new(c.x + d.0 * t, c.y + d.1 * t)
}

/// One net's connection plan.
#[derive(Clone, Debug)]
struct NetPlan {
    net: NetId,
    /// Terminal ids per island.
    islands: Vec<Vec<u32>>,
    on_plane: Vec<bool>,
    /// Via sites that reach the net's plane, with the plane's layer index.
    plane_sites: Vec<(u32, usize)>,
    room: f64,
    clearance: f64,
    via_room: f64,
    layers: Vec<bool>,
    key: (u64, u64),
}

/// Negotiation state of one round.
struct Neg {
    sk: Sketch,
    /// Terminals in use (their stub carries a wire).
    used: Vec<bool>,
    /// Routes per plan.
    routes: Vec<Vec<Route>>,
    /// Plan of every net (`usize::MAX`: not routed in this round).
    plan_idx: Vec<usize>,
    queue: std::collections::VecDeque<usize>,
    queued: Vec<bool>,
    /// Times each plan was ripped up (all iterations) and in this iteration.
    ripped: Vec<u32>,
    ripped_now: Vec<u32>,
    /// Rip-up penalty unit (nm).
    rip_unit: f64,
}

/// Most rip-ups of one net within a negotiation iteration.
const RIPS_PER_ITERATION: u32 = 2;

impl Neg {
    fn plan_of(&self, n: NetId) -> Option<usize> {
        self.plan_idx.get(n.idx()).copied().filter(|&k| k != usize::MAX)
    }

    /// Rips plan `j` up and queues it for re-routing.
    fn rip_up(&mut self, plans: &[NetPlan], j: usize) {
        for r in std::mem::take(&mut self.routes[j]) {
            self.sk.rip(&r);
        }
        for t in plans[j].islands.iter().flatten() {
            self.used[*t as usize] = false;
        }
        self.ripped[j] += 1;
        self.ripped_now[j] += 1;
        if !self.queued[j] {
            self.queued[j] = true;
            self.queue.push_back(j);
        }
    }

    /// Price of crossing a wire of each net (indexed by net): infinite for nets outside
    /// this round and for nets ripped up too often in this iteration.
    fn rip_costs(&self, plans: &[NetPlan], p: &Params) -> Vec<f64> {
        let mut v = vec![f64::INFINITY; self.plan_idx.len()];
        for (j, np) in plans.iter().enumerate() {
            if self.ripped_now[j] < RIPS_PER_ITERATION {
                #[allow(clippy::cast_precision_loss)]
                let times = f64::from(self.ripped[j]);
                v[np.net.idx()] = self.rip_unit * p.pres * (1.0 + times);
            }
        }
        v
    }
}

struct Planner<'a> {
    graph: &'a Graph,
    terms: &'a [Term],
    vm: &'a crate::vspan::ViaModel,
    frame: Rect,
}

impl Planner<'_> {
    fn term_box(&self, ts: &[u32]) -> Option<Rect> {
        Rect::from_points(&ts.iter().map(|&t| self.terms[t as usize].at).collect::<Vec<_>>())
    }

    fn sources(&self, ts: &[u32], used: &[bool]) -> Vec<Source> {
        let mut out = Vec::new();
        for &t in ts {
            if used[t as usize] {
                continue;
            }
            for (z, lg) in self.graph.layers.iter().enumerate() {
                let v = lg.term_vert[t as usize];
                if v != NONE && self.terms[t as usize].layers.contains(lg.layer) {
                    out.push(Source { z, v, heading: self.terms[t as usize].heading });
                }
            }
        }
        out
    }

    fn targets(&self, ts: &[u32], used: &[bool]) -> Vec<Target> {
        self.sources(ts, used)
            .into_iter()
            .map(|s| Target { z: s.z, v: s.v, heading: s.heading })
            .collect()
    }

    /// Routes all connections of `np` into the sketch; returns the routes and the islands
    /// left unconnected.
    fn route_net(
        &self,
        neg: &mut Neg,
        plans: &[NetPlan],
        k: usize,
        p: &Params,
        next_conn: &mut u32,
    ) -> (Vec<Route>, usize) {
        let np = &plans[k];
        let mut routes: Vec<Route> = Vec::new();
        let mut failed = 0usize;
        let n = np.islands.len();
        let plane = !np.plane_sites.is_empty();
        let mut tree: Vec<usize> =
            if plane { (0..n).filter(|&i| np.on_plane[i]).collect() } else { vec![0] };
        let mut rest: Vec<usize> = (0..n).filter(|i| !tree.contains(i)).collect();
        while !rest.is_empty() {
            // Nearest island to the tree (or, for planes, in order).
            let pick = if plane || tree.is_empty() {
                0
            } else {
                let tb =
                    tree.iter().filter_map(|&i| self.term_box(&np.islands[i])).reduce(Rect::union);
                rest.iter()
                    .enumerate()
                    .min_by_key(|&(_, &i)| {
                        let b = self.term_box(&np.islands[i]);
                        match (tb, b) {
                            (Some(t), Some(b)) => {
                                let dx = (t.min.x - b.max.x).max(b.min.x - t.max.x).max(0);
                                let dy = (t.min.y - b.max.y).max(b.min.y - t.max.y).max(0);
                                (dx.max(dy), i)
                            }
                            _ => (Coord::MAX, i),
                        }
                    })
                    .map_or(0, |(k, _)| k)
            };
            let i = rest.remove(pick);
            let sources = self.sources(&np.islands[i], &neg.used);
            let tree_terms: Vec<u32> =
                tree.iter().flat_map(|&j| np.islands[j].iter().copied()).collect();
            let targets = self.targets(&tree_terms, &neg.used);
            let attach: Vec<u32> = routes.iter().flat_map(|r| r.wires.iter().copied()).collect();
            let plane_sites = if plane { np.plane_sites.clone() } else { Vec::new() };
            if sources.is_empty()
                || (targets.is_empty() && attach.is_empty() && plane_sites.is_empty())
            {
                failed += 1;
                continue;
            }
            let mut pts: Vec<Point> =
                sources.iter().map(|s| self.graph.layers[s.z].at(s.v)).collect();
            pts.extend(targets.iter().map(|t| self.graph.layers[t.z].at(t.v)));
            let local = Rect::from_points(&pts).unwrap_or(self.frame);
            let span = (local.max.x - local.min.x).max(local.max.y - local.min.y);
            let mut found = None;
            // A plane net's island drops to its plane (a dog-bone); only when it cannot does
            // it link to the islands already connected (as the lattice does).
            let local_w = local.inflate((span / 2).max(5_000_000));
            let near = local.inflate(span.max(10_000_000));
            let nearby: Vec<(u32, usize)> = plane_sites
                .iter()
                .copied()
                .filter(|&(s, _)| near.contains(self.graph.sites[s as usize].at))
                .collect();
            let attempts: Vec<(bool, Rect)> = if plane {
                vec![(true, local_w), (true, self.frame), (false, local_w), (false, self.frame)]
            } else {
                vec![(false, local_w), (false, self.frame)]
            };
            for (plane_only, window) in attempts {
                let req = Request {
                    net: np.net,
                    conn: *next_conn,
                    room: np.room,
                    clearance: np.clearance,
                    via_room: np.via_room,
                    sources: sources.clone(),
                    targets: if plane_only { Vec::new() } else { targets.clone() },
                    attach: if plane_only { Vec::new() } else { attach.clone() },
                    plane_sites: if plane { nearby.clone() } else { Vec::new() },
                    layers: np.layers.clone(),
                    window,
                };
                if req.targets.is_empty() && req.attach.is_empty() && req.plane_sites.is_empty() {
                    continue;
                }
                // Wires of other nets in the way may be crossed — and then ripped up — at a
                // price that grows with how often their net was ripped (negotiated
                // planarity); the route itself is then searched again without crossings.
                let rip = neg.rip_costs(plans, p);
                if let Some((steps, _, crossed)) =
                    neg.sk.search_soft(self.graph, self.vm, &req, p, Some(&rip))
                {
                    if crossed.is_empty() {
                        found = Some((req, steps));
                        break;
                    }
                    let mut nets: Vec<NetId> =
                        crossed.iter().map(|&w| neg.sk.wires[w as usize].net).collect();
                    nets.sort_unstable();
                    nets.dedup();
                    for n in nets {
                        if let Some(j) = neg.plan_of(n) {
                            neg.rip_up(plans, j);
                        }
                    }
                    if let Some((steps, _)) = neg.sk.search(self.graph, self.vm, &req, p) {
                        found = Some((req, steps));
                        break;
                    }
                }
            }
            let Some((req, steps)) = found else {
                failed += 1;
                continue;
            };
            *next_conn += 1;
            let route = neg.sk.commit(self.graph, &req, &steps);
            // The route's end terminals are used up (their stub carries this wire).
            for (wk, &w) in route.wires.iter().enumerate() {
                let wire = &neg.sk.wires[w as usize];
                let lg = &self.graph.layers[wire.z];
                let ends = [(wk == 0, wire.start), (wk + 1 == route.wires.len(), wire.end)];
                for (first_or_last, e) in ends {
                    if let (true, sketch::End::Vertex(v)) = (first_or_last, e)
                        && let tri::VKind::Terminal(t) = lg.verts[v as usize].kind
                    {
                        neg.used[t as usize] = true;
                    }
                }
            }
            routes.push(route);
            tree.push(i);
        }
        (routes, failed)
    }
}

fn net_geom(board: &Board, net: NetId) -> NetGeom {
    let c = board.rules.class_of(board, net);
    NetGeom {
        width: c.track_width,
        clearance: c.clearance,
        via: (c.via_diameter, c.via_drill),
        micro: (c.microvia_diameter, c.microvia_drill),
    }
}

/// What one topological round produced.
struct Round {
    tracks: Vec<Track>,
    vias: Vec<Via>,
    /// Nets the round could not complete.
    incomplete: Vec<NetId>,
    /// Connections sketched and realised in this round.
    sketched: usize,
    realised: usize,
}

/// An attach terminal on fixed copper of a net.
struct CopperTerm {
    /// Terminal vertex, clear of the track's copper by one wire half-width.
    at: Point,
    /// Direction the wire leaves along (straight on from a free end, or square to the
    /// track for a T-foot).
    heading: Dir8,
    /// Point on the track's centre line the stub starts from.
    anchor: Point,
    layer: LayerId,
    /// Channel-graph piece of the track.
    core: u32,
}

/// Attach terminals on the fixed copper of island `gi` of `net`: the straight continuation
/// of every free track end, and T-feet square to the track (both sides) every `sample`
/// along octilinear tracks long enough to keep them clear of the track's ends. Each sits
/// one wire half-width clear of the track's copper, so a following bend (≤ 90°) neither
/// overlaps it nor forms an acid trap; points other same-net copper covers are skipped.
fn copper_terms(
    work: &Board,
    net: NetId,
    gi: usize,
    detail: &crate::IslandDetail,
    track_piece: &std::collections::BTreeMap<u32, u32>,
    width: Coord,
    sample: Coord,
) -> Vec<CopperTerm> {
    let mine: Vec<usize> = (0..work.tracks.len())
        .filter(|&k| work.tracks[k].net == net && detail.track_island[k] == Some(gi))
        .collect();
    if mine.is_empty() {
        return Vec::new();
    }
    // The net's copper: (track index or none, layers, hull).
    let copper: Vec<(Option<usize>, LayerSet, Hull)> = work
        .tracks
        .iter()
        .enumerate()
        .filter(|(_, t)| t.net == net)
        .map(|(k, t)| (Some(k), LayerSet::single(t.layer), t.hull()))
        .chain(work.vias.iter().filter(|v| v.net == net).map(|v| (None, v.layers, v.hull())))
        .chain(
            work.pad_ids()
                .filter(|&id| work.pad(id).net == net)
                .map(|id| (None, work.pad(id).layers, work.pad_hull(id))),
        )
        .collect();
    // Other same-net copper covering `p` on `layer` (besides track `own`).
    let covered = |p: Point, layer: LayerId, own: usize| {
        let dot = Hull::disk(p, 0);
        copper.iter().any(|(k, ls, h)| {
            *k != Some(own) && ls.contains(layer) && h.clearance_violated(&dot, 0)
        })
    };
    let mut out = Vec::new();
    for k in mine {
        let t = &work.tracks[k];
        let Some(&core) = track_piece.get(&u32::try_from(k).unwrap_or(NONE)) else { continue };
        let Some(dir) = Dir8::from_vector(t.end - t.start) else { continue };
        let clear = (t.width + width) / 2 + 1;
        for (p, d) in [(t.end, dir), (t.start, dir.opposite())] {
            if !covered(p, t.layer, k) {
                out.push(CopperTerm {
                    at: off(p, d, steps(d, clear)),
                    heading: d,
                    anchor: p,
                    layer: t.layer,
                    core,
                });
            }
        }
        // T-feet: grid steps along the track, kept 2·(clear + width) from both ends.
        let n = (t.end - t.start).x.abs().max((t.end - t.start).y.abs());
        let margin = steps(dir, 2 * (clear + width));
        let gap = steps(dir, sample.max(1));
        if n < 2 * margin {
            continue;
        }
        let mut at = margin;
        let mut feet = Vec::new();
        while at <= n - margin {
            feet.push(at);
            at += gap;
        }
        if feet.is_empty() {
            feet.push(n / 2);
        }
        for s in feet {
            let m = off(t.start, dir, s);
            if covered(m, t.layer, k) {
                continue;
            }
            for d in [Dir8::ALL[(dir.index() + 2) % 8], Dir8::ALL[(dir.index() + 6) % 8]] {
                out.push(CopperTerm {
                    at: off(m, d, steps(d, clear)),
                    heading: d,
                    anchor: m,
                    layer: t.layer,
                    core,
                });
            }
        }
    }
    out
}

/// Search effort of one sketch search (popped states).
const SKETCH_POPS: usize = 80_000;
/// Search effort of one wire realisation (popped states).
const WIRE_POPS: usize = 40_000;
/// Negotiation iterations without improvement before it stops. Small boards can still
/// improve after several flat iterations (`demo_dru` needs five), so keep a margin.
const STALE_ITERATIONS: u32 = 6;
/// From this iteration on, negotiation whose overflow is still above
/// [`CONVERGE_SHARE`] of its first iteration's is not converging (dense ball grids keep
/// thousands of wires of overflow while the present cost grows a hundredfold): it stops,
/// and realisation, the later rounds and the lattice take what it has. Small boards can
/// rise for a few iterations before they fall (`demo_2layer` peaks at the third).
const CONVERGE_ITERATIONS: u32 = 5;
const CONVERGE_SHARE: f64 = 0.9;

/// Has negotiation failed to converge after `iteration` iterations, with `first` the
/// overflow after the first one and `now` the current one?
fn not_converging(first: f64, now: f64, iteration: u32) -> bool {
    iteration >= CONVERGE_ITERATIONS && now > 0.0 && now > CONVERGE_SHARE * first
}

/// One topological round on `work` (whose copper is all fixed): terminals, channel graph,
/// negotiated sketch and realisation for `nets` (all when `None`).
#[allow(clippy::too_many_lines, clippy::too_many_arguments)]
fn round(
    work: &Board,
    cfg: &RouterConfig,
    layers: &[LayerId],
    vm: &crate::vspan::ViaModel,
    nets: Option<&[NetId]>,
    taken: &[(PadId, Dir8)],
    escapes: &[crate::escape::Escape],
    used_ends: &[Point],
    stats: &mut TopoStats,
) -> Round {
    let mut space = Space::new(work);
    let all = work.all_layers();
    let routable = LayerSet(layers.iter().fold(0, |m, l| m | LayerSet::single(*l).0));
    // Piece of every pad (the channel graph lists the space's static items first).
    let mut pad_piece: std::collections::BTreeMap<PadId, u32> = std::collections::BTreeMap::new();
    // Piece of every fixed track end (an escape end lies on its last escape track).
    let mut end_piece: std::collections::BTreeMap<(Point, LayerId, NetId), u32> =
        std::collections::BTreeMap::new();
    let mut track_piece: std::collections::BTreeMap<u32, u32> = std::collections::BTreeMap::new();
    for (k, it) in space.st.items.iter().enumerate() {
        let k = u32::try_from(k).unwrap_or(NONE);
        match it.item {
            ferroute_drc::ItemRef::Pad(p) => {
                pad_piece.insert(p, k);
            }
            ferroute_drc::ItemRef::Track(ti) => {
                track_piece.insert(ti, k);
                let t = &work.tracks[ti as usize];
                for p in [t.start, t.end] {
                    end_piece.entry((p, t.layer, t.net)).or_insert(k);
                }
            }
            _ => {}
        }
    }
    let (poured, stitch) = crate::uncut::view(work, cfg);
    let detail = crate::island_detail(&poured, &stitch);
    let fills = ferroute_drc::zones::fill_polys(&poured);
    let mut terms: Vec<Term> = Vec::new();
    let mut plans: Vec<NetPlan> = Vec::new();
    let default_class =
        work.rules.classes.first().map_or((600_000, 300_000), |c| (c.via_diameter, c.via_drill));
    let ref_geom = net_geom(work, NetId::NONE);
    for net in work.net_ids().skip(1) {
        if nets.is_some_and(|v| !v.contains(&net)) {
            continue;
        }
        let groups = &detail.groups[net.idx()];
        let has_fill = fills.iter().any(|f| f.net == net);
        let off_plane = detail.on_plane[net.idx()].iter().filter(|&&b| !b).count();
        if groups.len() < 2 && !(has_fill && off_plane > 0) {
            continue;
        }
        let g = net_geom(work, net);
        let mut islands: Vec<Vec<u32>> = Vec::new();
        for (gi, group) in groups.iter().enumerate() {
            let mut ts: Vec<u32> = Vec::new();
            for &pad in group {
                let id = |terms: &Vec<Term>| u32::try_from(terms.len()).unwrap_or(NONE);
                if let Some(e) = escapes.iter().find(|e| e.pad == pad) {
                    if routable.contains(e.end.layer) && !used_ends.contains(&e.end.point) {
                        // The end lies inside its last escape track's octagon: the terminal
                        // is where the continuation leaves it (owned by that track, as a pad
                        // break-out by its pad), else every channel from it is closed. It sits
                        // half a width past that octagon, so only the anchor stub, which
                        // continues the escape straight to it, touches the escape copper.
                        let heading = e.end.heading.opposite();
                        let core = end_piece
                            .get(&(e.end.point, e.end.layer, net))
                            .copied()
                            .unwrap_or(NONE);
                        let at = space.st.items.get(core as usize).map_or(e.end.point, |it| {
                            let (dx, dy) = heading.delta();
                            let b = breakout(&it.hull, e.end.point, (i64::from(dx), i64::from(dy)));
                            off(b, heading, steps(heading, g.width / 2 + 1))
                        });
                        ts.push(id(&terms));
                        terms.push(Term {
                            net,
                            island: gi,
                            pad: Some(pad),
                            at,
                            layers: LayerSet::single(e.end.layer),
                            heading: Some(heading),
                            anchor: (at != e.end.point).then_some(e.end.point),
                            via_in_pad: false,
                            axes: 0,
                            core,
                        });
                    }
                    continue;
                }
                let c = work.pad_position(pad);
                let hull = work.pad_hull(pad);
                let pl = LayerSet(work.pad(pad).layers.0 & routable.0);
                let core = pad_piece.get(&pad).copied().unwrap_or(NONE);
                let axes = crate::access::entry_dirs(work, pad)
                    .into_iter()
                    .filter_map(|d| Dir8::from_delta(d.0, d.1))
                    .fold(0u8, |m, d| m | vis::bit(d));
                for d in open_entry_dirs(work, pad, &hull, g.width, g.clearance) {
                    let Some(dir) = Dir8::from_delta(d.0, d.1) else { continue };
                    if taken.contains(&(pad, dir)) || pl.is_empty() {
                        continue;
                    }
                    ts.push(id(&terms));
                    terms.push(Term {
                        net,
                        island: gi,
                        pad: Some(pad),
                        at: breakout(&hull, c, d),
                        layers: pl,
                        heading: Some(dir),
                        anchor: Some(c),
                        via_in_pad: false,
                        axes,
                        core,
                    });
                }
                if crate::via_in_pad_allowed(work, cfg, net, pad) && work.pad(pad).drill.is_none() {
                    let other = LayerSet(routable.0 & !work.pad(pad).layers.0);
                    if !other.is_empty() {
                        ts.push(id(&terms));
                        terms.push(Term {
                            net,
                            island: gi,
                            pad: Some(pad),
                            at: c,
                            layers: other,
                            heading: None,
                            anchor: Some(c),
                            via_in_pad: true,
                            axes: 0,
                            core: NONE,
                        });
                    }
                }
            }
            // The island's fixed copper is an attach target too.
            let escape_ends: Vec<Point> = escapes.iter().map(|e| e.end.point).collect();
            for ct in copper_terms(work, net, gi, &detail, &track_piece, g.width, cfg.topo.sample) {
                if !routable.contains(ct.layer) || escape_ends.contains(&ct.anchor) {
                    continue;
                }
                ts.push(u32::try_from(terms.len()).unwrap_or(NONE));
                terms.push(Term {
                    net,
                    island: gi,
                    pad: None,
                    at: ct.at,
                    layers: LayerSet::single(ct.layer),
                    heading: Some(ct.heading),
                    anchor: Some(ct.anchor),
                    via_in_pad: false,
                    axes: 0,
                    core: ct.core,
                });
            }
            islands.push(ts);
        }
        let hpwl = {
            let pts: Vec<Point> = groups.iter().flatten().map(|&p| work.pad_position(p)).collect();
            Rect::from_points(&pts).map_or(0, |r| {
                u64::try_from((r.max.x - r.min.x) + (r.max.y - r.min.y)).unwrap_or(0)
            })
        };
        let first = cfg.first.iter().position(|&n| n == net).map_or(u64::MAX, |k| k as u64);
        plans.push(NetPlan {
            net,
            islands,
            on_plane: detail.on_plane[net.idx()].clone(),
            plane_sites: Vec::new(),
            #[allow(clippy::cast_precision_loss)]
            room: (g.width + g.clearance) as f64,
            #[allow(clippy::cast_precision_loss)]
            clearance: g.clearance as f64,
            #[allow(clippy::cast_precision_loss)]
            via_room: (g.via.0 + g.clearance) as f64,
            layers: layers
                .iter()
                .map(|&l| crate::crit::track_layer_allowed(work, net, l))
                .collect(),
            key: (
                first,
                hpwl.wrapping_mul(1 << 16)
                    ^ (crate::splitmix64(cfg.seed ^ u64::from(net.0)) & 0xFFFF),
            ),
        });
    }
    plans.sort_by_key(|p| (p.key, p.net));
    let specs: Vec<TermSpec> =
        terms.iter().map(|t| TermSpec { at: t.at, layers: t.layers, core: t.core }).collect();
    let t_graph = Instant::now();
    let graph = Graph::build(&space, layers, &specs, cfg.topo.sample, default_class);
    let graph_ms = t_graph.elapsed().as_secs_f64() * 1e3;
    let t_neg = Instant::now();
    // Plane sites per net: via sites whose via disk lies inside the net's own fill.
    for np in &mut plans {
        let stitching = stitch.contains(&np.net);
        let own: Vec<&ferroute_drc::zones::FillPoly<'_>> = fills
            .iter()
            .zip(&detail.fill_root)
            .filter(|(f, r)| {
                f.net == np.net && (!stitching || detail.main_root[np.net.idx()] == Some(**r))
            })
            .map(|(f, _)| f)
            .collect();
        if own.is_empty() {
            continue;
        }
        let vr = net_geom(work, np.net).via.0 / 2;
        for (s, site) in graph.sites.iter().enumerate() {
            for f in &own {
                let Some(z) = layers.iter().position(|&l| l == f.layer) else { continue };
                if f.bbox.contains(site.at) && f.index.contains_disk(site.at, vr) {
                    np.plane_sites.push((u32::try_from(s).unwrap_or(NONE), z));
                    break;
                }
            }
        }
    }
    // Topological negotiation.
    #[allow(clippy::cast_precision_loss)]
    let unit = (ref_geom.width + ref_geom.clearance) as f64;
    let planner = Planner {
        graph: &graph,
        terms: &terms,
        vm,
        frame: work
            .outline
            .bbox()
            .unwrap_or(Rect::new(Point::ORIGIN, Point::ORIGIN))
            .inflate(1_000_000),
    };
    let mut plan_idx = vec![usize::MAX; work.nets.len()];
    for (k, np) in plans.iter().enumerate() {
        plan_idx[np.net.idx()] = k;
    }
    let mut neg = Neg {
        sk: Sketch::new(&graph),
        used: vec![false; terms.len()],
        routes: vec![Vec::new(); plans.len()],
        plan_idx,
        queue: std::collections::VecDeque::new(),
        queued: vec![false; plans.len()],
        ripped: vec![0; plans.len()],
        ripped_now: vec![0; plans.len()],
        rip_unit: unit,
    };
    let mut net_failed: Vec<usize> = vec![0; plans.len()];
    let mut next_conn = 0u32;
    let mut redo: Vec<bool> = vec![true; plans.len()];
    stats.triangles += graph.layers.iter().map(|l| l.faces.len()).sum::<usize>();
    stats.via_sites += graph.sites.len();
    let mut pres = f64::from(cfg.pres_fac_first);
    let mut last_unrouted = usize::MAX;
    let mut best = (usize::MAX, u64::MAX);
    let mut stale = 0u32;
    let mut first_over = None;
    for iteration in 1..=cfg.max_iterations.max(1) {
        if iteration > 1 && cfg.deadline.expired() {
            break;
        }
        stats.iterations += 1;
        let p = Params {
            unit: unit * 2.0,
            via: f64::from(cfg.via_cost) * unit,
            pres,
            max_pops: SKETCH_POPS,
            hard_sites: false,
        };
        neg.ripped_now.fill(0);
        for (k, &r) in redo.iter().enumerate() {
            if r && !neg.queued[k] {
                neg.queued[k] = true;
                neg.queue.push_back(k);
            }
        }
        let budget = 4 * plans.len() + 8;
        let mut done = 0usize;
        while let Some(k) = neg.queue.pop_front() {
            neg.queued[k] = false;
            done += 1;
            if done > budget {
                break;
            }
            for r in std::mem::take(&mut neg.routes[k]) {
                neg.sk.rip(&r);
            }
            for t in plans[k].islands.iter().flatten() {
                neg.used[*t as usize] = false;
            }
            let (routes, failed) = planner.route_net(&mut neg, &plans, k, &p, &mut next_conn);
            neg.routes[k] = routes;
            net_failed[k] = failed;
        }
        // Nets left in the queue (budget spent) stay unrouted this iteration.
        while let Some(k) = neg.queue.pop_front() {
            neg.queued[k] = false;
            net_failed[k] = net_failed[k].max(1);
        }
        #[allow(clippy::cast_precision_loss)]
        let (over, nets) =
            neg.sk.overflow(&graph, unit, ref_geom.clearance as f64, f64::from(cfg.hist_fac));
        stats.overflow = over;
        let unrouted: usize = net_failed.iter().sum();
        tracing::debug!(unrouted, overflow = over, pres, "topo negotiation iteration");
        // Done when nothing overflows and no more connections were won this iteration.
        if over <= 0.0 && (unrouted == 0 || unrouted >= last_unrouted) {
            break;
        }
        if not_converging(*first_over.get_or_insert(over), over, iteration) {
            tracing::debug!(iteration, overflow = over, "topo negotiation not converging");
            break;
        }
        last_unrouted = unrouted;
        // Stop when neither overflow nor unrouted connections improve for a while (dense
        // boards would otherwise run every iteration without converging).
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let now = (unrouted, (over * 1000.0).round() as u64);
        if now < best {
            best = now;
            stale = 0;
        } else {
            stale += 1;
            if stale >= STALE_ITERATIONS {
                break;
            }
        }
        // Nets on overflow, and nets left incomplete (a rip-up may have freed their way).
        redo = plans
            .iter()
            .enumerate()
            .map(|(k, np)| nets.contains(&np.net) || net_failed[k] > 0)
            .collect();
        pres *= f64::from(cfg.pres_fac_mult);
    }
    // Legalisation: a via site holds one net. Negotiation that stopped with shared sites
    // leaves each to its first holder and reroutes the others with those sites closed
    // (realisation would otherwise drop all but one of them).
    let losers = neg.sk.site_losers();
    if !losers.is_empty() {
        let p = Params {
            unit: unit * 2.0,
            via: f64::from(cfg.via_cost) * unit,
            pres,
            max_pops: SKETCH_POPS,
            hard_sites: true,
        };
        let ks: Vec<usize> =
            (0..plans.len()).filter(|&k| losers.binary_search(&plans[k].net).is_ok()).collect();
        for &k in &ks {
            for r in std::mem::take(&mut neg.routes[k]) {
                neg.sk.rip(&r);
            }
            for t in plans[k].islands.iter().flatten() {
                neg.used[*t as usize] = false;
            }
        }
        for &k in &ks {
            let (routes, failed) = planner.route_net(&mut neg, &plans, k, &p, &mut next_conn);
            neg.routes[k] = routes;
            net_failed[k] = failed;
        }
        tracing::debug!(nets = ks.len(), "topo: shared via sites legalised");
    }
    let sk = neg.sk;
    let net_routes = neg.routes;
    // Realisation.
    let conns: Vec<Conn> = plans
        .iter()
        .zip(&net_routes)
        .flat_map(|(np, rs)| rs.iter().map(|r| Conn { net: np.net, route: r.clone() }))
        .collect();
    stats.connections += plans
        .iter()
        .map(|p| p.islands.len().saturating_sub(1).max(usize::from(!p.plane_sites.is_empty())))
        .sum::<usize>();
    stats.sketched += conns.len();
    let geom_of = |n: NetId| net_geom(work, n);
    let ctx = Ctx {
        graph: &graph,
        sketch: &sk,
        terms: &terms,
        geom: &geom_of,
        layers,
        all_layers: all,
        costs: vis::Costs {
            bend45: u64::try_from(((f64::from(cfg.bend45_cost) * unit) as i64).max(1)).unwrap_or(1),
            bend90: u64::try_from(((f64::from(cfg.bend90_cost) * unit) as i64).max(1)).unwrap_or(1),
            start_bend: u64::try_from((2.0 * unit) as i64).unwrap_or(0),
            max_turn: 2,
            short: 0,
        },
        relax_rounds: cfg.topo.relax_rounds,
        deadline: &cfg.deadline,
        max_pops: WIRE_POPS,
    };
    let negotiate_ms = t_neg.elapsed().as_secs_f64() * 1e3;
    let t_real = Instant::now();
    let real = realize::realize(&ctx, &mut space, &conns);
    tracing::debug!(
        sketched = conns.len(),
        realised = conns.len() - real.failed.len(),
        graph_ms,
        negotiate_ms,
        realise_ms = t_real.elapsed().as_secs_f64() * 1e3,
        "topo round"
    );
    stats.realised += conns.len() - real.failed.len();
    stats.wires += real.wires;
    stats.relaxed += real.relaxed;
    stats.batches += real.batches;
    stats.via_conflicts += real.via_conflicts;
    drop(space);
    let mut incomplete: Vec<NetId> = real.failed.iter().map(|&ci| conns[ci].net).collect();
    incomplete.extend(plans.iter().zip(&net_failed).filter(|(_, f)| **f > 0).map(|(p, _)| p.net));
    incomplete.sort_unstable();
    incomplete.dedup();
    Round {
        tracks: real.tracks,
        vias: real.vias,
        incomplete,
        sketched: conns.len(),
        realised: conns.len() - real.failed.len(),
    }
}

/// Routes `board` with the topological core (see the module docs).
///
/// # Errors
/// [`RouteError`] for invalid boards.
pub fn route(board: &Board, cfg: &RouterConfig) -> Result<RouteOutcome, RouteError> {
    let lattice_cfg = RouterConfig { core: Core::Lattice, ..cfg.clone() };
    if !cfg.topo.best_of {
        return route_own(board, cfg, &lattice_cfg);
    }
    // Never less complete than the lattice alone, never breaking a hard rule the lattice
    // keeps (the lattice fallback on top of topological copper can detour), and, equally
    // good on those, never worse by the quality cost. The pure lattice pass does not depend
    // on the topological one, so both run at once (each is a pure function of its inputs).
    let (out, lat) = rayon::join(
        || route_own(board, cfg, &lattice_cfg),
        || crate::route_passes(board, &lattice_cfg),
    );
    let (out, mut lat) = (out?, lat?);
    let own = (grade(board, &out.edit), out.stats.quality_cost_um());
    let theirs = (grade(board, &lat.edit), lat.stats.quality_cost_um());
    tracing::debug!(?own, lattice = ?theirs, lattice_kept = theirs < own, "topo best-of");
    if theirs < own {
        let mut s = out.stats.topo.unwrap_or_default();
        s.lattice_kept = true;
        lat.stats.topo = Some(s);
        return Ok(lat);
    }
    Ok(out)
}

/// The topological core alone: rounds, then the lattice fallback for the nets it leaves
/// incomplete.
#[allow(clippy::too_many_lines)]
fn route_own(
    board: &Board,
    cfg: &RouterConfig,
    lattice_cfg: &RouterConfig,
) -> Result<RouteOutcome, RouteError> {
    let t0 = Instant::now();
    let Setup { grid, pitch, vm, .. } = crate::setup(board, cfg)?;
    let layers: Vec<LayerId> = grid.layers.clone();
    let Prestage { stage, pair_tracks, pre, work, links, taken, escapes, .. } =
        crate::prestage(board, cfg, &grid, pitch, &vm, CentreSearch::Gridless);
    let mut stats = TopoStats::default();
    // Rounds: each sees the copper of the rounds before it as fixed (exact channel gaps)
    // and routes only the nets still incomplete; partial copper is kept between rounds
    // (later wires join at free pad break-outs).
    let mut cur = work.clone();
    let mut acc_tracks: Vec<Track> = Vec::new();
    let mut acc_vias: Vec<Via> = Vec::new();
    let mut taken_now = taken;
    taken_now.extend(cfg.taken_dirs.iter().copied());
    let mut nets: Option<Vec<NetId>> = cfg.nets.clone();
    let mut incomplete: Vec<NetId> = Vec::new();
    for _ in 0..cfg.topo.rounds.max(1) {
        stats.rounds += 1;
        let used_ends: Vec<Point> = acc_tracks.iter().flat_map(|t| [t.start, t.end]).collect();
        let r = round(
            &cur,
            cfg,
            &layers,
            &vm,
            nets.as_deref(),
            &taken_now,
            &escapes,
            &used_ends,
            &mut stats,
        );
        cur.tracks.extend(r.tracks.iter().map(|t| Track { origin: Origin::Existing, ..t.clone() }));
        cur.vias.extend(r.vias.iter().map(|v| Via { origin: Origin::Existing, ..v.clone() }));
        taken_now.extend(pad_axes_used(&cur, &r.tracks));
        acc_tracks.extend(r.tracks);
        acc_vias.extend(r.vias);
        incomplete = r.incomplete;
        if incomplete.is_empty() || cfg.deadline.expired() {
            break;
        }
        // A later round that realises little of its sketch will not finish the board:
        // leave the rest to the lattice instead of spending more rounds.
        if stats.rounds > 1 && r.realised * 4 < r.sketched {
            break;
        }
        nets = Some(incomplete.clone());
    }
    // A net is routed wholly by one core: nets still incomplete give up their topological
    // copper and go to the lattice fallback whole (a lattice route never joins topological
    // copper of its own net, where it could form an acute junction).
    // INV-RULE-1: so does a net whose vias here would exceed its `max_vias` (the fallback
    // routes it within the budget its other vias leave).
    let prestaged_vias = || {
        links.iter().flat_map(|l| l.vias.iter()).chain(escapes.iter().flat_map(|e| e.vias.iter()))
    };
    let kept = |n: &NetId| !incomplete.contains(n);
    let over =
        over_via_limit(&pre, prestaged_vias().chain(acc_vias.iter().filter(|v| kept(&v.net))));
    let real_tracks: Vec<Track> =
        acc_tracks.into_iter().filter(|t| kept(&t.net) && !over.contains(&t.net)).collect();
    let real_vias: Vec<Via> =
        acc_vias.into_iter().filter(|v| kept(&v.net) && !over.contains(&v.net)).collect();
    let fills = ferroute_drc::zones::fill_polys(&work);
    // The core's copper (links and escapes come with it), polished by the guarded passes.
    let mut topo_edit = BoardEdit {
        new_tracks: links
            .iter()
            .flat_map(|l| l.tracks().cloned())
            .chain(escapes.iter().flat_map(|e| e.tracks.iter().cloned()))
            .chain(real_tracks.iter().cloned())
            .collect(),
        new_vias: links
            .iter()
            .flat_map(|l| l.vias.iter().cloned())
            .chain(escapes.iter().flat_map(|e| e.vias.iter().cloned()))
            .chain(real_vias.iter().cloned())
            .collect(),
        ..BoardEdit::default()
    };
    for t in &mut topo_edit.new_tracks {
        t.origin = Origin::Routed;
    }
    for v in &mut topo_edit.new_vias {
        v.origin = Origin::Routed;
    }
    let topo_edit = crate::polish(&pre, &topo_edit, cfg, false);
    // Lattice fallback on top of the topological copper (fixed there).
    let mut base = pre.clone();
    base.tracks.extend(
        topo_edit.new_tracks.iter().map(|t| Track { origin: Origin::Existing, ..t.clone() }),
    );
    base.vias
        .extend(topo_edit.new_vias.iter().map(|v| Via { origin: Origin::Existing, ..v.clone() }));
    let open: Vec<NetId> = {
        let (poured, stitch) = crate::uncut::view(&base, cfg);
        let d = crate::island_detail(&poured, &stitch);
        let has_fill = |n: NetId| fills.iter().any(|f| f.net == n);
        base.net_ids()
            .skip(1)
            .filter(|&n| cfg.nets.as_ref().is_none_or(|v| v.contains(&n)))
            .filter(|&n| {
                d.groups[n.idx()].len() > 1
                    || (has_fill(n)
                        && d.on_plane[n.idx()].iter().any(|&b| !b)
                        && !d.groups[n.idx()].is_empty())
            })
            .collect()
    };
    // Pad axes the topological copper leaves along are taken for the fallback's stubs.
    let mut taken_dirs = cfg.taken_dirs.clone();
    taken_dirs.extend(pad_axes_used(&pre, &topo_edit.new_tracks));
    let fb = if cfg.topo.fallback && !open.is_empty() {
        let only =
            RouterConfig { escape: false, taken_dirs, nets: Some(open), ..lattice_cfg.clone() };
        Some(crate::route_passes(&base, &only)?)
    } else {
        None
    };
    let mut edit = topo_edit;
    let mut failed: Vec<NetId> = Vec::new();
    if let Some(fb) = &fb {
        edit.new_tracks.extend(fb.edit.new_tracks.iter().cloned());
        edit.new_vias.extend(fb.edit.new_vias.iter().cloned());
        edit.new_arcs.extend(fb.edit.new_arcs.iter().cloned());
        stats.fallback_nets = fb.stats.nets_routed;
        failed = fb.failed.clone();
    } else {
        failed.extend(incomplete.iter().copied());
    }
    // Coupled pairs are emitted exactly as built.
    edit.new_tracks.splice(0..0, pair_tracks.iter().cloned());
    edit.new_vias.splice(0..0, stage.vias());
    edit.new_arcs.splice(0..0, stage.arcs());
    let m = crate::measure(board, &edit);
    let board_pairs = crate::diffpair::pair_list(board);
    let pair_details = crate::diffpair::details(board, &stage);
    let after = {
        let mut b = board.clone();
        b.apply(&edit);
        b
    };
    let mut out = RouteOutcome {
        stats: RouteStats {
            pitch,
            grid: (grid.nx, grid.ny, grid.nl()),
            nets_attempted: stats.connections,
            nets_routed: stats.connections.saturating_sub(failed.len()),
            nets_failed: failed.len(),
            tracks: edit.new_tracks.len(),
            vias: edit.new_vias.len(),
            blind_vias: edit
                .new_vias
                .iter()
                .filter(|v| v.kind == ferroute_board::ViaKind::Blind)
                .count(),
            buried_vias: edit
                .new_vias
                .iter()
                .filter(|v| v.kind == ferroute_board::ViaKind::Buried)
                .count(),
            micro_vias: edit
                .new_vias
                .iter()
                .filter(|v| v.kind == ferroute_board::ViaKind::Micro)
                .count(),
            via_in_pad: m.via_in_pad,
            self_loops: m.topo.self_loops,
            self_overlaps: m.topo.self_overlaps,
            s_jogs: m.topo.s_jogs,
            right_angle_bends: m.right_angle_bends,
            near_pad_bends: m.near_pad_bends,
            slivers: m.slivers,
            via_jogs: m.via_jogs,
            plane_gap_um: m.plane_gap_um,
            wirelength_nm: edit.new_tracks.iter().map(|t| t.start.dist(t.end)).sum::<f64>(),
            escape_balls: escapes.len(),
            escape_vias: escapes.iter().map(|e| e.vias.len()).sum(),
            coupled_pairs: stage.coupled.iter().map(|c| board_pairs[c.pair].name(board)).collect(),
            uncoupled_pairs: stage
                .uncoupled
                .iter()
                .map(|(k, why)| format!("{}: {why}", board_pairs[*k].name(board)))
                .collect(),
            pair_reports: crate::diffpair::final_reports(&after, &pair_details),
            pair_details,
            accel_backend: "topo".into(),
            topo: Some(stats),
            ..RouteStats::default()
        },
        edit,
        failed,
        ..RouteOutcome::default()
    };
    out.failed.sort_unstable();
    out.failed.dedup();
    // The same coordinated neighbourhood re-routes as the lattice's result gets: a
    // neighbourhood is re-routed with the lattice (each net wholly) and kept only if no
    // quality figure gets worse and the oracle gate passes (`lns::improve`).
    let mut out = crate::lns::improve(board, lattice_cfg, out)?;
    out.timings.negotiation_ms = t0.elapsed().as_secs_f64() * 1e3;
    Ok(out)
}

/// Pad axes (`(pad, direction)`) that `tracks` leave along from pad centres of `board`.
fn pad_axes_used(board: &Board, tracks: &[Track]) -> Vec<(PadId, Dir8)> {
    let mut at: std::collections::BTreeMap<(Point, NetId), Vec<PadId>> =
        std::collections::BTreeMap::new();
    for pad in board.pad_ids() {
        at.entry((board.pad_position(pad), board.pad(pad).net)).or_default().push(pad);
    }
    let mut out = Vec::new();
    for t in tracks {
        for (c, o) in [(t.start, t.end), (t.end, t.start)] {
            let Some(d) = Dir8::from_vector(o - c) else { continue };
            for &pad in at.get(&(c, t.net)).into_iter().flatten() {
                if board.pad(pad).layers.contains(t.layer) {
                    out.push((pad, d));
                }
            }
        }
    }
    out.sort_unstable_by_key(|&(p, d)| (p, d.index()));
    out.dedup();
    out
}

/// Nets whose vias on `board` plus `new` exceed their `max_vias`.
fn over_via_limit<'a>(board: &'a Board, new: impl Iterator<Item = &'a Via>) -> BTreeSet<NetId> {
    let mut count = vec![0usize; board.nets.len()];
    for v in board.vias.iter().chain(new) {
        if let Some(c) = count.get_mut(v.net.idx()) {
            *c += 1;
        }
    }
    board
        .net_ids()
        .filter(|n| {
            board.nets[n.idx()].constraints.max_vias.is_some_and(|m| count[n.idx()] > m as usize)
        })
        .collect()
}

/// How good a routed result is, best first: missing connections, then hard rule
/// violations (lengths beyond `length_max`, via counts beyond `max_vias`; length tuning
/// cannot repair either).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct Grade {
    missing: usize,
    hard_rules: usize,
}

/// Grades `board` with `edit` applied.
fn grade(board: &Board, edit: &BoardEdit) -> Grade {
    use ferroute_drc::rules::IssueKind;
    let mut after = board.clone();
    after.apply(edit);
    let rep = ferroute_drc::check(
        &after,
        &ferroute_drc::DrcConfig {
            copper: false,
            edge: false,
            holes: false,
            keepouts: false,
            courtyards: false,
            sizes: false,
            ..ferroute_drc::DrcConfig::default()
        },
    );
    let hard_rules = ferroute_drc::rules::check_constraints(&after)
        .iter()
        .filter(|i| match i.kind {
            IssueKind::Length { actual, max, .. } => max.is_some_and(|m| actual > m),
            IssueKind::ViaCount { .. } => true,
            _ => false,
        })
        .count();
    Grade { missing: rep.connectivity.connections_missing, hard_rules }
}

#[cfg(test)]
pub(crate) mod tests;
