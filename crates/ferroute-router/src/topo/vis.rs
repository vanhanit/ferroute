// SPDX-License-Identifier: AGPL-3.0-only
//! Octilinear visibility search: gridless A* over a small vertex set.
//!
//! The vertices are corners of obstacle octagons grown by the wire's clearance (so a wire
//! bending there hugs the obstacle at exactly the required distance), plus the start and
//! goal points. A *leg* joins two vertices by the direct 0°/45°/90° segment or one of the
//! two dog-legs ([`octilinear_paths`]). The search is **lazy**: a leg is checked by the
//! caller's exact legality predicate only when its state is popped, so most of the
//! `O(V²)` candidate legs are never tested.
//!
//! * No turn sharper than 90° (at vertices and at the dog-leg bend, which is always 45°).
//! * **Tangent pruning:** a leg may arrive at an obstacle corner only along one of the two
//!   incident octagon sides (either orientation) — a taut octilinear wire bends around a
//!   corner exactly that way.
//! * Goals may demand the arrival direction and a shortest final straight run (pad axes,
//!   pair fans); a start may force the first direction.
//! * **T-attach:** a popped vertex may drop a perpendicular onto one of the net's own
//!   octilinear segments (strictly inside it), which meets it at 90° on both sides.
//!
//! Costs are integers (nm, rounded once per leg) and ties break on push order, so the
//! result is deterministic.

use crate::access::octilinear_paths;
use ferroute_geom::{Coord, Dir8, Point, Rect};
use rustc_hash::FxHashMap;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Bit mask of [`Dir8`] values.
pub type DirMask = u8;

/// Every direction.
pub const ANY: DirMask = 0xFF;

#[must_use]
pub const fn bit(d: Dir8) -> DirMask {
    1 << d.index()
}

/// Both orientations of a line direction.
#[must_use]
pub fn line(d: Dir8) -> DirMask {
    bit(d) | bit(d.opposite())
}

/// A search vertex: where it is and along which directions a leg may arrive.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Vertex {
    pub at: Point,
    pub arrive: DirMask,
}

/// A start point.
#[derive(Copy, Clone, Debug)]
pub struct Start {
    pub at: Point,
    /// Heading on arrival at `at` (the first leg may turn at most 90° from it).
    pub heading: Option<Dir8>,
    /// The first segment must continue straight along `heading`.
    pub forced: bool,
    /// Caller's tag, reported back in [`Found::start`].
    pub tag: u32,
    /// Directions a wire must not turn onto within `zone` of the start (the pad's other
    /// axes: leaving along them directly would have saved the bend).
    pub avoid: DirMask,
    pub zone: Coord,
}

/// A goal point.
#[derive(Copy, Clone, Debug)]
pub struct Goal {
    pub at: Point,
    /// Required direction of the last segment.
    pub arrive: Option<Dir8>,
    /// Shortest last segment (nm).
    pub lmin: Coord,
    pub tag: u32,
    /// Directions (pointing away from the goal) a wire must not arrive from with a bend
    /// within `zone` of the goal (the pad's other axes).
    pub avoid: DirMask,
    pub zone: Coord,
}

/// What legality is asked for.
#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Seg {
    /// A segment of a leg between vertices.
    Leg,
    /// A perpendicular drop onto own segment `k` (it may touch that segment).
    Attach(u32),
}

/// Cost parameters (nm).
#[derive(Copy, Clone, Debug)]
pub struct Costs {
    pub bend45: u64,
    pub bend90: u64,
    /// Extra for a bend right at a start that has a heading (a kink next to a pad).
    pub start_bend: u64,
    /// Sharpest turn allowed, in 45° steps (2: 90°, 1: 45° only).
    pub max_turn: u8,
    /// Dog-leg segments shorter than this (nm) are jogs and cost extra.
    pub short: u64,
}

/// Where a search ended.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Hit {
    Goal(u32),
    /// Own segment `k` at the foot point.
    Attach(u32, Point),
}

/// A found path: start point first, goal (or foot) last, merged collinear runs.
#[derive(Clone, Debug)]
pub struct Found {
    pub pts: Vec<Point>,
    pub start: u32,
    pub hit: Hit,
    pub cost: u64,
}

/// A search problem.
pub struct Query<'a> {
    pub verts: &'a [Vertex],
    pub starts: &'a [Start],
    pub goals: &'a [Goal],
    /// The net's own octilinear segments a branch may attach to perpendicularly.
    pub attach: &'a [(Point, Point)],
    /// Exact legality of a segment.
    pub ok: &'a (dyn Fn(Point, Point, Seg) -> bool + Sync),
    pub costs: Costs,
    /// Upper bound on popped states (search effort).
    pub max_pops: usize,
    /// Track width: non-adjacent parts of the path keep at least this centre-line gap.
    pub width: Coord,
}

impl std::fmt::Debug for Query<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Query")
            .field("verts", &self.verts.len())
            .field("starts", &self.starts.len())
            .field("goals", &self.goals.len())
            .finish_non_exhaustive()
    }
}

/// Octile length of a vector (rounded nm).
#[must_use]
pub fn octile(v: Point) -> u64 {
    let (ax, ay) = (v.x.unsigned_abs(), v.y.unsigned_abs());
    let (lo, hi) = (ax.min(ay), ax.max(ay));
    #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let diag = (lo as f64 * std::f64::consts::SQRT_2).round() as u64;
    hi - lo + diag
}

/// Unit grid steps along `d` that reach at least `len` nm.
pub(super) fn steps(d: Dir8, len: Coord) -> Coord {
    if d.is_diagonal() { (len * 1000).div_euclid(1414) + 1 } else { len }
}

/// `p` moved `n` unit grid steps along `d`.
pub(super) fn off(p: Point, d: Dir8, n: Coord) -> Point {
    let (dx, dy) = d.delta();
    p + Point::new(Coord::from(dx) * n, Coord::from(dy) * n)
}

/// Steps `t > 0` along `h` from `o` after which `e` lies on one octilinear line through
/// the point reached (one coordinate of the rest is zero, or both are equal in size).
fn meets(o: Point, h: Dir8, e: Point) -> impl Iterator<Item = Coord> {
    let (dx, dy) = h.delta();
    let (dx, dy) = (Coord::from(dx), Coord::from(dy));
    let (ex, ey) = (e.x - o.x, e.y - o.y);
    [(dx, ex), (dy, ey), (dx - dy, ex - ey), (dx + dy, ex + ey)]
        .into_iter()
        .filter(|&(k, v)| k != 0 && v % k == 0)
        .map(|(k, v)| v / k)
        .filter(|&t| t > 0)
}

/// Vertices on the straight break-out rays of headed starts and goals: where the no-turn
/// zone ends (the first point a wire may turn) and where the ray meets a line through
/// another end (one bend instead of two). A wire can then leave or enter a pad towards a
/// point just beside it without an obstacle corner to turn at.
fn ray_verts(q: &Query<'_>) -> Vec<Vertex> {
    let starts = q.starts.iter().filter_map(|s| s.heading.map(|h| (s.at, h, s.zone)));
    let goals = q.goals.iter().filter_map(|g| g.arrive.map(|a| (g.at, a.opposite(), g.zone)));
    let ends: Vec<Point> =
        q.starts.iter().map(|s| s.at).chain(q.goals.iter().map(|g| g.at)).collect();
    let mut out = Vec::new();
    for (o, h, zone) in starts.chain(goals) {
        let t0 = if zone > 0 { steps(h, zone) } else { 1 };
        if zone > 0 {
            out.push(Vertex { at: off(o, h, t0), arrive: ANY });
        }
        for &e in ends.iter().filter(|&&e| e != o) {
            let reach = 2 * octile(e - o);
            for t in meets(o, h, e).filter(|&t| t >= t0) {
                let at = off(o, h, t);
                if at != e && octile(at - o) <= reach {
                    out.push(Vertex { at, arrive: ANY });
                }
            }
        }
    }
    out.sort_unstable_by_key(|v| (v.at.x, v.at.y));
    out.dedup_by_key(|v| v.at);
    out
}

/// Octile lower bound from `p` to the box `r`.
fn octile_to_box(p: Point, r: Rect) -> u64 {
    let dx = (r.min.x - p.x).max(p.x - r.max.x).max(0);
    let dy = (r.min.y - p.y).max(p.y - r.max.y).max(0);
    // Lower bound: diagonal steps are rounded, so shave one nm per call.
    octile(Point::new(dx, dy)).saturating_sub(1)
}

/// Whether a bend at `at` (from `din` onto `dout`) jogs back onto a headed end's own axis
/// within that end's zone: turning onto a start's heading next to the start, or off a goal's
/// arrival direction next to the goal (`ferroute_drc::quality::near_pad_bends`).
fn pad_jog(q: &Query<'_>, (at, din, dout): (Point, Dir8, Dir8)) -> bool {
    let near = |e: Point, zone: Coord| octile(at - e) < u64::try_from(zone.max(0)).unwrap_or(0);
    let start = q
        .starts
        .iter()
        .any(|s| s.heading.is_some_and(|h| dout == h && din != h) && near(s.at, s.zone));
    let goal = q
        .goals
        .iter()
        .any(|g| g.arrive.is_some_and(|a| din == a && dout != a) && near(g.at, g.zone));
    start || goal
}

/// A path that leaves a headed start with a jog straight back onto the start's axis (an
/// offset narrower than the width has no search vertex further out: [`self_hits`] admits it
/// only against the start) is a near-pad bend. Slides the jog along the axis until both its
/// bends clear every headed end's zone, if the moved segments are legal. The length is
/// unchanged; `None` keeps the path as found.
#[must_use]
pub fn slide_start_jog(q: &Query<'_>, pts: &[Point]) -> Option<Vec<Point>> {
    let [p0, p1, p2, ..] = *pts else { return None };
    let s = q.starts.iter().find(|s| s.at == p0)?;
    let h = s.heading?;
    let d = Dir8::from_vector(p1 - p0)?;
    if d == h || Dir8::from_vector(p2 - p1)? != h || !pad_jog(q, (p1, d, h)) {
        return None;
    }
    let (hx, hy) = h.delta();
    if hx != 0 && hy != 0 {
        return None;
    }
    let (hx, hy) = (Coord::from(hx), Coord::from(hy));
    let along = |p: Point| (p.x - p0.x) * hx + (p.y - p0.y) * hy;
    let shift = s.zone - along(p1);
    if shift <= 0 || shift >= along(p2) - along(p1) {
        return None;
    }
    let v = Point::new(hx * shift, hy * shift);
    let (b1, b2) = (p0 + v, p1 + v);
    if pad_jog(q, (b1, h, d)) || pad_jog(q, (b2, d, h)) {
        return None;
    }
    if ![(p0, b1), (b1, b2), (b2, p2)].iter().all(|&(a, b)| (q.ok)(a, b, Seg::Leg)) {
        return None;
    }
    let mut out = vec![p0, b1, b2];
    out.extend_from_slice(&pts[2..]);
    Some(out)
}

fn turn_cost(c: &Costs, from: Option<Dir8>, to: Dir8) -> Option<u64> {
    match from.map(|f| f.turn(to)) {
        None | Some(0) => Some(0),
        Some(t) if t > c.max_turn => None,
        Some(1) => Some(c.bend45),
        Some(2) => Some(c.bend90),
        Some(_) => None,
    }
}

/// Perpendicular foot from `u` onto the octilinear segment `a`–`b` (strictly inside it).
#[must_use]
pub fn foot(u: Point, a: Point, b: Point) -> Option<(Point, Dir8)> {
    let d = Dir8::from_vector(b - a)?;
    let (dx, dy) = d.delta();
    let (dx, dy) = (i64::from(dx), i64::from(dy));
    // Perpendicular direction (rotate by 90°).
    let (px, py) = (-dy, dx);
    // Solve u + t·p on the line a + s·d: cross(d, u + t·p − a) = 0.
    let rel = u - a;
    let c = dx * rel.y - dy * rel.x; // cross(d, rel)
    let k = dx * py - dy * px; // cross(d, p) = dx² + dy² ∈ {1, 2}
    if c % k != 0 {
        return None;
    }
    let t = -c / k;
    if t == 0 {
        return None;
    }
    let f = Point::new(u.x + t * px, u.y + t * py);
    let along = |q: Point| (q - a).dot(Point::new(dx, dy));
    let (lo, hi) = (0, along(b));
    let s = along(f);
    if !(lo < s && s < hi) {
        return None;
    }
    let dir = Dir8::from_vector(f - u)?;
    Some((f, dir))
}

/// Does the polyline `leg` (starting at the end of `path`) come within `width` of a
/// non-adjacent segment of `path` (its copper would overlap the wire's own), or fold back?
fn self_hits(path: &[Point], leg: &[Point], width: Coord) -> bool {
    use ferroute_geom::{Segment, segment_segment_dist_lt, segments_intersect};
    let join = path[path.len() - 1];
    for (i, l) in leg.windows(2).enumerate() {
        let ls = Segment::new(l[0], l[1]);
        for (k, s) in path.windows(2).enumerate() {
            let last = k + 2 == path.len();
            if i == 0 && last {
                // The adjacent segment: only a fold back over it counts.
                let (u, v) = (s[1] - s[0], l[1] - l[0]);
                if u.cross(v) == 0 && u.dot(v) < 0 {
                    return true;
                }
                continue;
            }
            let ps = Segment::new(s[0], s[1]);
            // The segment the leg continues from touches it by construction; everything
            // else (also the one before it: a jog shorter than the width) must keep clear.
            let adjacent = i == 0 && last;
            // The segment before that: only a parallel one closer than the width is a jog
            // (a corner turning through a short step legitimately comes that close).
            if i == 0 && k + 3 == path.len() {
                let (u, v) = (s[1] - s[0], l[1] - l[0]);
                if segments_intersect(ls, ps)
                    || (u.cross(v) == 0 && segment_segment_dist_lt(ls, ps, width))
                {
                    return true;
                }
                continue;
            }
            if adjacent {
                if segments_intersect(ls, ps) && !(l[0] == join && (s[1] == join || s[0] == join)) {
                    return true;
                }
                continue;
            }
            if segments_intersect(ls, ps) || segment_segment_dist_lt(ls, ps, width) {
                return true;
            }
        }
    }
    false
}

/// Merges collinear consecutive segments and drops repeated points.
#[must_use]
pub fn merge(pts: &[Point]) -> Vec<Point> {
    let mut out: Vec<Point> = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last() == Some(&p) {
            continue;
        }
        if out.len() >= 2 {
            let (a, b) = (out[out.len() - 2], out[out.len() - 1]);
            if ferroute_geom::orient(a, b, p) == 0 && (b - a).dot(p - b) > 0 {
                out.pop();
            }
        }
        out.push(p);
    }
    out
}

#[derive(Copy, Clone)]
struct Pending {
    state: u32,
    parent: u32,
    /// Index of the leg's points in `legs`.
    leg: u32,
    g: u64,
}

const NONE: u32 = u32::MAX;
const HEADINGS: u32 = 9;
/// Nearest vertices considered as the far end of a leg from each expanded state.
const NEAREST: usize = 48;

fn hidx(h: Option<Dir8>) -> u32 {
    h.map_or(8, |d| u32::try_from(d.index()).unwrap_or(8))
}

fn hdir(i: u32) -> Option<Dir8> {
    Dir8::ALL.get(i as usize).copied()
}

/// Runs the search; `None` when no goal is reachable within `max_pops`.
#[must_use]
#[allow(clippy::too_many_lines)]
pub fn search(q: &Query<'_>) -> Option<Found> {
    if q.starts.is_empty() || (q.goals.is_empty() && q.attach.is_empty()) {
        return None;
    }
    // Node layout: verts (the caller's, then the break-out rays'), then starts, then goals.
    let verts: Vec<Vertex> = q.verts.iter().copied().chain(ray_verts(q)).collect();
    let nq = q.verts.len();
    let nv = verts.len();
    let ns = q.starts.len();
    let n = nv + ns + q.goals.len();
    let n32 = u32::try_from(n).ok()?;
    let pos = |i: usize| -> Point {
        if i < nv {
            verts[i].at
        } else if i < nv + ns {
            q.starts[i - nv].at
        } else {
            q.goals[i - nv - ns].at
        }
    };
    let goal_box = {
        let mut pts: Vec<Point> = q.goals.iter().map(|g| g.at).collect();
        pts.extend(q.attach.iter().flat_map(|&(a, b)| [a, b]));
        Rect::from_points(&pts)?
    };
    let h = |p: Point| -> u64 {
        let to_goals = q.goals.iter().map(|g| octile(g.at - p)).min().unwrap_or(u64::MAX);
        if q.attach.is_empty() { to_goals } else { to_goals.min(octile_to_box(p, goal_box)) }
    };
    // States: node * 9 + heading; attach states after them.
    let nstates = n * HEADINGS as usize;
    let mut closed = vec![false; nstates];
    let mut parent = vec![NONE; nstates];
    let mut leg_of = vec![NONE; nstates];
    let mut start_of = vec![NONE; nstates];
    let mut legs: Vec<Vec<Point>> = Vec::new();
    let mut pend: Vec<Pending> = Vec::new();
    let mut heap: BinaryHeap<Reverse<(u64, u64, u32)>> = BinaryHeap::new();
    let mut seq = 0u32;
    let mut push = |heap: &mut BinaryHeap<Reverse<(u64, u64, u32)>>,
                    pend: &mut Vec<Pending>,
                    f: u64,
                    p: Pending| {
        let id = u32::try_from(pend.len()).unwrap_or(NONE);
        pend.push(p);
        heap.push(Reverse((f, u64::from(seq), id)));
        seq = seq.wrapping_add(1);
    };
    for (k, s) in q.starts.iter().enumerate() {
        let node = u32::try_from(nv + k).ok()?;
        let state = node * HEADINGS + hidx(s.heading);
        legs.push(vec![s.at]);
        let leg = u32::try_from(legs.len() - 1).ok()?;
        push(&mut heap, &mut pend, h(s.at), Pending { state, parent: NONE, leg, g: 0 });
    }
    let mut attach_hits: Vec<(u32, Point)> = Vec::new();
    // Exact legality is the costly part and pure within a search: asked once per segment
    // (the same leg is offered again from every heading its source closes with). Looked
    // up only, never iterated.
    let mut legal: FxHashMap<(Point, Point, Seg), bool> = FxHashMap::default();
    // Candidate targets depend on the node's position only, not on its heading.
    let mut cands: Vec<Option<Vec<usize>>> = vec![None; nv + ns];
    let mut pops = 0usize;
    while let Some(Reverse((_, _, id))) = heap.pop() {
        pops += 1;
        if pops > q.max_pops {
            return None;
        }
        let p = pend[id as usize];
        let is_attach = p.state >= n32 * HEADINGS;
        if !is_attach && closed[p.state as usize] {
            continue;
        }
        // Lazy legality of the leg that reaches this state.
        let leg = &legs[p.leg as usize];
        if p.parent != NONE {
            let kind = if is_attach {
                Seg::Attach(attach_hits[(p.state - n32 * HEADINGS) as usize].0)
            } else {
                Seg::Leg
            };
            if !leg.windows(2).all(|w| {
                *legal.entry((w[0], w[1], kind)).or_insert_with(|| (q.ok)(w[0], w[1], kind))
            }) {
                continue;
            }
            // A wire never crosses or touches itself: the leg against the path behind it
            // (the segment it continues from may share its end point).
            let mut behind: Vec<Point> = Vec::new();
            let mut s = p.parent;
            while s != NONE {
                let l = &legs[leg_of[s as usize] as usize];
                behind.splice(0..0, l.iter().copied());
                s = parent[s as usize];
            }
            let behind = merge(&behind);
            if behind.len() >= 2 && self_hits(&behind, leg, q.width) {
                continue;
            }
        }
        if is_attach {
            let (k, f) = attach_hits[(p.state - n32 * HEADINGS) as usize];
            let mut pts = leg.clone();
            let mut s = p.parent;
            let mut tag = NONE;
            while s != NONE {
                let l = &legs[leg_of[s as usize] as usize];
                pts.splice(0..1, l.iter().copied());
                tag = start_of[s as usize];
                s = parent[s as usize];
            }
            return Some(Found { pts: merge(&pts), start: tag, hit: Hit::Attach(k, f), cost: p.g });
        }
        let st = p.state as usize;
        closed[st] = true;
        parent[st] = p.parent;
        leg_of[st] = p.leg;
        let node = (p.state / HEADINGS) as usize;
        start_of[st] =
            if p.parent == NONE { q.starts[node - nv].tag } else { start_of[p.parent as usize] };
        let heading = hdir(p.state % HEADINGS);
        let u = pos(node);
        if node >= nv + ns {
            // A goal (arrival constraints were checked when the leg was pushed).
            let gi = node - nv - ns;
            let mut pts = vec![u];
            let mut s = p.state;
            while s != NONE {
                let l = &legs[leg_of[s as usize] as usize];
                pts.splice(0..1, l.iter().copied());
                s = parent[s as usize];
            }
            return Some(Found {
                pts: merge(&pts),
                start: start_of[st],
                hit: Hit::Goal(q.goals[gi].tag),
                cost: p.g,
            });
        }
        let start = (node >= nv).then(|| &q.starts[node - nv]);
        let extra_first = |d: Dir8| -> Option<u64> {
            match start {
                Some(s) if s.forced && Some(d) != s.heading => None,
                Some(s) if s.heading.is_some_and(|h0| h0 != d) => {
                    Some(turn_cost(&q.costs, heading, d)? + q.costs.start_bend)
                }
                _ => turn_cost(&q.costs, heading, d),
            }
        };
        // Perpendicular drops onto own segments.
        for (k, &(a, b)) in q.attach.iter().enumerate() {
            let Some((f, d)) = foot(u, a, b) else { continue };
            // A foot closer than a width to an end of the segment would lay the drop's
            // copper over the piece that continues from that end.
            let near = u64::try_from(q.width.max(0)).unwrap_or(0);
            if octile(f - a) < near || octile(f - b) < near {
                continue;
            }
            let Some(tc) = extra_first(d) else { continue };
            let g = p.g + octile(f - u) + tc;
            legs.push(vec![u, f]);
            let leg = u32::try_from(legs.len() - 1).ok()?;
            attach_hits.push((u32::try_from(k).ok()?, f));
            let state = n32 * HEADINGS + u32::try_from(attach_hits.len() - 1).ok()?;
            push(&mut heap, &mut pend, g, Pending { state, parent: p.state, leg, g });
        }
        // Candidate targets: the nearest vertices (most long legs are blocked in dense
        // regions and would only be popped to be rejected) plus every goal.
        let cand = cands[node].get_or_insert_with(|| {
            let mut cand: Vec<(u64, usize)> = (0..nq)
                .filter(|&v| v != node && pos(v) != u)
                .map(|v| (octile(pos(v) - u), v))
                .collect();
            if cand.len() > NEAREST {
                cand.select_nth_unstable(NEAREST);
                cand.truncate(NEAREST);
            }
            // The break-out ray vertices are few and belong to the ends: always candidates.
            cand.extend((nq..nv).filter(|&v| v != node && pos(v) != u).map(|v| (0, v)));
            cand.extend((nv + ns..n).map(|v| (0, v)));
            cand.sort_unstable();
            cand.into_iter().map(|(_, v)| v).collect()
        });
        for &v in cand.iter() {
            let w = pos(v);
            if w == u {
                continue;
            }
            let goal = (v >= nv + ns).then(|| &q.goals[v - nv - ns]);
            for path in octilinear_paths(u, w) {
                let dirs: Vec<Dir8> =
                    path.windows(2).filter_map(|s| Dir8::from_vector(s[1] - s[0])).collect();
                if dirs.len() + 1 != path.len() {
                    continue;
                }
                let Some(mut cost) = extra_first(dirs[0]) else { continue };
                if dirs.len() == 2 {
                    cost += q.costs.bend45;
                    // A dog-leg with a stub of a segment is a jog: price it like two bends.
                    if path.windows(2).any(|w| octile(w[1] - w[0]) < q.costs.short) {
                        cost += 2 * q.costs.bend45;
                    }
                }
                let last = dirs[dirs.len() - 1];
                if v < nv && verts[v].arrive & bit(last) == 0 {
                    continue;
                }
                // No avoidable bend next to a pad: leaving the start, a turn onto another of
                // its axes within the zone (at the start or at the dog-leg's bend).
                if let Some(s) = start {
                    let near = |len: u64| len < u64::try_from(s.zone.max(0)).unwrap_or(0);
                    if s.heading.is_some_and(|h| h != dirs[0]) && s.avoid & bit(dirs[0]) != 0 {
                        continue;
                    }
                    if dirs.len() == 2
                        && near(octile(path[1] - path[0]))
                        && s.avoid & bit(dirs[1]) != 0
                    {
                        continue;
                    }
                }
                if let Some(gl) = goal
                    && dirs.len() == 2
                    && octile(path[2] - path[1]) < u64::try_from(gl.zone.max(0)).unwrap_or(0)
                    && gl.avoid & bit(dirs[0].opposite()) != 0
                {
                    continue;
                }
                if let Some(gl) = goal {
                    let tail = path[path.len() - 1] - path[path.len() - 2];
                    if gl.arrive.is_some_and(|a| a != last)
                        || u64::try_from(gl.lmin.max(0)).unwrap_or(0) > octile(tail)
                    {
                        continue;
                    }
                }
                let state = u32::try_from(v).ok()? * HEADINGS + hidx(Some(last));
                if closed[state as usize] {
                    continue;
                }
                let len: u64 = path.windows(2).map(|s| octile(s[1] - s[0])).sum();
                let g = p.g + len + cost;
                legs.push(path);
                let leg = u32::try_from(legs.len() - 1).ok()?;
                push(&mut heap, &mut pend, g + h(w), Pending { state, parent: p.state, leg, g });
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    const COSTS: Costs =
        Costs { bend45: 100, bend90: 400, start_bend: 1_000, max_turn: 2, short: 0 };

    fn free(_: Point, _: Point, _: Seg) -> bool {
        true
    }

    #[test]
    fn straight_line_when_free() {
        let starts = [Start {
            at: Point::new(0, 0),
            heading: Some(Dir8::E),
            forced: false,
            tag: 7,
            avoid: 0,
            zone: 0,
        }];
        let goals = [Goal {
            at: Point::new(10_000, 0),
            arrive: Some(Dir8::E),
            lmin: 0,
            tag: 3,
            avoid: 0,
            zone: 0,
        }];
        let q = Query {
            verts: &[],
            starts: &starts,
            goals: &goals,
            attach: &[],
            ok: &free,
            costs: COSTS,
            max_pops: 1000,
            width: 0,
        };
        let f = search(&q).expect("found");
        assert_eq!(f.pts, vec![Point::new(0, 0), Point::new(10_000, 0)]);
        assert_eq!((f.start, f.hit, f.cost), (7, Hit::Goal(3), 10_000));
    }

    /// A break-out may not turn within its zone; a goal just beside the pad, off every
    /// line through the break-out, is still reached: straight to the end of the zone,
    /// then on (no obstacle vertex needed).
    #[test]
    fn leaves_a_break_out_straight_then_turns_to_a_point_beside_it() {
        let zone = 200_000;
        let starts = [Start {
            at: Point::new(0, 0),
            heading: Some(Dir8::S),
            forced: false,
            tag: 0,
            avoid: ANY & !bit(Dir8::S),
            zone,
        }];
        for goal in [Point::new(625_000, 250_000), Point::new(4_092, 622_039)] {
            let goals = [Goal { at: goal, arrive: None, lmin: 0, tag: 0, avoid: 0, zone: 0 }];
            let q = Query {
                verts: &[],
                starts: &starts,
                goals: &goals,
                attach: &[],
                ok: &free,
                costs: COSTS,
                max_pops: 1000,
                width: 0,
            };
            let f = search(&q).unwrap_or_else(|| panic!("no path to {goal:?}"));
            assert_eq!(f.pts.last(), Some(&goal));
            assert!(f.pts.windows(2).all(|s| (s[1] - s[0]).is_octilinear()), "{:?}", f.pts);
            assert_eq!(f.pts[1].x, 0, "first segment straight out: {:?}", f.pts);
            assert!(f.pts[1].y >= zone, "no turn inside the zone: {:?}", f.pts);
        }
    }

    /// A headed goal is entered along its axis after its zone, from a start beside it.
    #[test]
    fn enters_a_headed_goal_along_its_axis_from_beside_it() {
        let zone = 200_000;
        let starts = [Start {
            at: Point::new(625_000, 250_000),
            heading: None,
            forced: false,
            tag: 0,
            avoid: 0,
            zone: 0,
        }];
        let goals = [Goal {
            at: Point::new(0, 0),
            arrive: Some(Dir8::N),
            lmin: 0,
            tag: 0,
            avoid: ANY & !bit(Dir8::S),
            zone,
        }];
        let q = Query {
            verts: &[],
            starts: &starts,
            goals: &goals,
            attach: &[],
            ok: &free,
            costs: COSTS,
            max_pops: 1000,
            width: 0,
        };
        let f = search(&q).expect("path into the headed goal");
        let n = f.pts.len();
        assert!(n >= 3, "{:?}", f.pts);
        assert_eq!(f.pts[n - 2].x, 0, "last segment along the axis: {:?}", f.pts);
        assert!(f.pts[n - 2].y >= zone, "no turn inside the goal zone: {:?}", f.pts);
    }

    /// Legality is exact and costly: a search asks it at most once per segment, however
    /// many headings or parents offer the same leg (an unreachable goal makes the search
    /// pop every state).
    #[test]
    fn asks_the_legality_of_each_segment_once() {
        let asked = std::sync::Mutex::new(std::collections::BTreeMap::new());
        // A closed box around the goal: nothing reaches it.
        let boxed = |a: Point, b: Point, s: Seg| {
            *asked.lock().expect("lock").entry((a.x, a.y, b.x, b.y, s)).or_insert(0u32) += 1;
            let (lo, hi) = (Point::new(7_500, -1_500), Point::new(10_500, 1_500));
            let corners = [lo, Point::new(hi.x, lo.y), hi, Point::new(lo.x, hi.y), lo];
            !corners.windows(2).any(|w| {
                ferroute_geom::segments_intersect(
                    ferroute_geom::Segment::new(a, b),
                    ferroute_geom::Segment::new(w[0], w[1]),
                )
            })
        };
        let verts: Vec<Vertex> = (0..6)
            .flat_map(|i| (0..6).map(move |j| (i, j)))
            .map(|(i, j)| Vertex { at: Point::new(i * 2_000, j * 2_000 - 5_000), arrive: ANY })
            .collect();
        let starts = [Start {
            at: Point::new(0, 0),
            heading: None,
            forced: false,
            tag: 0,
            avoid: 0,
            zone: 0,
        }];
        let goals =
            [Goal { at: Point::new(9_000, 0), arrive: None, lmin: 0, tag: 0, avoid: 0, zone: 0 }];
        let q = Query {
            verts: &verts,
            starts: &starts,
            goals: &goals,
            attach: &[],
            ok: &boxed,
            costs: COSTS,
            max_pops: 100_000,
            width: 0,
        };
        assert!(search(&q).is_none());
        let asked = asked.into_inner().expect("lock");
        let most = asked.values().copied().max().unwrap_or(0);
        assert_eq!(most, 1, "{} segments, one asked {most} times", asked.len());
    }

    #[test]
    fn wraps_an_obstacle_corner() {
        // A wall x = 5000, y ∈ [-3000, 3000] blocks the straight line; a corner vertex at
        // its top lets the path bend around it.
        let wall = |a: Point, b: Point, _: Seg| {
            !ferroute_geom::segments_intersect(
                ferroute_geom::Segment::new(a, b),
                ferroute_geom::Segment::new(Point::new(5_000, -2_999), Point::new(5_000, 2_999)),
            )
        };
        let verts = [Vertex { at: Point::new(5_000, -3_000), arrive: ANY }];
        let starts = [Start {
            at: Point::new(0, 0),
            heading: None,
            forced: false,
            tag: 0,
            avoid: 0,
            zone: 0,
        }];
        let goals =
            [Goal { at: Point::new(10_000, 0), arrive: None, lmin: 0, tag: 0, avoid: 0, zone: 0 }];
        let q = Query {
            verts: &verts,
            starts: &starts,
            goals: &goals,
            attach: &[],
            ok: &wall,
            costs: COSTS,
            max_pops: 10_000,
            width: 0,
        };
        let f = search(&q).expect("found");
        // Taut: 45° up to the corner's row, along it past the corner, 45° down.
        assert_eq!(
            f.pts,
            vec![
                Point::new(0, 0),
                Point::new(3_000, -3_000),
                Point::new(7_000, -3_000),
                Point::new(10_000, 0)
            ]
        );
        for w in f.pts.windows(2) {
            assert!((w[1] - w[0]).is_octilinear() && wall(w[0], w[1], Seg::Leg));
        }
    }

    #[test]
    fn perpendicular_attach() {
        let starts = [Start {
            at: Point::new(0, 5_000),
            heading: Some(Dir8::N),
            forced: false,
            tag: 0,
            avoid: 0,
            zone: 0,
        }];
        let attach = [(Point::new(-10_000, 0), Point::new(10_000, 0))];
        let q = Query {
            verts: &[],
            starts: &starts,
            goals: &[],
            attach: &attach,
            ok: &free,
            costs: COSTS,
            max_pops: 1000,
            width: 0,
        };
        let f = search(&q).expect("found");
        assert_eq!(f.hit, Hit::Attach(0, Point::new(0, 0)));
        assert_eq!(f.pts, vec![Point::new(0, 5_000), Point::new(0, 0)]);
        // Diagonal segment: the foot needs even parity.
        assert_eq!(
            foot(Point::new(0, 10), Point::new(-100, -100), Point::new(100, 100)),
            Some((Point::new(5, 5), Dir8::from_vector(Point::new(1, -1)).unwrap_or(Dir8::E)))
        );
        assert_eq!(foot(Point::new(0, 9), Point::new(-100, -100), Point::new(100, 100)), None);
    }

    /// A T-foot closer than a trace width to the end of the segment it lands on would put
    /// its copper over the piece that continues from that end: the wire drops elsewhere.
    #[test]
    fn a_perpendicular_attach_keeps_a_width_from_the_segment_ends() {
        let starts = [Start {
            at: Point::new(9_600, 5_000),
            heading: Some(Dir8::N),
            forced: false,
            tag: 0,
            avoid: 0,
            zone: 0,
        }];
        let verts = [Vertex { at: Point::new(8_000, 3_000), arrive: ANY }];
        let attach = [(Point::new(-10_000, 0), Point::new(10_000, 0))];
        let q = Query {
            verts: &verts,
            starts: &starts,
            goals: &[],
            attach: &attach,
            ok: &free,
            costs: COSTS,
            max_pops: 1000,
            width: 1_000,
        };
        let f = search(&q).expect("found");
        assert_eq!(f.hit, Hit::Attach(0, Point::new(8_000, 0)));
    }

    #[test]
    fn arrival_direction_and_lmin_are_honoured() {
        let starts = [Start {
            at: Point::new(0, 0),
            heading: Some(Dir8::E),
            forced: true,
            tag: 0,
            avoid: 0,
            zone: 0,
        }];
        let goals = [Goal {
            at: Point::new(10_000, 4_000),
            arrive: Some(Dir8::E),
            lmin: 3_000,
            tag: 0,
            avoid: 0,
            zone: 0,
        }];
        let verts: Vec<Vertex> = (0..20)
            .flat_map(|i| {
                (0..10).map(move |j| Vertex { at: Point::new(i * 1_000, j * 1_000), arrive: ANY })
            })
            .collect();
        let q = Query {
            verts: &verts,
            starts: &starts,
            goals: &goals,
            attach: &[],
            ok: &free,
            costs: COSTS,
            max_pops: 100_000,
            width: 0,
        };
        let f = search(&q).expect("found");
        let n = f.pts.len();
        assert_eq!(f.pts[n - 1].y, f.pts[n - 2].y);
        assert!(f.pts[n - 1].x - f.pts[n - 2].x >= 3_000);
        assert_eq!(f.pts[1].y, 0, "forced first direction: {:?}", f.pts);
    }
}
