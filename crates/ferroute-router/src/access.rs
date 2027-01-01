// SPDX-License-Identifier: AGPL-3.0-only
//! Pin access: which lattice nodes connect a pad to the routing graph.
//!
//! * **Interior terminals** — lattice nodes lying inside the pad copper on one of its
//!   layers. A track ending there overlaps the pad, so it is connected.
//! * **Stub terminals** — for small or off-grid pads with no interior node, a short
//!   straight stub from the pad centre to a nearby legal node. The stub is checked
//!   exactly against fixed obstacles, and it *reserves* the lattice nodes that other nets'
//!   lattice copper must keep off so as not to violate clearance with it (see [`Stub`]).

use crate::grid::{Grid, NodeIdx};
use crate::legality::{ClassGeom, ClassLegality, Obstacles, allows};
use crate::plan::{ClassPlan, Plan};
use crate::ring::{around, guard};
use ferroute_board::constraints::{is_beside_pad, neck_width};
use ferroute_board::{Board, LayerId, LayerSet, NetId, PadId};
use ferroute_drc::quality::is_sliver;
use ferroute_geom::{
    Coord, Dir8, Hull, Point, Rect, Segment, point_segment_dist_lt, segment_segment_dist_lt,
};
use std::collections::BTreeSet;

/// How a stub enters its pad, from the way a pad should be entered to the last resort.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Entry {
    /// Along an axis through the centre.
    Middle,
    /// Beside the middle of a side, running on to the centre inside the pad.
    BesideTheMiddle,
    /// Not to the centre: the trace ends elsewhere inside the pad.
    OffTheCentre,
}

impl Entry {
    /// Its price in kink penalties: a detour is better.
    #[must_use]
    pub const fn factor(self) -> f32 {
        match self {
            Self::Middle => 0.0,
            Self::BesideTheMiddle => 3.0,
            Self::OffTheCentre => 6.0,
        }
    }
}

/// A pad-centre → lattice-node stub.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Stub {
    /// Octilinear polyline from the pad centre (first; [`Entry::OffTheCentre`]: a point inside
    /// the pad) to the lattice node (last); every segment is 0°, 45° or 90°. Intermediate bend points may lie off the lattice.
    pub path: Vec<Point>,
    pub layer: LayerId,
    /// Lattice nodes other nets' traces must keep off: none of their steps between two other
    /// nodes comes too close to the stub.
    pub reserved: Vec<NodeIdx>,
    /// Nodes where a via of another net would be too close.
    pub via_reserved: Vec<NodeIdx>,
    /// Per group of [`Plan::apart`] its net is in: the nodes it reserves against the other side.
    pub apart: Vec<(usize, Vec<NodeIdx>)>,
    /// The lattice node the stub connects to (its terminal).
    pub node: NodeIdx,
    pub net: NetId,
    /// Track half-width of the stub copper, and its net class.
    pub radius: Coord,
    pub class: usize,
    /// Pad the stub serves and its entry direction (first leg, centre → outside).
    pub pad: PadId,
    pub dir: Dir8,
    /// Lattice nodes / edges whose copper would overlap this stub's outside copper (its
    /// own terminal node excluded). The stub's *own net* must keep its lattice paths off
    /// them, so routes never run over or cross a break-out.
    pub keepout_nodes: Vec<NodeIdx>,
    pub keepout_edges: Vec<(NodeIdx, NodeIdx)>,
    /// Bend between the two legs in 45° steps (0 for a straight stub).
    pub bend: u8,
    /// `true` when the outward leg is shorter than one lattice pitch (a visible kink
    /// next to the pad). Such stubs are a last resort: the search charges a penalty.
    pub kink: bool,
    /// Radius of the through via placed at the pad centre `path[0]` (via-in-pad stubs; the
    /// stub track then runs on a layer the pad is not on); `0` for an ordinary stub.
    pub via_radius: Coord,
    /// The stub starts on a trace of the net that is on the board already (`path[0]` lies on
    /// its centre-line) instead of at a pad; `pad` is then a pad that trace reaches.
    pub tap: bool,
    pub entry: Entry,
    /// A via inside a pad that must be filled and capped ([`Costs::pad_via`]).
    ///
    /// [`Costs::pad_via`]: crate::search::Costs::pad_via
    pub capped: bool,
    /// Width of a break-out narrower than its net's traces ([`neck_terminals`]).
    pub neck: Option<Coord>,
}

impl Stub {
    /// `true` for a via-in-pad break-out.
    #[must_use]
    pub const fn is_via(&self) -> bool {
        self.via_radius > 0
    }
}

/// A lattice entry point of a pad.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Terminal {
    pub node: NodeIdx,
    pub stub: Option<u32>,
    /// Heading from the lattice node into the stub (towards the pad). The route should
    /// arrive with this heading so it runs straight into the stub without a kink.
    pub heading: Option<Dir8>,
}

/// Most break-outs kept per pad and layer: a through-hole pad is entered on any of them.
const MAX_STUBS: usize = 12;
/// Per layer and entry direction: best clean break-outs, plus one kinked fallback.
const MAX_PER_DIR: usize = 2;
const MAX_KINK_PER_DIR: usize = 1;

/// Allowed entry/exit directions of a pad (see [`Board::pad_entry_dirs`]).
#[must_use]
pub fn entry_dirs(board: &Board, pad: PadId) -> Vec<(i64, i64)> {
    board.pad_entry_dirs(pad)
}

/// Smallest `k ≥ 0` such that `pred(k)` is false, assuming `pred` is monotone
/// (true … true false … false) on `[0, hi]`; `hi + 1` if never false.
fn first_false(hi: i64, pred: impl Fn(i64) -> bool) -> i64 {
    if !pred(0) {
        return 0;
    }
    let (mut lo, mut hi) = (0i64, hi);
    if pred(hi) {
        return hi + 1;
    }
    while hi - lo > 1 {
        let mid = lo + (hi - lo) / 2;
        if pred(mid) { lo = mid } else { hi = mid }
    }
    hi
}

/// Computes the terminals of `pad` for `net` routed with class plan `cp`.
///
/// Every terminal carries a stub `centre → m (→ q)`: the first segment leaves the pad
/// centre along an [`entry_dirs`] direction and crosses the pad edge there (through the
/// side midpoint for rectangular shapes); the bend `m` lies at or beyond the pad edge and
/// may be off the lattice; the optional second segment is 0°/45°/90° and points away from
/// the pad to the lattice node `q`. Stubs are checked exactly; only their copper outside
/// the pad reserves lattice nodes. With
/// `last_resorts` (side entries, ends off the centre) [`beside_the_middle`] adds more.
#[allow(clippy::too_many_arguments)]
pub fn pad_terminals(
    board: &Board,
    grid: &Grid,
    obs: &Obstacles,
    leg: &ClassLegality,
    cp: &ClassPlan,
    plan: &Plan,
    net: NetId,
    pad: PadId,
    last_resorts: (bool, bool),
    stubs: &mut Vec<Stub>,
) -> Vec<Terminal> {
    let p = board.pad(pad);
    let hull = board.pad_hull(pad);
    let c = board.pad_position(pad);
    let r = cp.geom.track_radius;
    let layers: Vec<u32> = on_layers(grid, cp, p.layers).collect();
    let dirs = entry_dirs(board, pad);
    let inside = |q: Point| hull.clearance_violated(&Hull::disk(q, 0), 0);
    let bb = hull.bbox();
    let span = bb.width().max(bb.height()) + 1;
    // Per direction: first step index outside the pad, and last index whose track disk
    // is still contained in the pad copper (-1 if even the centre is not).
    let k_edge: Vec<i64> = dirs
        .iter()
        .map(|&(ux, uy)| first_false(span, |k| inside(c + Point::new(k * ux, k * uy))))
        .collect();
    let k_in: Vec<i64> = dirs
        .iter()
        .map(|&(ux, uy)| {
            first_false(span, |k| contains_eroded(&hull, c + Point::new(k * ux, k * uy), r)) - 1
        })
        .collect();
    let hole = obs.rules.hole_clearance;
    // (length, segments, dir index, node, layer, path)
    // (kink, length, bend, direction index, node, grid layer, polyline)
    type Cand = (bool, u64, u8, usize, NodeIdx, u32, Vec<Point>, bool);
    let mut cands: Vec<Cand> = Vec::new();
    let Some((i0, j0, i1, j1)) = grid.index_range(bb.inflate(3 * grid.pitch)) else {
        return Vec::new();
    };
    for &l in &layers {
        let layer = grid.layers[l as usize];
        for j in j0..=j1 {
            for i in i0..=i1 {
                let n = grid.idx(i, j, l);
                let q = grid.pos_ij(i, j);
                if !allows(leg.node[n as usize], net) || inside(q) {
                    continue;
                }
                let (a, b) = (q.x - c.x, q.y - c.y);
                for (di, &(ux, uy)) in dirs.iter().enumerate() {
                    // Break-out point m = c + k·u such that q − m is 0°/45°/90°.
                    let mut ks: Vec<i64> = Vec::new();
                    let mut push = |num: i64, den: i64| {
                        if den != 0 && num % den == 0 {
                            ks.push(num / den);
                        }
                    };
                    push(a, ux);
                    push(b, uy);
                    push(a - b, ux - uy);
                    push(a + b, ux + uy);
                    ks.sort_unstable();
                    ks.dedup();
                    for k in ks {
                        if k < k_edge[di] {
                            continue;
                        }
                        let m = c + Point::new(k * ux, k * uy);
                        let v = q - m;
                        if !v.is_octilinear() {
                            continue;
                        }
                        // Must leave the pad: second leg points strictly outward.
                        if m != q && v.x * ux + v.y * uy <= 0 {
                            continue;
                        }
                        let path = if m == q { vec![c, q] } else { vec![c, m, q] };
                        let ok = path.windows(2).all(|w| {
                            allows(
                                obs.classify_track(&Hull::capsule(w[0], w[1], r), layer, &cp.geom),
                                net,
                            )
                        });
                        if ok {
                            let (bend, kink) = stub_shape(&path, grid.pitch);
                            // A post-bend leg running alongside its own pad leaves a
                            // narrow sliver of laminate between them.
                            let sliver = path.len() == 3
                                && is_sliver(
                                    &Hull::capsule(path[1], path[2], r),
                                    &hull,
                                    cp.geom.clearance,
                                );
                            cands.push((kink, path_len(&path), bend, di, n, l, path, sliver));
                        }
                    }
                }
            }
        }
    }
    // On each layer, drop sliver-forming variants when another variant exists; else keep them
    // as kinks.
    let clean: BTreeSet<u32> = cands.iter().filter(|x| !x.7).map(|x| x.5).collect();
    cands.retain(|x| !x.7 || !clean.contains(&x.5));
    for x in &mut cands {
        x.0 |= x.7;
    }
    cands.sort_by_key(|x| (x.0, x.1, x.2, x.3, x.4));
    let mut kept = vec![0usize; grid.nl() as usize];
    // Clean and kinked ones per layer and direction.
    let mut per_dir = vec![[0usize; 2]; kept.len() * dirs.len()];
    let mut out = Vec::new();
    for (kink, _, bend, di, n, l, path, _) in cands {
        let on = l as usize;
        let same = &mut per_dir[on * dirs.len() + di][usize::from(kink)];
        if kept[on] >= MAX_STUBS
            || *same >= if kink { MAX_KINK_PER_DIR } else { MAX_PER_DIR }
            || out.iter().any(|t: &Terminal| t.node == n)
        {
            continue;
        }
        *same += 1;
        kept[on] += 1;
        // Reserve the lattice only around copper outside the pad: the portion of the
        // first leg up to k_in is contained in the pad copper (adds nothing).
        let (ux, uy) = dirs[di];
        let start = if k_in[di] >= 0 { c + Point::new(k_in[di] * ux, k_in[di] * uy) } else { c };
        let mut segs = vec![Segment::new(start, path[1])];
        if path.len() == 3 {
            segs.push(Segment::new(path[1], path[2]));
        }
        let Reserved { tracks: reserved, vias: via_reserved, apart } =
            reserve_round(plan, cp, |o| ring(grid, l, &segs, stub_reach(plan, cp, o, hole)));
        let id = u32::try_from(stubs.len()).unwrap_or(u32::MAX);
        let (keepout_nodes, keepout_edges) = stub_keepout(grid, l, n, &segs, r);
        stubs.push(Stub {
            path,
            layer: grid.layers[l as usize],
            reserved,
            via_reserved,
            keepout_nodes,
            keepout_edges,
            bend,
            kink,
            via_radius: 0,
            tap: false,
            entry: Entry::Middle,
            capped: false,
            neck: None,
            node: n,
            net,
            radius: r,
            class: usize::from(cp.geom.class),
            apart,
            pad,
            dir: Dir8::from_delta(dirs[di].0, dirs[di].1).unwrap_or(Dir8::E),
        });
        let heading = Dir8::from_vector(
            stubs[id as usize].path[stubs[id as usize].path.len() - 2] - grid.pos(n),
        );
        out.push(Terminal { node: n, stub: Some(id), heading });
    }
    let (side_entries, off_centre) = last_resorts;
    for (wanted, entry) in
        [(side_entries, Entry::BesideTheMiddle), (off_centre, Entry::OffTheCentre)]
    {
        if wanted {
            beside_the_middle(board, grid, obs, leg, cp, plan, net, pad, entry, stubs, &mut out);
        }
    }
    out
}

/// Indices of the lattice layers in `layers` on which the trace has the width of `cp`.
fn on_layers<'a>(
    grid: &'a Grid,
    cp: &ClassPlan,
    layers: LayerSet,
) -> impl Iterator<Item = u32> + use<'a> {
    let on = LayerSet(layers.0 & cp.geom.on.0);
    (0..grid.nl()).filter(move |&g| on.contains(grid.layers[g as usize]))
}

/// Whether not even the spot at the centre of `pad` is legal for a trace as wide as its net's.
fn is_too_tight(
    board: &Board,
    grid: &Grid,
    obs: &Obstacles,
    cp: &ClassPlan,
    net: NetId,
    pad: PadId,
) -> bool {
    let dot = Hull::disk(board.pad_position(pad), cp.geom.track_radius);
    let on = LayerSet(board.pad(pad).layers.0 & cp.geom.on.0);
    grid.layers
        .iter()
        .filter(|&&l| on.contains(l))
        .all(|&l| !allows(obs.classify_track(&dot, l, &cp.geom), net))
}

/// The width at which traces from `pad` and from the pins beside it on its part run side by
/// side with their clearance, all of them alike.
fn width_beside_pins(board: &Board, pad: PadId, net: NetId) -> Coord {
    let (at, on) = (board.pad_position(pad), board.pad(pad).layers);
    let pins = &board.footprint(board.pad(pad).footprint).pads;
    let other = |p: &&PadId| {
        let q = board.pad(**p);
        q.net != net && q.net != NetId::NONE && q.layers.intersects(on)
    };
    pins.iter()
        .filter(other)
        .map(|&p| {
            let apart = (board.pad_position(p) - at).norm2().isqrt();
            Coord::try_from(apart).unwrap_or(Coord::MAX)
                - board.clearance_between(net, board.pad(p).net)
        })
        .min()
        .unwrap_or(Coord::MAX)
}

/// Break-outs of `pad` that are narrower than the net's traces, besides the `wide` ones it
/// has: where the full width does not fit between the pads beside it, where traces from
/// neighbouring pins do not fit side by side, or (`last_resort`) where no other break-out has
/// room. They are as wide as fits and at least
/// [`ferroute_board::constraints::neck_width`], stay beside the pad, and end on a lattice
/// node where the full width is legal: the rest of the trace has it.
#[allow(clippy::too_many_arguments)]
pub fn neck_terminals(
    board: &Board,
    grid: &Grid,
    obs: &Obstacles,
    leg: &ClassLegality,
    cp: &ClassPlan,
    plan: &Plan,
    net: NetId,
    pad: PadId,
    (wide, last_resort): (bool, bool),
    stubs: &mut Vec<Stub>,
) -> Vec<Terminal> {
    /// Widths are multiples of this (nm).
    const STEP: Coord = 10_000;
    let Some(least) = neck_width(board, net).filter(|&w| w < cp.geom.track_width) else {
        return Vec::new();
    };
    let of_width = |w: Coord| {
        let geom = ClassGeom { track_width: w, track_radius: (w + 1) / 2, ..cp.geom };
        ClassPlan { geom, ..cp.clone() }
    };
    let tight = is_too_tight(board, grid, obs, cp, net, pad);
    let beside = width_beside_pins(board, pad, net) / STEP * STEP;
    let crowded = beside < cp.geom.track_width;
    if !tight && !crowded && (wide || !last_resort) {
        return Vec::new();
    }
    // Widest first.
    let width = |k: i64| ((least / STEP + k) * STEP).max(least);
    let fits = |k: i64| !is_too_tight(board, grid, obs, &of_width(width(k)), net, pad);
    let most = (cp.geom.track_width - 1) / STEP - least / STEP;
    let alone = width((first_false(most, fits) - 1).max(0));
    let mut widths = vec![if crowded { alone.min(beside).max(least) } else { alone }, least];
    widths.dedup();
    for w in widths {
        let first = stubs.len();
        let narrow = of_width(w);
        let last = (last_resort, false);
        let mut out = pad_terminals(board, grid, obs, leg, &narrow, plan, net, pad, last, stubs);
        out.retain(|t| {
            t.stub.is_some_and(|s| {
                let path = &stubs[s as usize].path;
                path.windows(2).all(|p| is_beside_pad(board, pad, p[0], p[1]))
            })
        });
        for s in &mut stubs[first..] {
            s.neck = Some(w);
            // The lattice traces it keeps away are of the full width.
            let l = grid.coords(s.node).2;
            let segs: Vec<Segment> = s.path.windows(2).map(|p| Segment::new(p[0], p[1])).collect();
            let r = (narrow.geom.track_radius + cp.geom.track_radius + 1) / 2;
            (s.keepout_nodes, s.keepout_edges) = stub_keepout(grid, l, s.node, &segs, r);
        }
        if !out.is_empty() {
            return out;
        }
    }
    Vec::new()
}

/// Places tried between the middle of a side and its end.
const BESIDE_STEPS: Coord = 6;
/// Most break-outs of a pad that cross its edge beside the middle of a side.
const MAX_BESIDE: usize = 12;

/// Adds the terminals of `pad` whose stubs cross the pad edge beside the middle of a side, for
/// pads with no room for a straight one. The trace still ends at the pad centre: it leaves the
/// centre along 45°, turns onto the exit direction inside the pad, and may bend once more
/// outside. The ones nearest to the middle come first. With [`Entry::OffTheCentre`] the trace
/// does not run to the centre but ends where it turned, anywhere in the pad, nearest to the
/// centre first.
#[allow(clippy::too_many_arguments)]
fn beside_the_middle(
    board: &Board,
    grid: &Grid,
    obs: &Obstacles,
    leg: &ClassLegality,
    cp: &ClassPlan,
    plan: &Plan,
    net: NetId,
    pad: PadId,
    entry: Entry,
    stubs: &mut Vec<Stub>,
    out: &mut Vec<Terminal>,
) {
    let p = board.pad(pad);
    let hull = board.pad_hull(pad);
    let c = board.pad_position(pad);
    let r = cp.geom.track_radius;
    let inside = |q: Point| hull.clearance_violated(&Hull::disk(q, 0), 0);
    let bb = hull.bbox();
    let span = bb.width().max(bb.height()) + 1;
    let hole = obs.rules.hole_clearance;
    let Some((i0, j0, i1, j1)) = grid.index_range(bb.inflate(3 * grid.pitch)) else { return };
    let legal = |path: &[Point], layer: LayerId| {
        path.windows(2).all(|w| {
            let copper = Hull::capsule(w[0], w[1], r);
            allows(obs.classify_track(&copper, layer, &cp.geom), net)
        })
    };
    let to_centre = entry != Entry::OffTheCentre;
    // Turning points inside the pad, with the exit direction and the distance off the axis (or
    // the squared distance from the centre).
    let mut turns: Vec<(u128, Point, Dir8)> = Vec::new();
    for (ux, uy) in entry_dirs(board, pad) {
        let Some(exit) = Dir8::from_delta(ux, uy) else { continue };
        if !to_centre {
            turns.extend(points_inside(&hull, c).map(|e| ((e - c).norm2(), e, exit)));
            continue;
        }
        // The two directions 45° beside the exit.
        for (dx, dy) in [(ux - uy, uy + ux), (ux + uy, uy - ux)] {
            let (dx, dy) = (dx.signum(), dy.signum());
            let far = first_false(span, |k| inside(c + Point::new(k * dx, k * dy))) - 1;
            for part in 1..=BESIDE_STEPS {
                let k = far * part / BESIDE_STEPS;
                let m = c + Point::new(k * dx, k * dy);
                if k > 0 {
                    turns.push(((m - c).cross(Point::new(ux, uy)).unsigned_abs(), m, exit));
                }
            }
        }
    }
    let mut cands: Vec<(u128, u64, NodeIdx, u32, Dir8, Vec<Point>)> = Vec::new();
    for l in on_layers(grid, cp, p.layers) {
        let layer = grid.layers[l as usize];
        for &(off, m, exit) in &turns {
            if !legal(&[if to_centre { c } else { m }, m], layer) {
                continue;
            }
            let (ux, uy) = exit.delta();
            let out_of = Point::new(ux.into(), uy.into());
            for j in j0..=j1 {
                for i in i0..=i1 {
                    let (n, q) = (grid.idx(i, j, l), grid.pos_ij(i, j));
                    if !allows(leg.node[n as usize], net) || inside(q) {
                        continue;
                    }
                    for mut path in octilinear_paths(m, q) {
                        // Straight out of the pad first, and never back.
                        let first = path[1] - m;
                        if Dir8::from_vector(first) != Some(exit)
                            || (path.len() == 3 && inside(path[1]))
                            || (q - path[path.len() - 2]).dot(out_of) <= 0
                        {
                            continue;
                        }
                        if legal(&path, layer) {
                            if to_centre {
                                path.insert(0, c);
                            }
                            cands.push((off, path_len(&path), n, l, exit, path));
                        }
                    }
                }
            }
        }
    }
    cands.sort_by(|a, b| (a.0, a.1, a.2, &a.5).cmp(&(b.0, b.1, b.2, &b.5)));
    let mut added = 0;
    for (_, _, n, l, exit, path) in cands {
        if added == MAX_BESIDE {
            break;
        }
        if out.iter().any(|t| t.node == n) {
            continue;
        }
        added += 1;
        let segs: Vec<Segment> = path.windows(2).map(|w| Segment::new(w[0], w[1])).collect();
        let Reserved { tracks: reserved, vias: via_reserved, apart } =
            reserve_round(plan, cp, |o| ring(grid, l, &segs, stub_reach(plan, cp, o, hole)));
        let (keepout_nodes, keepout_edges) = stub_keepout(grid, l, n, &segs, r);
        let heading = Dir8::from_vector(path[path.len() - 2] - grid.pos(n));
        out.push(Terminal { node: n, stub: u32::try_from(stubs.len()).ok(), heading });
        stubs.push(Stub {
            path,
            layer: grid.layers[l as usize],
            reserved,
            via_reserved,
            node: n,
            net,
            radius: r,
            class: usize::from(cp.geom.class),
            apart,
            pad,
            dir: exit,
            keepout_nodes,
            keepout_edges,
            bend: 1,
            kink: true,
            via_radius: 0,
            tap: false,
            entry,
            capped: false,
            neck: None,
        });
    }
}

/// Places inside a pad centred on `c`, its centre excepted: a grid that is as fine across a
/// narrow pad as it is coarse along it.
fn points_inside(hull: &Hull, c: Point) -> impl Iterator<Item = Point> + '_ {
    let bb = hull.bbox();
    let step = |size: Coord| (size / 2 / BESIDE_STEPS).max(1);
    let (sx, sy) = (step(bb.width()), step(bb.height()));
    (-BESIDE_STEPS..=BESIDE_STEPS)
        .flat_map(move |i| {
            (-BESIDE_STEPS..=BESIDE_STEPS).map(move |j| c + Point::new(i * sx, j * sy))
        })
        .filter(move |&p| p != c && hull.contains_disk(p, 0))
}

/// Distance (nm) between the feet considered along a trace.
const TAP_STEP: Coord = 1_000_000;
/// Most taps kept per island, nearest to the net's other pads first.
const MAX_TAPS: usize = 24;

/// A way from a via to a lattice node: whether it has a short leg, its length, the node (on
/// the lattice's first layer) and the path.
type Way = (bool, u64, NodeIdx, Vec<Point>);

/// Terminals on the traces an island of `net` already has: a stub leaves the centre-line of
/// one of `tracks` (indices into `board`) square to it, on either side, and ends on the first
/// lattice node clear of its copper. Whatever turns off there meets the trace at 90° and
/// cannot run over it. `pads` are the island's pads, `goals` the places the net still has to
/// reach. Feet that other copper of the net covers are left out. The island's `vias` are left
/// along any axis at least 90° from the traces that end there, with one 45° bend outside the
/// via where the axis itself meets no lattice node.
#[allow(clippy::too_many_arguments)]
pub fn trace_terminals(
    board: &Board,
    grid: &Grid,
    obs: &Obstacles,
    leg: &ClassLegality,
    cp: &ClassPlan,
    plan: &Plan,
    tracks: &[usize],
    vias: &[usize],
    pads: &[PadId],
    goals: &[Point],
    stubs: &mut Vec<Stub>,
) -> Vec<Terminal> {
    let Some(&pad) = pads.first() else { return Vec::new() };
    let net = board.pad(pad).net;
    let r = cp.geom.track_radius;
    let copper: Vec<(Option<usize>, LayerSet, Hull)> = {
        let traces = board.tracks.iter().enumerate().filter(|(_, t)| t.net == net);
        let traces = traces.map(|(k, t)| (Some(k), LayerSet::single(t.layer), t.hull()));
        let vias = board.vias.iter().filter(|v| v.net == net).map(|v| (None, v.layers, v.hull()));
        let own = board.pad_ids().filter(|&p| board.pad(p).net == net);
        let pads = own.map(|p| (None, board.pad(p).layers, board.pad_hull(p)));
        traces.chain(vias).chain(pads).collect()
    };
    // (distance to the nearest goal, node, path from the foot, layer index, side)
    let mut cands: Vec<(u128, NodeIdx, Vec<Point>, u32, Dir8)> = Vec::new();
    for &k in tracks {
        let t = &board.tracks[k];
        if !cp.geom.on.contains(t.layer) {
            continue;
        }
        let Some(l) = grid.layers.iter().position(|&x| x == t.layer) else { continue };
        let Some(along) = Dir8::from_vector(t.end - t.start) else { continue };
        #[allow(clippy::cast_possible_truncation)]
        let l = l as u32;
        let clear = (t.width + 1) / 2 + r + 1;
        let (dx, dy) = ((t.end - t.start).x, (t.end - t.start).y);
        let n = dx.abs().max(dy.abs());
        let feet = (n / TAP_STEP).max(1);
        for f in 0..feet {
            let s = n * (2 * f + 1) / (2 * feet);
            let at = t.start + Point::new(dx.signum() * s, dy.signum() * s);
            for d in [Dir8::ALL[(along.index() + 2) % 8], Dir8::ALL[(along.index() + 6) % 8]] {
                let (ux, uy) = d.delta();
                let (ux, uy) = (i64::from(ux), i64::from(uy));
                let diagonal = ux != 0 && uy != 0;
                let reach = clear + 2 * grid.pitch;
                let Some((i0, j0, i1, j1)) = grid.index_range(Rect::new(at, at).inflate(reach))
                else {
                    continue;
                };
                // Nearest lattice node beside the trace here whose foot lies on it.
                let mut best: Option<(i64, i64, NodeIdx, Point)> = None;
                for j in j0..=j1 {
                    for i in i0..=i1 {
                        let v = grid.pos_ij(i, j) - t.start;
                        // Along the trace and square to it; half a nanometre is lost on
                        // diagonals of odd parity.
                        let (a, h) = if diagonal {
                            ((v.x * dx.signum() + v.y * dy.signum()) / 2, (v.x * ux + v.y * uy) / 2)
                        } else {
                            (v.x * dx.signum() + v.y * dy.signum(), v.x * ux + v.y * uy)
                        };
                        let long = if diagonal { h * 7 / 5 } else { h };
                        if a < clear || a > n - clear || long < clear {
                            continue;
                        }
                        let q = grid.pos_ij(i, j);
                        let foot = q - Point::new(ux * h, uy * h);
                        let key = (h, (a - s).abs(), grid.idx(i, j, l), foot);
                        if best.as_ref().is_none_or(|b| (key.0, key.1, key.2) < (b.0, b.1, b.2)) {
                            best = Some(key);
                        }
                    }
                }
                let Some((_, _, node, foot)) = best else { continue };
                let q = grid.pos(node);
                let body = Hull::capsule(foot, q, r);
                let free = allows(leg.node[node as usize], net)
                    && allows(obs.classify_track(&body, t.layer, &cp.geom), net)
                    && !copper.iter().any(|(o, on, h)| {
                        *o != Some(k) && on.contains(t.layer) && h.clearance_violated(&body, 0)
                    });
                if free {
                    let far = goals.iter().map(|&g| (g - q).norm2()).min().unwrap_or(0);
                    cands.push((far, node, vec![foot, q], l, d));
                }
            }
        }
    }
    for &k in vias {
        let v = &board.vias[k];
        let clear = v.diameter / 2 + r + 1;
        // Per axis, the ways to the lattice nodes around, best first.
        let mut axes: [Vec<Way>; 8] = Default::default();
        let around = Rect::new(v.pos, v.pos).inflate(clear + 2 * grid.pitch);
        let Some((i0, j0, i1, j1)) = grid.index_range(around) else { continue };
        let outside = |p: Point| (p - v.pos).norm2() >= u128::from(clear.unsigned_abs()).pow(2);
        for (j, i) in (j0..=j1).flat_map(|j| (i0..=i1).map(move |i| (j, i))) {
            let q = grid.pos_ij(i, j);
            if !outside(q) {
                continue;
            }
            for path in octilinear_paths(v.pos, q).into_iter().filter(|p| outside(p[1])) {
                if let Some(d) = Dir8::from_vector(path[1] - v.pos) {
                    let kink = stub_shape(&path, grid.pitch).1;
                    axes[d.index()].push((kink, path_len(&path), grid.idx(i, j, 0), path));
                }
            }
        }
        axes.iter_mut().for_each(|ways| ways.sort_unstable());
        let on = LayerSet(v.layers.0 & cp.geom.on.0);
        for (l, &layer) in (0u32..).zip(&grid.layers).filter(|(_, l)| on.contains(**l)) {
            for d in Dir8::ALL {
                let square = |t: &ferroute_board::Track| {
                    let away = match v.pos {
                        p if p == t.start => t.end - t.start,
                        p if p == t.end => t.start - t.end,
                        _ => return false,
                    };
                    Dir8::from_vector(away).is_some_and(|a| a.turn(d) >= 2)
                };
                let free = |path: &[Point]| {
                    path.windows(2).enumerate().all(|(leg, w)| {
                        let body = Hull::capsule(w[0], w[1], r);
                        allows(obs.classify_track(&body, layer, &cp.geom), net)
                            && !copper.iter().any(|(o, on, h)| {
                                on.contains(layer)
                                    && h.clearance_violated(&body, 0)
                                    && !(leg == 0 && o.is_some_and(|o| square(&board.tracks[o])))
                                    && !(leg == 0 && o.is_none() && *h == v.hull())
                            })
                    })
                };
                let way = axes[d.index()].iter().find_map(|(_, _, node, path)| {
                    let node = grid.on_layer(*node, l);
                    (allows(leg.node[node as usize], net) && free(path)).then_some((node, path))
                });
                if let Some((node, path)) = way {
                    let q = grid.pos(node);
                    let far = goals.iter().map(|&g| (g - q).norm2()).min().unwrap_or(0);
                    cands.push((far, node, path.clone(), l, d));
                }
            }
        }
    }
    cands.sort_unstable_by_key(|c| (c.0, c.1, c.4.index()));
    cands.dedup_by_key(|c| c.1);
    cands.truncate(MAX_TAPS);
    let hole = obs.rules.hole_clearance;
    let mut out = Vec::new();
    for (_, node, path, l, dir) in cands {
        let segs: Vec<Segment> = path.windows(2).map(|w| Segment::new(w[0], w[1])).collect();
        let Reserved { tracks: reserved, vias: via_reserved, apart } =
            reserve_round(plan, cp, |o| ring(grid, l, &segs, stub_reach(plan, cp, o, hole)));
        let (keepout_nodes, keepout_edges) = stub_keepout(grid, l, node, &segs, r);
        let id = u32::try_from(stubs.len()).unwrap_or(u32::MAX);
        let (bend, kink) = stub_shape(&path, grid.pitch);
        let heading = Dir8::from_vector(path[path.len() - 2] - path[path.len() - 1]);
        stubs.push(Stub {
            path,
            layer: grid.layers[l as usize],
            reserved,
            via_reserved,
            node,
            net,
            radius: r,
            class: usize::from(cp.geom.class),
            apart,
            pad,
            dir,
            keepout_nodes,
            keepout_edges,
            bend,
            kink,
            via_radius: 0,
            tap: true,
            entry: Entry::Middle,
            capped: false,
            neck: None,
        });
        out.push(Terminal { node, stub: Some(id), heading });
    }
    out
}

/// Via-in-pad terminals of `pad` (opt-in, see [`crate::RouterConfig::via_in_pad`]).
///
/// Only an SMD pad whose copper fully contains a through via of the net's class centred on
/// it qualifies (never a through-hole pad). The via sits exactly at the pad centre and
/// reaches the pad's other layers directly: each terminal is a lattice node on such a
/// layer, joined to the via by a 0°/45°/90° stub (empty when the centre is a node). The via
/// copper is checked exactly against every obstacle except the pad itself, and it reserves
/// lattice nodes on all layers so other nets keep clear of it.
#[allow(clippy::too_many_arguments)]
pub fn via_terminals(
    board: &Board,
    grid: &Grid,
    obs: &Obstacles,
    leg: &ClassLegality,
    cp: &ClassPlan,
    plan: &Plan,
    net: NetId,
    pad: PadId,
    stubs: &mut Vec<Stub>,
) -> Vec<Terminal> {
    /// Best stubs kept per layer, and in total.
    const PER_LAYER: usize = 3;
    const MAX_VIA_STUBS: usize = 8;
    let p = board.pad(pad);
    let hull = board.pad_hull(pad);
    let c = board.pad_position(pad);
    let (rv, r) = (cp.geom.via_radius, cp.geom.track_radius);
    if p.drill.is_some()
        || p.layers.is_empty()
        || !hull.contains_disk(c, rv)
        || !allows(obs.classify_via_in_pad(c, &cp.geom, &hull, net), net)
    {
        return Vec::new();
    }
    let (hole, h2h) = (obs.rules.hole_clearance, obs.rules.effective_hole_to_hole());
    let Some((i0, j0, i1, j1)) = grid.index_range(hull.bbox().inflate(3 * grid.pitch)) else {
        return Vec::new();
    };
    // (kink, length, bend, node, grid layer, polyline)
    let mut cands: Vec<(bool, u64, u8, NodeIdx, u32, Vec<Point>)> = Vec::new();
    for l in on_layers(grid, cp, LayerSet(!p.layers.0)) {
        let layer = grid.layers[l as usize];
        for j in j0..=j1 {
            for i in i0..=i1 {
                let n = grid.idx(i, j, l);
                if !allows(leg.node[n as usize], net) {
                    continue;
                }
                let q = grid.pos_ij(i, j);
                let paths = if q == c { vec![vec![c, c]] } else { octilinear_paths(c, q) };
                for path in paths {
                    let ok = path.windows(2).all(|w| {
                        allows(
                            obs.classify_track(&Hull::capsule(w[0], w[1], r), layer, &cp.geom),
                            net,
                        )
                    });
                    if ok {
                        let (bend, kink) = stub_shape(&path, grid.pitch);
                        cands.push((kink, path_len(&path), bend, n, l, path));
                    }
                }
            }
        }
    }
    cands.sort_by_key(|x| (x.0, x.1, x.2, x.3, x.4));
    let mut per_layer = vec![0usize; grid.nl() as usize];
    let mut out: Vec<Terminal> = Vec::new();
    for (kink, _, bend, n, l, path) in cands {
        if out.len() >= MAX_VIA_STUBS
            || per_layer[l as usize] >= PER_LAYER
            || out.iter().any(|t| t.node == n)
        {
            continue;
        }
        per_layer[l as usize] += 1;
        // Via copper is on every layer; the stub track only on layer `l`.
        let segs: Vec<Segment> = path.windows(2).map(|w| Segment::new(w[0], w[1])).collect();
        let Reserved { tracks: reserved, vias: via_reserved, apart } =
            reserve_round(plan, cp, |o| {
                let mut out = ring(grid, l, &segs, stub_reach(plan, cp, o, hole));
                for lay in 0..grid.nl() {
                    let at = [Segment::new(c, c)];
                    out.add(ring(grid, lay, &at, via_reach(plan, cp, o, hole, h2h)));
                }
                out
            });
        let (keepout_nodes, keepout_edges) = stub_keepout(grid, l, n, &segs, r);
        let id = u32::try_from(stubs.len()).unwrap_or(u32::MAX);
        let dir = Dir8::from_vector(path[1] - path[0]).unwrap_or(Dir8::E);
        let heading = Dir8::from_vector(path[path.len() - 2] - grid.pos(n));
        stubs.push(Stub {
            path,
            layer: grid.layers[l as usize],
            reserved,
            via_reserved,
            keepout_nodes,
            keepout_edges,
            bend,
            kink,
            via_radius: rv,
            tap: false,
            entry: Entry::Middle,
            capped: false,
            neck: None,
            node: n,
            net,
            radius: r,
            class: usize::from(cp.geom.class),
            apart,
            pad,
            dir,
        });
        out.push(Terminal { node: n, stub: Some(id), heading });
    }
    out
}

/// Lattice nodes that other nets must keep off, each list sorted.
#[derive(Default)]
struct Ring {
    tracks: Vec<NodeIdx>,
    vias: Vec<NodeIdx>,
}

impl Ring {
    fn add(&mut self, other: Self) {
        for (mine, more) in [(&mut self.tracks, other.tracks), (&mut self.vias, other.vias)] {
            mine.extend(more);
            mine.sort_unstable();
            mine.dedup();
        }
    }
}

/// How far the centre-lines of other nets' tracks and the centres of their vias must stay
/// from the centre-line of a piece of copper.
#[derive(Clone, Copy, Default)]
struct Reach {
    track: Coord,
    via: Coord,
}

impl Reach {
    fn max(self, o: Self) -> Self {
        Self { track: self.track.max(o.track), via: self.via.max(o.via) }
    }
}

/// The nodes on grid layer `l` that nets keeping `reach` from `segs` must stay off.
fn ring(grid: &Grid, l: u32, segs: &[Segment], reach: Reach) -> Ring {
    Ring {
        tracks: guard(grid, l, segs, reach.track, reach.track),
        vias: around(grid, l, segs, reach.via),
    }
}

/// What a break-out reserves: [`Stub::reserved`], [`Stub::via_reserved`], [`Stub::apart`].
struct Reserved {
    tracks: Vec<NodeIdx>,
    vias: Vec<NodeIdx>,
    apart: Vec<(usize, Vec<NodeIdx>)>,
}

/// What a break-out of class `cp` reserves; `ring` are the nodes unsafe for nets of the given
/// classes.
fn reserve_round(plan: &Plan, cp: &ClassPlan, ring: impl Fn(&[usize]) -> Ring) -> Reserved {
    let me = usize::from(cp.geom.class);
    let of = |keep: &dyn Fn(usize) -> bool| -> Vec<usize> {
        (0..plan.classes.len()).filter(|&o| keep(o)).collect()
    };
    let Ring { tracks, vias } = ring(&of(&|o| !plan.apart(me, o)));
    let apart = plan
        .apart
        .iter()
        .enumerate()
        .filter(|(_, g)| g.side[me].is_some())
        .map(|(k, g)| {
            let Ring { mut tracks, vias } = ring(&of(&|o| g.parts(me, o)));
            tracks.extend(vias);
            tracks.sort_unstable();
            tracks.dedup();
            (k, tracks)
        })
        .collect();
    Reserved { tracks, vias, apart }
}

/// [`Reach`] of nets of the classes `others` from a via-in-pad: track and via copper, and
/// drills.
fn via_reach(
    plan: &Plan,
    cp: &ClassPlan,
    others: &[usize],
    hole_clearance: Coord,
    hole_to_hole: Coord,
) -> Reach {
    let g = &cp.geom;
    let of = |&k: &usize| {
        let (o, c) = (&plan.classes[k].geom, plan.clearance(usize::from(g.class), k));
        let via = (g.via_radius + o.via_radius + c)
            .max(g.via_drill / 2 + o.via_radius + hole_clearance)
            .max(g.via_radius + o.via_drill / 2 + hole_clearance)
            .max(g.via_drill / 2 + o.via_drill / 2 + hole_to_hole);
        let track = (g.via_radius + c).max(g.via_drill / 2 + hole_clearance);
        Reach { track: track + o.track_radius, via }
    };
    others.iter().map(of).fold(Reach::default(), Reach::max)
}

/// Shape facts of a stub polyline: bend between its legs in 45° steps, and whether the
/// outward leg (to the lattice node) is shorter than `pitch`.
#[must_use]
pub fn stub_shape(path: &[Point], pitch: Coord) -> (u8, bool) {
    if path.len() < 3 {
        return (0, false);
    }
    let (a, b) = (Dir8::from_vector(path[1] - path[0]), Dir8::from_vector(path[2] - path[1]));
    let bend = match (a, b) {
        (Some(a), Some(b)) => a.turn(b),
        _ => 0,
    };
    let short = (path[2] - path[1]).norm2() < u128::from(pitch.unsigned_abs()).pow(2);
    (bend, short)
}

/// Lattice nodes and forward edges on grid layer `l` whose track copper (radius `r`)
/// would touch the stub copper `segs` (radius `r`), excluding the terminal node `q` and
/// edges incident to it (those are governed by the heading / acid-trap rules).
#[must_use]
pub fn stub_keepout(
    grid: &Grid,
    l: u32,
    q: NodeIdx,
    segs: &[Segment],
    r: Coord,
) -> (Vec<NodeIdx>, Vec<(NodeIdx, NodeIdx)>) {
    let reach = 2 * r + 1;
    let mut nodes = Vec::new();
    let mut edges = Vec::new();
    let Some(bb) = segs.iter().map(|s| s.bbox()).reduce(ferroute_geom::Rect::union) else {
        return (nodes, edges);
    };
    let Some((i0, j0, i1, j1)) = grid.index_range(bb.inflate(reach + grid.pitch)) else {
        return (nodes, edges);
    };
    for j in j0..=j1 {
        for i in i0..=i1 {
            let n = grid.idx(i, j, l);
            let pn = grid.pos(n);
            if n != q && segs.iter().any(|s| point_segment_dist_lt(pn, *s, reach)) {
                nodes.push(n);
            }
            for d in crate::grid::FORWARD {
                let Some(m) = grid.step(n, d) else { continue };
                if n == q || m == q {
                    continue;
                }
                let e = Segment::new(pn, grid.pos(m));
                if segs.iter().any(|s| segment_segment_dist_lt(e, *s, reach)) {
                    edges.push((n.min(m), n.max(m)));
                }
            }
        }
    }
    (nodes, edges)
}

/// Lattice nodes and edges whose track copper (radius `r`) would touch one of `tracks`: the
/// new traces of a net must neither run over nor cross the ones it already has, or they
/// leave them at sharp angles. [`trace_terminals`] are the places to join them.
#[must_use]
pub fn trace_keepout<'a>(
    grid: &Grid,
    tracks: impl Iterator<Item = &'a ferroute_board::Track>,
    r: Coord,
) -> (Vec<NodeIdx>, Vec<(NodeIdx, NodeIdx)>) {
    let (mut nodes, mut edges) = (Vec::new(), Vec::new());
    for t in tracks {
        let Some(l) = grid.layers.iter().position(|&x| x == t.layer) else { continue };
        let l = u32::try_from(l).unwrap_or(u32::MAX);
        // Half the sum of both radii, as both sides count alike there.
        let r = (t.width / 2 + r) / 2;
        let (n, e) = stub_keepout(grid, l, NodeIdx::MAX, &[Segment::new(t.start, t.end)], r);
        nodes.extend(n);
        edges.extend(e);
    }
    nodes.sort_unstable();
    nodes.dedup();
    edges.sort_unstable();
    edges.dedup();
    (nodes, edges)
}

/// Lattice nodes strictly inside pad copper (on the pad's layers). Routes must not run
/// across pads; pads are entered only through their stubs.
#[must_use]
pub fn pad_interior_nodes(board: &Board, grid: &Grid) -> Vec<NodeIdx> {
    let mut v = Vec::new();
    for id in board.pad_ids() {
        let p = board.pad(id);
        if p.layers.is_empty() {
            continue;
        }
        let hull = board.pad_hull(id);
        let Some((i0, j0, i1, j1)) = grid.index_range(hull.bbox()) else { continue };
        for l in (0..grid.nl()).filter(|&g| p.layers.contains(grid.layers[g as usize])) {
            for j in j0..=j1 {
                for i in i0..=i1 {
                    if hull.clearance_violated(&Hull::disk(grid.pos_ij(i, j), 0), 0) {
                        v.push(grid.idx(i, j, l));
                    }
                }
            }
        }
    }
    v
}

/// [`Reach`] of nets of the classes `others` from the copper of a stub.
fn stub_reach(plan: &Plan, cp: &ClassPlan, others: &[usize], hole_clearance: Coord) -> Reach {
    let r = cp.geom.track_radius;
    let of = |&k: &usize| {
        let (o, c) = (&plan.classes[k].geom, plan.clearance(usize::from(cp.geom.class), k));
        let via = r + (o.via_radius + c).max(o.via_drill / 2 + hole_clearance);
        Reach { track: r + o.track_radius + c, via }
    };
    others.iter().map(of).fold(Reach::default(), Reach::max)
}

/// Pairs of stubs of different nets whose copper would violate clearance (exact).
/// Returned as an adjacency list indexed by stub id. Negotiation treats a conflicting
/// pair like a shared resource, so at most one of the two can be used.
#[must_use]
pub fn stub_conflicts(stubs: &[Stub], plan: &Plan) -> Vec<Vec<u32>> {
    let hulls: Vec<Vec<Hull>> = stubs
        .iter()
        .map(|s| s.path.windows(2).map(|w| Hull::capsule(w[0], w[1], s.radius)).collect())
        .collect();
    // A via-in-pad stub also owns a through via at its first point (on every layer).
    let vias: Vec<Option<Hull>> =
        stubs.iter().map(|s| s.is_via().then(|| Hull::disk(s.path[0], s.via_radius))).collect();
    let widest = |s: &Stub| (0..plan.classes.len()).map(|o| plan.clearance(s.class, o)).max();
    let reach = stubs.iter().filter_map(widest).max().unwrap_or(0) + 1;
    let boxes: Vec<ferroute_geom::Rect> = hulls
        .iter()
        .zip(&vias)
        .map(|(hs, v)| {
            hs.iter()
                .map(Hull::bbox)
                .chain(v.iter().map(Hull::bbox))
                .reduce(ferroute_geom::Rect::union)
                .unwrap_or(ferroute_geom::Rect::new(Point::ORIGIN, Point::ORIGIN))
                .inflate(reach)
        })
        .collect();
    let index = ferroute_drc::BucketGrid::new(&boxes, 2_000_000);
    let mut out = vec![Vec::new(); stubs.len()];
    for (a, b) in index.pairs(&boxes) {
        let (sa, sb) = (&stubs[a as usize], &stubs[b as usize]);
        if sa.net == sb.net {
            continue;
        }
        let c = plan.clearance(sa.class, sb.class);
        let (ha, hb) = (&hulls[a as usize], &hulls[b as usize]);
        let (va, vb) = (&vias[a as usize], &vias[b as usize]);
        let same_layer = sa.layer == sb.layer
            && ha.iter().any(|x| hb.iter().any(|y| x.clearance_violated(y, c)));
        let via_hit = |v: &Option<Hull>, hs: &[Hull], w: &Option<Hull>| {
            v.as_ref().is_some_and(|v| {
                hs.iter().any(|y| v.clearance_violated(y, c))
                    || w.as_ref().is_some_and(|w| v.clearance_violated(w, c))
            })
        };
        let hit = same_layer || via_hit(va, hb, vb) || via_hit(vb, ha, &None);
        if hit {
            out[a as usize].push(b);
            out[b as usize].push(a);
        }
    }
    out
}

/// Pairs of stubs of the *same* net on one layer whose copper overlaps (their legs cross or
/// run over each other, exact). A route using both would leave an acid trap or overlapping
/// copper (INV-ROUTE-3), so it uses at most one of the two. Stubs of one pad (they share its
/// centre) and stubs ending on the same lattice node (the heading masks govern that
/// junction) are never pairs. Returned as an adjacency list indexed by stub id.
#[must_use]
pub fn stub_clashes(stubs: &[Stub]) -> Vec<Vec<u32>> {
    let hulls: Vec<Vec<Hull>> = stubs
        .iter()
        .map(|s| s.path.windows(2).map(|w| Hull::capsule(w[0], w[1], s.radius)).collect())
        .collect();
    let boxes: Vec<ferroute_geom::Rect> = hulls
        .iter()
        .map(|hs| {
            hs.iter()
                .map(Hull::bbox)
                .reduce(ferroute_geom::Rect::union)
                .unwrap_or(ferroute_geom::Rect::new(Point::ORIGIN, Point::ORIGIN))
                .inflate(1)
        })
        .collect();
    let index = ferroute_drc::BucketGrid::new(&boxes, 2_000_000);
    let mut out = vec![Vec::new(); stubs.len()];
    for (a, b) in index.pairs(&boxes) {
        let (sa, sb) = (&stubs[a as usize], &stubs[b as usize]);
        if sa.net != sb.net
            || sa.layer != sb.layer
            || (sa.pad == sb.pad && sa.tap == sb.tap)
            || sa.node == sb.node
        {
            continue;
        }
        let (ha, hb) = (&hulls[a as usize], &hulls[b as usize]);
        if ha.iter().any(|x| hb.iter().any(|y| x.clearance_violated(y, 0))) {
            out[a as usize].push(b);
            out[b as usize].push(a);
        }
    }
    out
}

/// Whether break-out `s` runs over `old`, a trace its net has on the board already. A trace
/// that ends in the same pad shares the pad's copper with it, so there the directions count.
#[must_use]
pub fn runs_over(board: &Board, s: &Stub, old: &ferroute_board::Track) -> bool {
    if s.layer != old.layer || s.net != old.net {
        return false;
    }
    let trace = old.hull();
    let mut legs = s.path.windows(2).map(|w| Hull::capsule(w[0], w[1], s.radius));
    if !legs.any(|l| l.clearance_violated(&trace, 0)) {
        return false;
    }
    let pad = board.pad_hull(s.pad);
    let ends = [(old.start, old.end), (old.end, old.start)];
    let mut leaves = ends.iter().filter(|(a, _)| pad.contains_disk(*a, 0)).peekable();
    leaves.peek().is_none() || leaves.any(|&(a, b)| Dir8::from_vector(b - a) == Some(s.dir))
}

/// Exact: does the disk of radius `s` centred at `q` lie inside the pad copper `h`?
/// Boundary cases count as outside (conservative). See [`Hull::contains_disk`].
#[must_use]
pub fn contains_eroded(h: &Hull, q: Point, s: Coord) -> bool {
    h.contains_disk(q, s)
}

/// Octilinear polylines from `c` to `q`: the direct segment if it is already 0°/45°/90°,
/// otherwise the two dog-legs (45° run then straight run, and straight then 45°).
#[must_use]
pub fn octilinear_paths(c: Point, q: Point) -> Vec<Vec<Point>> {
    let d = q - c;
    if d.is_octilinear() {
        return vec![vec![c, q]];
    }
    let (sx, sy) = (d.x.signum(), d.y.signum());
    let m = d.x.abs().min(d.y.abs());
    let diag_first = c + Point::new(sx * m, sy * m);
    let straight_first = if d.x.abs() > d.y.abs() {
        c + Point::new(sx * (d.x.abs() - m), 0)
    } else {
        c + Point::new(0, sy * (d.y.abs() - m))
    };
    vec![vec![c, diag_first, q], vec![c, straight_first, q]]
}

fn path_len(path: &[Point]) -> u64 {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let l = path.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>().round() as u64;
    l
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stub(net: u32, pad: u32, node: NodeIdx, path: &[(i64, i64)]) -> Stub {
        Stub {
            path: path.iter().map(|&(x, y)| Point::new(x, y)).collect(),
            layer: ferroute_board::LayerId(0),
            reserved: Vec::new(),
            via_reserved: Vec::new(),
            node,
            net: NetId(net),
            radius: 50,
            class: 0,
            apart: Vec::new(),
            pad: PadId(pad),
            dir: Dir8::E,
            keepout_nodes: Vec::new(),
            keepout_edges: Vec::new(),
            bend: 1,
            kink: false,
            via_radius: 0,
            tap: false,
            entry: Entry::Middle,
            capped: false,
            neck: None,
        }
    }

    /// Two same-net stubs whose bend points coincide cross there (an acid trap once both
    /// are copper); other nets, one pad's stubs and stubs sharing a node are no pairs.
    #[test]
    fn crossing_stubs_of_one_net_clash() {
        let a = stub(1, 1, 10, &[(0, 0), (600, 600), (1_100, 600)]);
        let b = stub(1, 2, 11, &[(1_200, 1_200), (600, 600), (100, 600)]);
        let other_net = stub(2, 3, 12, &[(1_200, 1_200), (600, 600), (100, 600)]);
        let same_pad = stub(1, 1, 13, &[(0, 0), (600, 600), (600, 1_100)]);
        let same_node = stub(1, 4, 10, &[(1_600, 600), (1_100, 600)]);
        let apart = stub(1, 5, 14, &[(0, 3_000), (1_000, 3_000)]);
        let c = stub_clashes(&[a, b, other_net, same_pad, same_node, apart]);
        assert_eq!(c[0], vec![1]);
        assert_eq!(c[1], vec![0, 3]);
        assert!(c[2].is_empty() && c[4].is_empty() && c[5].is_empty());
    }

    #[test]
    fn stub_shape_reports_bend_and_short_legs() {
        let c = Point::new(0, 0);
        assert_eq!(stub_shape(&[c, Point::new(5_000, 0)], 1_000), (0, false));
        // Straight W then 45° (NW): one 45° step, leg √2·300 < 1000 → kink.
        assert_eq!(stub_shape(&[c, Point::new(-500, 0), Point::new(-800, -300)], 1_000), (1, true));
        assert_eq!(
            stub_shape(&[c, Point::new(-500, 0), Point::new(-500, -2_000)], 1_000),
            (2, false)
        );
    }

    #[test]
    fn stub_keepout_covers_the_leg_but_not_its_terminal() {
        use ferroute_board::LayerId;
        use ferroute_geom::Rect;
        let g = Grid::covering(
            Rect::new(Point::new(0, 0), Point::new(10_000, 10_000)),
            1_000,
            vec![LayerId(0)],
        );
        // Leg from (2.5k, 5k) to the terminal node (5k, 5k).
        let q = g.idx(5, 5, 0);
        let leg = [Segment::new(Point::new(2_500, 5_000), Point::new(5_000, 5_000))];
        let (nodes, edges) = stub_keepout(&g, 0, q, &leg, 100);
        assert!(nodes.contains(&g.idx(3, 5, 0)) && nodes.contains(&g.idx(4, 5, 0)));
        assert!(!nodes.contains(&q), "terminal stays usable");
        assert!(!nodes.contains(&g.idx(4, 4, 0)), "nodes off the leg stay free");
        // The vertical edge (3,4)-(3,6)... crossing the leg is blocked; edges at q are not.
        assert!(edges.contains(&(g.idx(3, 4, 0), g.idx(3, 5, 0))));
        assert!(!edges.iter().any(|&(a, b)| a == q || b == q));
    }

    #[test]
    fn dog_legs_are_octilinear_and_connect() {
        let c = Point::new(0, 0);
        for q in [
            Point::new(300, 100),
            Point::new(-100, 450),
            Point::new(70, -20),
            Point::new(5, 5),
            Point::new(0, 9),
        ] {
            for path in octilinear_paths(c, q) {
                assert_eq!((path[0], *path.last().unwrap()), (c, q));
                assert!(path.windows(2).all(|w| (w[1] - w[0]).is_octilinear()), "{path:?}");
            }
        }
    }

    /// Every lattice step between two nodes outside a stub's ring keeps the distance, and so
    /// does every via; the ring reaches no farther than half a step beyond it.
    #[test]
    fn a_ring_is_safe_and_tight() {
        let grid =
            Grid::covering(Rect::new(Point::ORIGIN, Point::new(6000, 6000)), 400, vec![LayerId(0)]);
        let mut rng = ferroute_geom::rng::Rng::new(1);
        let mut draw = |lo: i64, n: u64| lo + i64::try_from(rng.below(n)).unwrap();
        for _ in 0..300 {
            let c = Point::new(draw(2500, 1000), draw(2500, 1000));
            let q =
                grid.pos_ij(u32::try_from(draw(6, 4)).unwrap(), u32::try_from(draw(6, 4)).unwrap());
            let reach = Reach { track: draw(150, 700), via: draw(150, 900) };
            let paths = if c == q { vec![vec![c, c]] } else { octilinear_paths(c, q) };
            for path in paths {
                let segs: Vec<Segment> =
                    path.windows(2).map(|w| Segment::new(w[0], w[1])).collect();
                let got = ring(&grid, 0, &segs, reach);
                let out: rustc_hash::FxHashSet<NodeIdx> = got.tracks.iter().copied().collect();
                assert!(got.tracks.is_sorted() && out.len() == got.tracks.len());
                let near =
                    |s: Segment, r: Coord| segs.iter().any(|&t| segment_segment_dist_lt(s, t, r));
                for n in 0..u32::try_from(grid.len()).unwrap() {
                    let p = grid.pos(n);
                    let at = Segment::new(p, p);
                    assert_eq!(near(at, reach.via), got.vias.binary_search(&n).is_ok());
                    assert!(!out.contains(&n) || near(at, reach.track + 283));
                    for m in Dir8::ALL.iter().filter_map(|&d| grid.step(n, d)) {
                        let free = !out.contains(&n) && !out.contains(&m);
                        assert!(!(free && near(Segment::new(p, grid.pos(m)), reach.track)));
                    }
                }
            }
        }
    }
}
