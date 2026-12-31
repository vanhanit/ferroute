// SPDX-License-Identifier: AGPL-3.0-only
//! Gridless post-optimiser.
//!
//! The lattice router leaves short break-out dog-legs next to pads (pad centres are
//! usually off the lattice rows/columns) and follows lattice lines for the long run. This
//! pass works on the *emitted* copper: every maximal chain of same-net tracks between
//! anchors (junctions, vias, pads, width changes, touching existing copper) is greedily
//! shortcut by 1- or 2-segment octilinear connections between non-adjacent vertices; a
//! pad connection that wraps around its own pad (a dip next to the pad) is repaired by a
//! three-segment Z / mirror-Z whose 45° transition is sampled deterministically.
//!
//! A shortcut is accepted only when it is strictly better by
//! `(slivers, avoidable bends next to pads, pad wraps, bends, 90° bends, length)`
//! and *exactly* legal: pad entry axes (INV-ROUTE-2), no turn sharper than 90°
//! (INV-ROUTE-3), net-pair clearance, board edge, keep-outs and hole clearance against all
//! other copper including the other nets' new tracks, and no overlap with the net's own
//! other copper. Everything uses the exact integer predicates of `ferroute-geom`. A final
//! oracle run guards the whole pass: if the result is worse than the input in any
//! measured way, the input is returned unchanged.

use crate::access::{entry_dirs, octilinear_paths};
use ferroute_board::{Board, BoardEdit, LayerId, LayerSet, NetId, PadId, Track};
use ferroute_drc::electrical::{loops::Loops, reference::Exposure};
use ferroute_drc::quality::{ViaTrace, avoidable_pad_bend, is_sliver, polylines_jog, wrap_hit};
use ferroute_drc::{BucketGrid, CopperItem, DrcConfig, ItemRef, check, copper_items};
use ferroute_geom::{Coord, Hull, Point, Rect, orient};
use rustc_hash::FxHashMap;
use std::collections::{BTreeMap, BTreeSet};

/// Bucket size of the spatial indices.
const CELL: Coord = 4_000_000;
/// Long segments are queried piecewise so diagonals do not scan their whole bounding box.
const PIECE: Coord = 6_000_000;
const MAX_PASSES: usize = 4;
/// Longest window (in vertices) considered for one shortcut.
const MAX_WINDOW: usize = 96;

/// `(slivers, avoidable bends next to pads, bends, bends of 90° or more, rounded length in nm)`, compared lexicographically.
type Score = (u32, u32, u32, u32, u64);

pub(crate) fn unit(v: Point) -> (i64, i64) {
    (v.x.signum(), v.y.signum())
}

fn same_net(a: NetId, b: NetId) -> bool {
    a == b && a != NetId::NONE
}

/// Does copper `h` cover the point `p`?
pub(crate) fn covers(h: &Hull, p: Point) -> bool {
    h.clearance_violated(&Hull::disk(p, 0), 0)
}

/// Is `q` strictly inside the segment `a`–`b` (collinear, not an endpoint)?
pub(crate) fn on_interior(a: Point, b: Point, q: Point) -> bool {
    q != a && q != b && orient(a, b, q) == 0 && Rect::new(a, b).contains(q)
}

/// Score of the polyline `pts` (with its neighbours) of `ch`; lower is better.
pub(crate) fn score(
    base: &Board,
    ch: &Chain,
    prev: Option<Point>,
    pts: &[Point],
    next: Option<Point>,
    slivers: u32,
) -> Score {
    let mut ext: Vec<Point> = Vec::with_capacity(pts.len() + 2);
    ext.extend(prev);
    ext.extend_from_slice(pts);
    ext.extend(next);
    let (mut near, mut bends, mut right) = (0, 0, 0);
    for w in ext.windows(3) {
        let (u, v) = (unit(w[1] - w[0]), unit(w[2] - w[1]));
        if u != v {
            bends += 1;
            if u.0 * v.0 + u.1 * v.1 <= 0 {
                right += 1;
            }
            if avoidable_pad_bend(base, (ch.net, ch.layer, ch.template.width), (w[0], w[1], w[2])) {
                near += 1;
            }
        }
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let len = pts.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>().round() as u64;
    (slivers, near, bends, right, len)
}

/// Query rectangles covering the segment `a`–`b`, each inflated by `margin`.
fn pieces(a: Point, b: Point, margin: Coord) -> Vec<Rect> {
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    let n = ((a.dist(b) / PIECE as f64).ceil() as i64).max(1);
    let lerp = |t: i64| {
        let f = |p: Coord, q: Coord| {
            p + Coord::try_from(i128::from(q - p) * i128::from(t) / i128::from(n)).unwrap_or(0)
        };
        Point::new(f(a.x, b.x), f(a.y, b.y))
    };
    (0..n).map(|t| Rect::new(lerp(t), lerp(t + 1)).inflate(margin)).collect()
}

/// A track of the edit under optimisation.
pub(crate) struct Seg {
    pub(crate) a: Point,
    pub(crate) b: Point,
    pub(crate) width: Coord,
    pub(crate) net: NetId,
    pub(crate) layer: LayerId,
    pub(crate) alive: bool,
}

impl Seg {
    pub(crate) fn hull(&self) -> Hull {
        Hull::capsule(self.a, self.b, self.width / 2)
    }
}

/// Dynamic bucket index over the edit's tracks (they change while chains are rewritten).
#[derive(Default)]
pub(crate) struct Dynamic {
    pub(crate) segs: Vec<Seg>,
    pub(crate) cells: FxHashMap<(i64, i64), Vec<u32>>,
}

impl Dynamic {
    /// An index holding `tracks`; segment ids equal track indices.
    pub(crate) fn of(tracks: &[Track]) -> Self {
        let mut d = Self::default();
        for t in tracks {
            d.insert(Seg {
                a: t.start,
                b: t.end,
                width: t.width,
                net: t.net,
                layer: t.layer,
                alive: true,
            });
        }
        d
    }

    pub(crate) fn insert(&mut self, s: Seg) -> u32 {
        let id = u32::try_from(self.segs.len()).unwrap_or(u32::MAX);
        let r = s.hull().bbox();
        for cy in r.min.y.div_euclid(CELL)..=r.max.y.div_euclid(CELL) {
            for cx in r.min.x.div_euclid(CELL)..=r.max.x.div_euclid(CELL) {
                self.cells.entry((cx, cy)).or_default().push(id);
            }
        }
        self.segs.push(s);
        id
    }

    pub(crate) fn remove(&mut self, id: u32) {
        self.segs[id as usize].alive = false;
    }

    pub(crate) fn query(&self, r: Rect, out: &mut Vec<u32>) {
        for cy in r.min.y.div_euclid(CELL)..=r.max.y.div_euclid(CELL) {
            for cx in r.min.x.div_euclid(CELL)..=r.max.x.div_euclid(CELL) {
                for &id in self.cells.get(&(cx, cy)).into_iter().flatten() {
                    let s = &self.segs[id as usize];
                    if s.alive && s.hull().bbox().intersects(r) {
                        out.push(id);
                    }
                }
            }
        }
    }

    /// Ids of live segments near `a`–`b` (sorted, deduplicated).
    pub(crate) fn near(&self, a: Point, b: Point, margin: Coord) -> Vec<u32> {
        let mut v = Vec::new();
        for r in pieces(a, b, margin) {
            self.query(r, &mut v);
        }
        v.sort_unstable();
        v.dedup();
        v
    }
}

pub(crate) struct Hole {
    pub(crate) hull: Hull,
    pub(crate) net: NetId,
}

/// Static obstacles: everything of the board plus the edit's vias and arcs.
pub(crate) struct Statics<'a> {
    pub(crate) base: &'a Board,
    pub(crate) items: Vec<CopperItem>,
    pub(crate) boxes: Vec<Rect>,
    pub(crate) grid: BucketGrid,
    pub(crate) holes: Vec<Hole>,
    pub(crate) hole_boxes: Vec<Rect>,
    pub(crate) hole_grid: BucketGrid,
    pub(crate) pads_at: BTreeMap<Point, Vec<PadId>>,
    /// Vias (board and edit) by centre: net, layers, diameter.
    vias_at: BTreeMap<Point, Vec<(NetId, LayerSet, Coord)>>,
    pub(crate) reach: Coord,
    /// Stored copper-pour fills (other-net fills are obstacles).
    pub(crate) fills: Vec<ferroute_drc::zones::FillPoly<'a>>,
    /// Index of the first edit via among `items` / `holes`.
    via_item0: usize,
    via_hole0: usize,
    /// Edit via hidden from every query (see [`Statics::hide_via`]).
    hidden: Option<(u32, u32)>,
    /// Admit legs down to half a trace width (de-jog pass) instead of two widths.
    pub(crate) relaxed: bool,
    /// Refuse shortcuts that make a via of their chain jog (see [`Opts::via_lines`]).
    pub(crate) via_lines: bool,
    /// Reference gaps of fast nets: no shortcut may lengthen them.
    exposure: Option<Exposure<'a>>,
    loops: Option<Loops<'a>>,
}

/// The segment window being replaced and what is exempt from the same-net checks.
struct Window<'a> {
    net: NetId,
    layer: LayerId,
    vi: Point,
    vj: Point,
    /// Segments replaced by the candidate.
    replaced: &'a [u32],
    /// Neighbouring segments (touch each other at the window ends by construction).
    adjacent: [Option<u32>; 2],
}

/// A chain end on a via: its centre and diameter, and the other same-net traces there.
struct ViaEnd {
    at: Point,
    diameter: Coord,
    others: Vec<(LayerId, Coord, [Point; 2])>,
}

/// A maximal run of degree-2 vertices between anchors.
pub(crate) struct Chain {
    pub(crate) net: NetId,
    pub(crate) layer: LayerId,
    pub(crate) template: Track,
    pub(crate) pts: Vec<Point>,
    pub(crate) ids: Vec<u32>,
    pub(crate) orig: Vec<usize>,
    pub(crate) changed: bool,
}

impl Chain {
    /// Replaces the vertices `i..=j` by the polyline `cand`, keeping `dynamic` in sync.
    pub(crate) fn splice(&mut self, dynamic: &mut Dynamic, i: usize, j: usize, cand: Vec<Point>) {
        for &id in &self.ids[i..j] {
            dynamic.remove(id);
        }
        let new_ids: Vec<u32> = cand
            .windows(2)
            .map(|s| {
                dynamic.insert(Seg {
                    a: s[0],
                    b: s[1],
                    width: self.template.width,
                    net: self.net,
                    layer: self.layer,
                    alive: true,
                })
            })
            .collect();
        self.ids.splice(i..j, new_ids);
        self.pts.splice(i..=j, cand);
        self.changed = true;
    }
}

impl<'a> Statics<'a> {
    pub(crate) fn new(base: &'a Board, edit: &BoardEdit) -> Self {
        let mut items = copper_items(base);
        let via_item0 = items.len();
        let nv = base.vias.len();
        for (k, v) in edit.new_vias.iter().enumerate() {
            let hull = v.hull();
            items.push(CopperItem {
                item: ItemRef::Via(u32::try_from(nv + k).unwrap_or(u32::MAX)),
                bbox: hull.bbox(),
                hull,
                layers: v.layers,
                net: v.net,
                footprint: None,
                introduced: true,
            });
        }
        for a in &edit.new_arcs {
            for hull in a.hulls() {
                items.push(CopperItem {
                    item: ItemRef::Track(u32::MAX),
                    bbox: hull.bbox(),
                    hull,
                    layers: LayerSet::single(a.layer),
                    net: a.net,
                    footprint: None,
                    introduced: true,
                });
            }
        }
        let boxes: Vec<Rect> = items.iter().map(|i| i.bbox).collect();
        let grid = BucketGrid::new(&boxes, CELL);
        let mut holes = Vec::new();
        let mut pads_at: BTreeMap<Point, Vec<PadId>> = BTreeMap::new();
        for id in base.pad_ids() {
            let pad = base.pad(id);
            if let Some(d) = pad.drill {
                holes.push(Hole {
                    hull: Hull::disk(base.pad_position(id), d.diameter / 2),
                    net: pad.net,
                });
            }
            if !pad.layers.is_empty() && pad.net != NetId::NONE {
                pads_at.entry(base.pad_position(id)).or_default().push(id);
            }
        }
        let mut vias_at: BTreeMap<Point, Vec<(NetId, LayerSet, Coord)>> = BTreeMap::new();
        for v in base.vias.iter().chain(&edit.new_vias) {
            vias_at.entry(v.pos).or_default().push((v.net, v.layers, v.diameter));
        }
        for v in &base.vias {
            holes.push(Hole { hull: Hull::disk(v.pos, v.drill / 2), net: v.net });
        }
        let via_hole0 = holes.len();
        for v in &edit.new_vias {
            holes.push(Hole { hull: Hull::disk(v.pos, v.drill / 2), net: v.net });
        }
        let hole_boxes: Vec<Rect> = holes.iter().map(|h| h.hull.bbox()).collect();
        let hole_grid = BucketGrid::new(&hole_boxes, CELL);
        let reach =
            base.rules.max_clearance().max(base.rules.hole_clearance).max(base.max_own_clearance());
        let fills = ferroute_drc::zones::obstacle_fills(base);
        Self {
            base,
            items,
            boxes,
            grid,
            holes,
            hole_boxes,
            hole_grid,
            pads_at,
            vias_at,
            reach,
            fills,
            via_item0,
            via_hole0,
            hidden: None,
            relaxed: false,
            via_lines: true,
            exposure: Exposure::of(base),
            loops: Loops::with(base, edit),
        }
    }

    /// Does `cand` run farther without a reference plane than `old`, which it replaces, or
    /// farther from the return trace of its net than it saves in length?
    pub(crate) fn exposes(&self, ch: &Chain, old: &[Point], cand: &[Point]) -> bool {
        let opens = self.loops.as_ref().is_some_and(|l| {
            let cost = |pts: &[Point]| {
                let segs: Vec<(Point, Point)> = pts.windows(2).map(|w| (w[0], w[1])).collect();
                segs.iter().map(|s| s.0.dist(s.1)).sum::<f64>() + l.price(ch.net, &segs)
            };
            let apart = l.price(ch.net, &cand.windows(2).map(|w| (w[0], w[1])).collect::<Vec<_>>());
            apart > 0.0 && cost(cand) > cost(old) + 1.0
        });
        opens
            || self.exposure.as_ref().is_some_and(|x| {
                let bare = x.bare(ch.net, ch.layer, cand);
                bare > 0.0 && bare > x.bare(ch.net, ch.layer, old)
            })
    }

    /// Counts a slide must leave alone: slivers, near-pad bends, bends, right angles, pad
    /// wraps and via jogs with `cand` in place of the vertices `i..=j` of `ch`.
    pub(crate) fn defects(
        &self,
        dynamic: &Dynamic,
        ch: &Chain,
        i: usize,
        j: usize,
        cand: &[Point],
    ) -> [u32; 6] {
        let n = ch.pts.len() - 1;
        let prev = i.checked_sub(1).map(|k| ch.pts[k]);
        let next = (j < n).then(|| ch.pts[j + 1]);
        let sl = self.slivers(dynamic, ch, i, j, cand);
        let s = score(self.base, ch, prev, cand, next, sl);
        let ends = [ch.pts[0], ch.pts[n]];
        let wraps = self.wraps(ch, ends.map(|p| self.end_pad(ch, p)), i, j, cand);
        let vias = ends.map(|p| self.end_via(dynamic, ch, p));
        [s.0, s.1, s.2, s.3, wraps, Self::via_jogs(ch, &vias, i, j, cand)]
    }

    /// Hides edit via `k` from all queries: the same answers as a `Statics` built from an
    /// edit without that via (item order inside a query may differ; every consumer is
    /// order-independent).
    pub(crate) fn hide_via(&mut self, k: usize) {
        let id = |base: usize| u32::try_from(base + k).unwrap_or(u32::MAX);
        self.hidden = Some((id(self.via_item0), id(self.via_hole0)));
    }

    pub(crate) fn unhide(&mut self) {
        self.hidden = None;
    }

    /// Indices of static items whose box meets `r`.
    pub(crate) fn query_items(&self, r: Rect) -> Vec<u32> {
        let mut v = self.grid.query(r, &self.boxes);
        if let Some((item, _)) = self.hidden {
            v.retain(|&k| k != item);
        }
        v
    }

    /// Indices of holes whose box meets `r`.
    pub(crate) fn query_holes(&self, r: Rect) -> Vec<u32> {
        let mut v = self.hole_grid.query(r, &self.hole_boxes);
        if let Some((_, hole)) = self.hidden {
            v.retain(|&k| k != hole);
        }
        v
    }

    pub(crate) fn static_near(&self, a: Point, b: Point, margin: Coord) -> Vec<u32> {
        let mut v = Vec::new();
        for r in pieces(a, b, margin) {
            v.extend(self.query_items(r));
        }
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Is `p` a point the optimiser must keep (touched by existing same-net copper)?
    pub(crate) fn static_anchor(&self, net: NetId, layer: LayerId, p: Point) -> bool {
        if self.pads_at.get(&p).is_some_and(|ps| {
            ps.iter().any(|&id| {
                let pad = self.base.pad(id);
                pad.net == net && pad.layers.contains(layer)
            })
        }) {
            return true;
        }
        self.query_items(Rect::new(p, p).inflate(1)).into_iter().any(|k| {
            let it = &self.items[k as usize];
            same_net(it.net, net)
                && it.layers.contains(layer)
                && !matches!(it.item, ItemRef::Pad(_))
                && covers(&it.hull, p)
        })
    }

    /// Every pad centred on `p` (of this net, on this layer) accepts entry along `d`.
    fn entry_ok(&self, net: NetId, layer: LayerId, p: Point, d: (i64, i64)) -> bool {
        self.pads_at.get(&p).is_none_or(|ps| {
            ps.iter().all(|&id| {
                let pad = self.base.pad(id);
                pad.net != net
                    || !pad.layers.contains(layer)
                    || entry_dirs(self.base, id).contains(&d)
            })
        })
    }

    /// Vectors from `p` along same-net, same-layer tracks outside the replaced window.
    fn incident(&self, dynamic: &Dynamic, w: &Window<'_>, p: Point) -> Vec<Point> {
        let mut out = Vec::new();
        let at = Rect::new(p, p).inflate(1);
        for k in self.query_items(at) {
            let it = &self.items[k as usize];
            if matches!(it.item, ItemRef::Track(_))
                && same_net(it.net, w.net)
                && it.layers.contains(w.layer)
                && it.hull.pts.len() == 2
            {
                if it.hull.pts[0] == p {
                    out.push(it.hull.pts[1] - p);
                } else if it.hull.pts[1] == p {
                    out.push(it.hull.pts[0] - p);
                } else if on_interior(it.hull.pts[0], it.hull.pts[1], p) {
                    out.push(it.hull.pts[0] - p);
                    out.push(it.hull.pts[1] - p);
                }
            }
        }
        let mut ids = Vec::new();
        dynamic.query(at, &mut ids);
        for id in ids {
            let s = &dynamic.segs[id as usize];
            if s.layer != w.layer || !same_net(s.net, w.net) || w.replaced.contains(&id) {
                continue;
            }
            if s.a == p && s.b != p {
                out.push(s.b - p);
            } else if s.b == p && s.a != p {
                out.push(s.a - p);
            } else if on_interior(s.a, s.b, p) {
                out.push(s.a - p);
                out.push(s.b - p);
            }
        }
        out
    }

    /// Would a track `a`–`b` of `width` conflict with anything? With `only_same_net` just
    /// the same-net overlap rule is evaluated (used to vet the copper being replaced).
    fn scan(
        &self,
        dynamic: &Dynamic,
        w: &Window<'_>,
        (a, b): (Point, Point),
        width: Coord,
        only_same_net: bool,
    ) -> bool {
        let base = self.base;
        let hull = Hull::capsule(a, b, width / 2);
        let margin = width / 2 + self.reach + 1;
        let (net, layer) = (w.net, w.layer);
        // Same-net copper may be touched only where it covers a window end.
        let touches = |other: &Hull| {
            hull.clearance_violated(other, 1) && !covers(other, w.vi) && !covers(other, w.vj)
        };
        if !only_same_net {
            if !base.outline.admits(&hull, base.rules.edge_clearance) {
                return true;
            }
            if base
                .keepouts
                .iter()
                .any(|k| k.no_tracks && k.layers.contains(layer) && k.area.hull_violates(&hull, 0))
                || base.bars_track(net, layer, &hull)
            {
                return true;
            }
            if ferroute_drc::zones::conflicts(
                base,
                &self.fills,
                &hull,
                LayerSet::single(layer),
                net,
                0,
            ) {
                return true;
            }
            let hc = base.rules.hole_clearance;
            let mut hv = Vec::new();
            for r in pieces(a, b, width / 2 + hc + 1) {
                hv.extend(self.query_holes(r));
            }
            hv.sort_unstable();
            hv.dedup();
            if hv.iter().any(|&k| {
                let h = &self.holes[k as usize];
                !same_net(h.net, net) && hull.clearance_violated(&h.hull, hc)
            }) {
                return true;
            }
        }
        for k in self.static_near(a, b, margin) {
            let it = &self.items[k as usize];
            if !it.layers.contains(layer) {
                continue;
            }
            if same_net(it.net, net) {
                if touches(&it.hull) {
                    return true;
                }
            } else if !only_same_net
                && hull.clearance_violated(&it.hull, it.clearance_to(base, net))
            {
                return true;
            }
        }
        for id in dynamic.near(a, b, margin) {
            let s = &dynamic.segs[id as usize];
            if s.layer != layer {
                continue;
            }
            if same_net(s.net, net) {
                if !w.replaced.contains(&id)
                    && !w.adjacent.contains(&Some(id))
                    && touches(&s.hull())
                {
                    return true;
                }
            } else if !only_same_net
                && hull.clearance_violated(&s.hull(), base.clearance_between(net, s.net))
            {
                return true;
            }
        }
        false
    }

    /// May a new straight track of `net` run from the pad or via centred at `a` to `b`, where
    /// a via of its own will sit?
    pub(crate) fn stub_legal(
        &self,
        net: NetId,
        layer: LayerId,
        (a, b): (Point, Point),
        width: Coord,
    ) -> bool {
        let none = Dynamic::default();
        let win = Window { net, layer, vi: a, vj: b, replaced: &[], adjacent: [None, None] };
        self.entry_ok(net, layer, a, unit(b - a))
            && !self.incident(&none, &win, a).iter().any(|&o| (b - a).dot(o) > 0)
            && !self.scan(&none, &win, (a, b), width, false)
    }

    /// Can `cand` (a polyline from vertex `i` to vertex `j`) replace that part of `ch`?
    pub(crate) fn admissible(
        &self,
        dynamic: &Dynamic,
        ch: &Chain,
        i: usize,
        j: usize,
        cand: &[Point],
    ) -> bool {
        let n = ch.pts.len() - 1;
        let width = ch.template.width;
        // The window ends are the candidate's ends (`vj` may differ from `ch.pts[j]` when
        // the far end is a via being relocated).
        let last = cand.len() - 1;
        let (vi, vj) = (cand[0], cand[last]);
        if cand.len() == 3 {
            let w2 = i128::from(width) * i128::from(width);
            let min2 = u128::try_from(if self.relaxed { w2 / 4 } else { 4 * w2 }).unwrap_or(0);
            // A leg from a via centre whose copper stays inside the via's is no kink.
            let short =
                |c: Point, b: Point| (b - c).norm2() < min2 && !self.inside_via(ch, c, b, width);
            if short(cand[0], cand[1]) || short(cand[2], cand[1]) {
                return false;
            }
        }
        let (first, back) = (cand[1] - cand[0], cand[last - 1] - cand[last]);
        if !self.entry_ok(ch.net, ch.layer, vi, unit(first))
            || !self.entry_ok(ch.net, ch.layer, vj, unit(back))
        {
            return false;
        }
        let win = Window {
            net: ch.net,
            layer: ch.layer,
            vi,
            vj,
            replaced: &ch.ids[i..j],
            adjacent: [i.checked_sub(1).map(|k| ch.ids[k]), (j < n).then(|| ch.ids[j])],
        };
        // Same-net junction angles at both ends (no turn sharper than 90°).
        if self.incident(dynamic, &win, vi).iter().any(|&o| first.dot(o) > 0)
            || self.incident(dynamic, &win, vj).iter().any(|&o| back.dot(o) > 0)
        {
            return false;
        }
        if cand.windows(2).any(|s| self.scan(dynamic, &win, (s[0], s[1]), width, false)) {
            return false;
        }
        // The copper being replaced must not be what connects some other same-net item.
        !ch.pts[i..=j].windows(2).any(|s| self.scan(dynamic, &win, (s[0], s[1]), width, true))
    }

    /// Same-net sliver pairs between the polyline `pts` and other copper, ignoring the
    /// chain's own window `i..j` (which the polyline replaces).
    pub(crate) fn slivers(
        &self,
        dynamic: &Dynamic,
        ch: &Chain,
        i: usize,
        j: usize,
        pts: &[Point],
    ) -> u32 {
        let base = self.base;
        let clr = base.clearance_between(ch.net, ch.net);
        let margin = ch.template.width / 2 + clr + 1;
        let mut n = 0;
        for s in pts.windows(2) {
            let hull = Hull::capsule(s[0], s[1], ch.template.width / 2);
            for k in self.static_near(s[0], s[1], margin) {
                let it = &self.items[k as usize];
                if it.layers.contains(ch.layer)
                    && same_net(it.net, ch.net)
                    && is_sliver(&hull, &it.hull, clr)
                {
                    n += 1;
                }
            }
            for id in dynamic.near(s[0], s[1], margin) {
                let o = &dynamic.segs[id as usize];
                if o.layer == ch.layer
                    && same_net(o.net, ch.net)
                    && !ch.ids[i..j].contains(&id)
                    && is_sliver(&hull, &o.hull(), clr)
                {
                    n += 1;
                }
            }
        }
        n
    }

    /// The pad of `ch`'s net and layer centred on `p`, if any.
    pub(crate) fn end_pad(&self, ch: &Chain, p: Point) -> Option<PadId> {
        self.pads_at.get(&p)?.iter().copied().find(|&id| {
            let pad = self.base.pad(id);
            pad.net == ch.net && pad.layers.contains(ch.layer)
        })
    }

    /// The diameter of a same-net via of `ch`'s layer centred on `p`.
    pub(crate) fn via_diameter(&self, ch: &Chain, p: Point) -> Option<Coord> {
        self.vias_at.get(&p)?.iter().find_map(|&(net, layers, dia)| {
            (net == ch.net && layers.contains(ch.layer)).then_some(dia)
        })
    }

    /// Does a trace of `width` from the centre `c` of a via of `ch` to `b` stay inside that
    /// via's copper?
    fn inside_via(&self, ch: &Chain, c: Point, b: Point, width: Coord) -> bool {
        self.via_diameter(ch, c).is_some_and(|dia| {
            let r = u128::try_from(dia / 2 - width / 2).unwrap_or(0);
            (b - c).norm2() <= r * r
        })
    }

    /// The diameter of a same-net via of `ch`'s layer centred on `p`, with the other
    /// same-net traces ending there (each as `[far end, p]`, from the live segments).
    fn end_via(&self, dynamic: &Dynamic, ch: &Chain, p: Point) -> Option<ViaEnd> {
        let diameter = self.via_diameter(ch, p)?;
        let mut ids = Vec::new();
        dynamic.query(Rect::new(p, p), &mut ids);
        ids.sort_unstable();
        ids.dedup();
        let others = ids
            .into_iter()
            .filter(|id| !ch.ids.contains(id))
            .filter_map(|id| {
                let s = &dynamic.segs[id as usize];
                let far = if s.a == p {
                    s.b
                } else if s.b == p {
                    s.a
                } else {
                    return None;
                };
                (s.net == ch.net && far != p).then_some((s.layer, s.width, [far, p]))
            })
            .collect();
        Some(ViaEnd { at: p, diameter, others })
    }

    /// Number of the chain's via ends that jog ([`ferroute_drc::quality::polylines_jog`])
    /// when `cand` replaces the vertices `i..=j`.
    fn via_jogs(ch: &Chain, vias: &[Option<ViaEnd>; 2], i: usize, j: usize, cand: &[Point]) -> u32 {
        if vias.iter().all(Option::is_none) {
            return 0;
        }
        let mut full: Vec<Point> = Vec::with_capacity(ch.pts.len() + cand.len());
        full.extend_from_slice(&ch.pts[..i]);
        full.extend_from_slice(cand);
        full.extend_from_slice(&ch.pts[j + 1..]);
        let mut n = 0;
        for (k, v) in vias.iter().enumerate() {
            let Some(v) = v else { continue };
            if k == 0 {
                full.reverse();
            }
            let mut traces =
                vec![ViaTrace { layer: ch.layer, width: ch.template.width, pts: &full }];
            traces.extend(v.others.iter().map(|(layer, width, pts)| ViaTrace {
                layer: *layer,
                width: *width,
                pts,
            }));
            n += u32::from(polylines_jog(v.at, v.diameter, &traces));
            if k == 0 {
                full.reverse();
            }
        }
        n
    }

    /// Number of chain ends whose connection wraps around its pad (see
    /// [`ferroute_drc::quality::pad_wraps`]) when `cand` replaces the vertices `i..=j`.
    fn wraps(
        &self,
        ch: &Chain,
        ends: [Option<PadId>; 2],
        i: usize,
        j: usize,
        cand: &[Point],
    ) -> u32 {
        if ends == [None, None] {
            return 0;
        }
        let mut full: Vec<Point> = Vec::with_capacity(ch.pts.len() + cand.len());
        full.extend_from_slice(&ch.pts[..i]);
        full.extend_from_slice(cand);
        full.extend_from_slice(&ch.pts[j + 1..]);
        let mut n = 0;
        if let Some(pad) = ends[0] {
            n += u32::from(wrap_hit(self.base, pad, &full).is_some());
        }
        if let Some(pad) = ends[1] {
            full.reverse();
            n += u32::from(wrap_hit(self.base, pad, &full).is_some());
        }
        n
    }

    /// Greedy shortcutting of one chain. Returns `true` if anything changed.
    fn improve(&self, dynamic: &mut Dynamic, ch: &mut Chain) -> bool {
        let mut any = false;
        let ends = [self.end_pad(ch, ch.pts[0]), self.end_pad(ch, ch.pts[ch.pts.len() - 1])];
        // Other chains do not change while this one is improved.
        let vias = [
            self.end_via(dynamic, ch, ch.pts[0]),
            self.end_via(dynamic, ch, ch.pts[ch.pts.len() - 1]),
        ];
        // `(slivers, near-pad bends, pad wraps, bends, 90° bends, length)`.
        let key = |s: Score, wraps: u32| (s.0, s.1, wraps, s.2, s.3, s.4);
        for _ in 0..MAX_PASSES {
            let mut changed = false;
            let mut i = 0;
            while i + 2 < ch.pts.len() {
                let n = ch.pts.len() - 1;
                let prev = i.checked_sub(1).map(|k| ch.pts[k]);
                let mut chosen: Option<(usize, Vec<Point>)> = None;
                for j in (i + 2..=n.min(i + MAX_WINDOW)).rev() {
                    let (vi, vj) = (ch.pts[i], ch.pts[j]);
                    if vi == vj {
                        continue;
                    }
                    let next = (j < n).then(|| ch.pts[j + 1]);
                    let old = key(
                        score(
                            self.base,
                            ch,
                            prev,
                            &ch.pts[i..=j],
                            next,
                            self.slivers(dynamic, ch, i, j, &ch.pts[i..=j]),
                        ),
                        self.wraps(ch, ends, i, j, &ch.pts[i..=j]),
                    );
                    // A shortcut never makes a via of the chain jog (no bend saved there is
                    // worth it); removing a jog is left to via relocation.
                    let old_jogs = if self.via_lines {
                        Self::via_jogs(ch, &vias, i, j, &ch.pts[i..=j])
                    } else {
                        0
                    };
                    let mut best: Option<(_, Vec<Point>)> = None;
                    // `octilinear_paths` lists the diagonal-first dog-leg first; prefer the
                    // straight-first one on ties ("straight out of the pad, one 45°").
                    let mut cands = octilinear_paths(vi, vj);
                    cands.reverse();
                    let n2 = cands.len();
                    // Three-segment candidates (Z / mirror Z) only repair pad wraps: they must
                    // remove one without adding slivers, near-pad or 90° bends.
                    cands.extend(three_segment_paths(ch.template.width, &ch.pts[i..=j]));
                    for (ci, cand) in cands.into_iter().enumerate() {
                        // De-jog mode keeps the direction at chain ends that are not pad
                        // centres (a via or junction: a new bend there would be unscored).
                        if self.relaxed {
                            let last = cand.len() - 1;
                            let first_moved = i == 0
                                && ends[0].is_none()
                                && unit(cand[1] - cand[0]) != unit(ch.pts[1] - ch.pts[0]);
                            let last_moved = j == n
                                && ends[1].is_none()
                                && unit(cand[last] - cand[last - 1])
                                    != unit(ch.pts[n] - ch.pts[n - 1]);
                            if first_moved || last_moved {
                                continue;
                            }
                        }
                        // Slivers and wraps are expensive: bound the key from below first.
                        let s0 = score(self.base, ch, prev, &cand, next, 0);
                        if key(s0, 0) >= old {
                            continue;
                        }
                        let wraps = self.wraps(ch, ends, i, j, &cand);
                        if key(s0, wraps) >= old
                            || (self.via_lines && Self::via_jogs(ch, &vias, i, j, &cand) > old_jogs)
                        {
                            continue;
                        }
                        let sl = self.slivers(dynamic, ch, i, j, &cand);
                        let k = key((sl, s0.1, s0.2, s0.3, s0.4), wraps);
                        if k >= old
                            || (ci >= n2
                                && (k.2 >= old.2 || k.0 > old.0 || k.1 > old.1 || k.4 > old.4))
                            || best.as_ref().is_some_and(|b| k >= b.0)
                        {
                            continue;
                        }
                        if !self.exposes(ch, &ch.pts[i..=j], &cand)
                            && self.admissible(dynamic, ch, i, j, &cand)
                        {
                            best = Some((k, cand));
                        }
                    }
                    if let Some((_, cand)) = best {
                        chosen = Some((j, cand));
                        break;
                    }
                }
                if let Some((j, cand)) = chosen {
                    ch.splice(dynamic, i, j, cand);
                    changed = true;
                }
                i += 1;
            }
            any |= changed;
            if !changed {
                break;
            }
        }
        any
    }

    /// Extracts every optimisable chain of the edit's tracks, in a deterministic order.
    pub(crate) fn chains(&self, tracks: &[Track]) -> Vec<Chain> {
        self.chains_min(tracks, 2)
    }

    /// Like [`Self::chains`] but keeps chains of at least `min_segments` tracks.
    pub(crate) fn chains_min(&self, tracks: &[Track], min_segments: usize) -> Vec<Chain> {
        let mut groups: BTreeMap<(u32, u8), Vec<usize>> = BTreeMap::new();
        for (k, t) in tracks.iter().enumerate() {
            if t.net != NetId::NONE && t.start != t.end {
                groups.entry((t.net.0, t.layer.0)).or_default().push(k);
            }
        }
        let mut out = Vec::new();
        for ((net, layer), idxs) in groups {
            let (net, layer) = (NetId(net), LayerId(layer));
            let mut nodes: BTreeMap<Point, Vec<usize>> = BTreeMap::new();
            for &k in &idxs {
                nodes.entry(tracks[k].start).or_default().push(k);
                nodes.entry(tracks[k].end).or_default().push(k);
            }
            // Tracks with a foreign endpoint in their interior cannot be split safely.
            let mut frozen: BTreeSet<usize> = BTreeSet::new();
            for &k in &idxs {
                let (a, b) = (tracks[k].start, tracks[k].end);
                let bb = Rect::new(a, b);
                let lo = Point::new(bb.min.x, Coord::MIN);
                let hi = Point::new(bb.max.x, Coord::MAX);
                if nodes.range(lo..=hi).any(|(&q, _)| on_interior(a, b, q)) {
                    frozen.insert(k);
                    continue;
                }
                let hit = self.query_items(bb.inflate(1)).into_iter().any(|m| {
                    let it = &self.items[m as usize];
                    same_net(it.net, net)
                        && it.layers.contains(layer)
                        && matches!(it.item, ItemRef::Track(_))
                        && it.hull.pts.iter().any(|&q| on_interior(a, b, q))
                });
                if hit {
                    frozen.insert(k);
                }
            }
            let anchor: BTreeMap<Point, bool> = nodes
                .iter()
                .map(|(&p, inc)| {
                    let a = inc.len() != 2
                        || {
                            let (t0, t1) = (&tracks[inc[0]], &tracks[inc[1]]);
                            t0.width != t1.width || t0.locked != t1.locked || t0.origin != t1.origin
                        }
                        || frozen.contains(&inc[0])
                        || frozen.contains(&inc[1])
                        || self.static_anchor(net, layer, p);
                    (p, a)
                })
                .collect();
            let mut used: BTreeSet<usize> = BTreeSet::new();
            for (&p0, inc) in &nodes {
                if !anchor[&p0] {
                    continue;
                }
                for &k0 in inc {
                    if frozen.contains(&k0) || used.contains(&k0) {
                        continue;
                    }
                    let (mut pts, mut orig) = (vec![p0], Vec::new());
                    let (mut cur, mut k) = (p0, k0);
                    let complete = loop {
                        if !used.insert(k) {
                            break false;
                        }
                        orig.push(k);
                        let t = &tracks[k];
                        let nxt = if t.start == cur { t.end } else { t.start };
                        pts.push(nxt);
                        if anchor[&nxt] {
                            break true;
                        }
                        let inc2 = &nodes[&nxt];
                        k = if inc2[0] == k { inc2[1] } else { inc2[0] };
                        cur = nxt;
                    };
                    if !complete || orig.len() < min_segments {
                        continue;
                    }
                    if pts[0] > pts[pts.len() - 1] {
                        pts.reverse();
                        orig.reverse();
                    }
                    out.push(Chain {
                        net,
                        layer,
                        template: tracks[orig[0]].clone(),
                        ids: orig.iter().map(|&k| u32::try_from(k).unwrap_or(u32::MAX)).collect(),
                        pts,
                        orig,
                        changed: false,
                    });
                }
            }
        }
        out.sort_by_key(|c| {
            let (a, b) = (c.pts[0], c.pts[c.pts.len() - 1]);
            (c.net.0, c.layer.0, a.min(b), a.max(b), c.orig[0])
        });
        out
    }
}

/// The eight octilinear unit directions in counter-clockwise order.
const DIRS: [(i64, i64); 8] =
    [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];
/// Spacing of the sampled transition positions of a three-segment candidate.
const SAMPLE_STEP: i128 = 125_000;
const MAX_SAMPLES: i128 = 40;

fn cross2(a: (i128, i128), b: (i128, i128)) -> i128 {
    a.0 * b.1 - a.1 * b.0
}

fn wide(d: (i64, i64)) -> (i128, i128) {
    (i128::from(d.0), i128::from(d.1))
}

/// Shortest leg (in coordinate units along `d`) that satisfies the admissibility minimum
/// of `2 x width` of length.
fn min_leg(d: (i64, i64), width: Coord) -> i128 {
    let w = i128::from(width);
    if d.0 != 0 && d.1 != 0 { (w * 14_143 + 9_999) / 10_000 } else { 2 * w }
}

/// Deterministic sample of `lo..=hi`: `lo`, an ascending sweep, `hi`, the midpoint.
fn samples(lo: i128, hi: i128) -> Vec<i128> {
    let mut out = vec![lo];
    let step = SAMPLE_STEP.max((hi - lo) / MAX_SAMPLES);
    let mut v = lo + step;
    while v < hi {
        out.push(v);
        v += step;
    }
    out.push(hi);
    out.push(lo + (hi - lo) / 2);
    let mut seen = BTreeSet::new();
    out.retain(|v| seen.insert(*v));
    out
}

/// `lo..=hi` narrowed so that `a + b * t >= 0`.
fn narrow(lo: &mut i128, hi: &mut i128, a: i128, b: i128) {
    match b.signum() {
        0 => {
            if a < 0 {
                *hi = *lo - 1;
            }
        }
        1 => *lo = (*lo).max((-a + b - 1).div_euclid(b)),
        _ => *hi = (*hi).min(a.div_euclid(-b)),
    }
}

/// Octilinear three-segment replacements of the chain part `pts` (first and last vertex
/// are the window ends): "Z" (straight, one 45° transition, straight parallel to it) and
/// its mirror (diagonal, straight, diagonal), with the transition position sampled
/// deterministically. The first leg leaves along the old first leg (or 45° beside it) and
/// the last leg arrives along the old last leg (or 45° beside it); every turn is 45°.
fn three_segment_paths(width: Coord, pts: &[Point]) -> Vec<Vec<Point>> {
    let (vi, vj) = (pts[0], pts[pts.len() - 1]);
    let n = pts.len();
    let (fv, lv) = (pts[1] - vi, vj - pts[n - 2]);
    if !fv.is_octilinear() || !lv.is_octilinear() {
        return Vec::new();
    }
    let dir_idx = |v: Point| DIRS.iter().position(|&d| d == unit(v));
    let (Some(fi), Some(li)) = (dir_idx(fv), dir_idx(lv)) else { return Vec::new() };
    let dv = vj - vi;
    let dd = (i128::from(dv.x), i128::from(dv.y));
    let mut triples: Vec<[usize; 3]> = Vec::new();
    for a in [0usize, 1, 7] {
        for c in [0usize, 1, 7] {
            for b in [1usize, 7] {
                let (i1, i3) = ((fi + a) % 8, (li + c) % 8);
                let i2 = (i1 + b) % 8;
                if matches!((i3 + 8 - i2) % 8, 1 | 7) && !triples.contains(&[i1, i2, i3]) {
                    triples.push([i1, i2, i3]);
                }
            }
        }
    }
    let mut out = Vec::new();
    for [i1, i2, i3] in triples {
        let (d1, d2, d3) = (DIRS[i1], DIRS[i2], DIRS[i3]);
        let (w1, w2, w3) = (wide(d1), wide(d2), wide(d3));
        let at = |p: Point, k: i128, d: (i64, i64)| -> Option<Point> {
            Some(Point::new(
                i64::try_from(i128::from(p.x) + k * i128::from(d.0)).ok()?,
                i64::try_from(i128::from(p.y) + k * i128::from(d.1)).ok()?,
            ))
        };
        let (k1, k2, k3) = (min_leg(d1, width), min_leg(d2, width), min_leg(d3, width));
        if i1 == i3 {
            // Z: s along d1, t along d2, then the rest of the run along d1.
            let cd = cross2(w2, w1);
            let num = cross2(dd, w1);
            if num % cd != 0 || num / cd < k2 {
                continue;
            }
            let t = num / cd;
            let r = (dd.0 - t * w2.0, dd.1 - t * w2.1);
            let norm = w1.0 * w1.0 + w1.1 * w1.1;
            let dot = r.0 * w1.0 + r.1 * w1.1;
            if dot % norm != 0 {
                continue;
            }
            let total = dot / norm;
            if total < 2 * k1 {
                continue;
            }
            for s in samples(k1, total - k1) {
                if let Some((p1, p2)) = at(vi, s, d1).and_then(|p1| Some((p1, at(p1, t, d2)?))) {
                    out.push(vec![vi, p1, p2, vj]);
                }
            }
        } else {
            // d1 and d3 perpendicular: the diagonal leg length t is the free parameter.
            let det = cross2(w1, w3);
            let sg = det.signum();
            let ad = det.abs();
            let (mut lo, mut hi) = (k2, k2 + 2 * dd.0.abs().max(dd.1.abs()));
            // s * |det| = sg * (cross(D, d3) - t * cross(d2, d3)) >= k1 * |det|
            narrow(&mut lo, &mut hi, sg * cross2(dd, w3) - k1 * ad, -sg * cross2(w2, w3));
            // u * |det| = sg * (cross(d1, D) - t * cross(d1, d2)) >= k3 * |det|
            narrow(&mut lo, &mut hi, sg * cross2(w1, dd) - k3 * ad, -sg * cross2(w1, w2));
            if hi < lo {
                continue;
            }
            for t in samples(lo, hi) {
                let r = (dd.0 - t * w2.0, dd.1 - t * w2.1);
                let (sn, un) = (cross2(r, w3), cross2(w1, r));
                if sn % det != 0 || un % det != 0 {
                    continue;
                }
                let (s, u) = (sn / det, un / det);
                if s < k1 || u < k3 {
                    continue;
                }
                if let Some((p1, p2)) = at(vi, s, d1).and_then(|p1| Some((p1, at(p1, t, d2)?))) {
                    out.push(vec![vi, p1, p2, vj]);
                }
            }
        }
    }
    out
}

/// What a post-pass must not make worse on `base + edit`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PassQuality {
    pub introduced: usize,
    /// Acid traps (INV-ROUTE-3).
    pub acid: usize,
    pub missing: usize,
    /// Non-adjacent same-net copper closer than its width (INV-ROUTE-3); only counted by
    /// [`quality_with_overlaps`] (passes that accept per net), 0 otherwise.
    pub overlaps: usize,
}

impl PassQuality {
    /// `true` when any count grew from `before`.
    pub(crate) const fn worse_than(&self, before: &Self) -> bool {
        self.introduced > before.introduced
            || self.acid > before.acid
            || self.missing > before.missing
            || self.overlaps > before.overlaps
    }
}

/// The [`PassQuality`] of `base + edit` (self-overlaps not counted: the passes using it
/// accept or refuse a whole board, and one overlap would cost every other improvement).
pub(crate) fn quality(base: &Board, edit: &BoardEdit) -> PassQuality {
    quality_of(base, edit, false)
}

/// [`quality`] plus self-overlaps.
pub(crate) fn quality_with_overlaps(base: &Board, edit: &BoardEdit) -> PassQuality {
    quality_of(base, edit, true)
}

fn quality_of(base: &Board, edit: &BoardEdit, overlaps: bool) -> PassQuality {
    let mut after = base.clone();
    after.apply(edit);
    let rep = check(&after, &DrcConfig { courtyards: false, ..DrcConfig::default() });
    PassQuality {
        introduced: rep.introduced().count(),
        acid: ferroute_drc::quality::acute_angles(&after).len(),
        missing: rep.connectivity.connections_missing,
        overlaps: if overlaps { ferroute_drc::quality::self_overlaps(&after).len() } else { 0 },
    }
}

/// `base` with the edit's footprint moves applied (borrowed when there are none).
pub(crate) fn moved_board<'a>(base: &'a Board, edit: &BoardEdit) -> std::borrow::Cow<'a, Board> {
    if edit.moves.is_empty() {
        return std::borrow::Cow::Borrowed(base);
    }
    let mut b = base.clone();
    for m in &edit.moves {
        b.footprints[m.footprint.idx()].placement = m.to;
    }
    std::borrow::Cow::Owned(b)
}

/// The edit with every changed chain's tracks replaced by its current polyline.
pub(crate) fn rebuild(edit: &BoardEdit, chains: &[Chain]) -> BoardEdit {
    let mut drop = vec![false; edit.new_tracks.len()];
    let mut insert: BTreeMap<usize, Vec<Track>> = BTreeMap::new();
    for ch in chains.iter().filter(|c| c.changed) {
        for &k in &ch.orig {
            drop[k] = true;
        }
        let first = ch.orig.iter().copied().min().unwrap_or(0);
        insert.insert(
            first,
            ch.pts
                .windows(2)
                .map(|s| Track { start: s[0], end: s[1], ..ch.template.clone() })
                .collect(),
        );
    }
    let mut new_tracks = Vec::with_capacity(edit.new_tracks.len());
    for (k, t) in edit.new_tracks.iter().enumerate() {
        if let Some(v) = insert.remove(&k) {
            new_tracks.extend(v);
        }
        if !drop[k] {
            new_tracks.push(t.clone());
        }
    }
    BoardEdit { new_tracks, ..edit.clone() }
}

/// Straightens routed connections off-lattice. `base` is the board BEFORE `edit`
/// (pads, existing copper, rules, outline, keepouts). Returns an edit that differs only in
/// `new_tracks`; vias, moves and all `Origin::Existing` copper are untouched.
#[must_use]
pub fn straighten(base: &Board, edit: &BoardEdit) -> BoardEdit {
    straighten_with(base, edit, Opts { relaxed: false, via_lines: true })
}

/// Like [`straighten`] with short legs admitted (down to half a trace width), so S-jogs and
/// the small zig-zags the lattice leaves next to pads can be shortcut. A candidate is still
/// accepted only when it is strictly better by the usual score (so no bend is ever added).
#[must_use]
pub fn dejog(base: &Board, edit: &BoardEdit) -> BoardEdit {
    straighten_with(base, edit, Opts { relaxed: true, via_lines: true })
}

/// How [`straighten_with`] straightens.
#[derive(Copy, Clone, Debug)]
pub(crate) struct Opts {
    /// Short legs admitted ([`dejog`]).
    pub(crate) relaxed: bool,
    /// A shortcut never makes a via of its chain jog. Off while connections are still
    /// open: then the space a shortcut frees counts for more than a via in line (with it on,
    /// `bga_484_6l` completed 98.3 % instead of 99.7 %).
    pub(crate) via_lines: bool,
}

/// [`straighten`] or [`dejog`] with explicit options.
pub(crate) fn straighten_with(base: &Board, edit: &BoardEdit, opts: Opts) -> BoardEdit {
    let moved = moved_board(base, edit);
    let board = moved.as_ref();
    let mut st = Statics::new(board, edit);
    st.relaxed = opts.relaxed;
    st.via_lines = opts.via_lines;
    let mut dynamic = Dynamic::of(&edit.new_tracks);
    let mut chains = st.chains(&edit.new_tracks);
    for ch in &mut chains {
        st.improve(&mut dynamic, ch);
    }
    if !chains.iter().any(|c| c.changed) {
        return edit.clone();
    }
    accepted(base, edit, &mut chains, "straighten", quality)
}

/// Nets with more open connections in `base + new` than in `base + old`.
pub(crate) fn nets_losing(base: &Board, old: &BoardEdit, new: &BoardEdit) -> BTreeSet<NetId> {
    let open = |e: &BoardEdit| {
        let mut b = base.clone();
        b.apply(e);
        let mut count: BTreeMap<NetId, usize> = BTreeMap::new();
        for u in ferroute_drc::check(&b, &DrcConfig::default()).connectivity.unconnected {
            *count.entry(u.net).or_default() += 1;
        }
        count
    };
    let was = open(old);
    let more = |(n, c): (NetId, usize)| (c > was.get(&n).copied().unwrap_or(0)).then_some(n);
    open(new).into_iter().filter_map(more).collect()
}

/// Oracle runs [`accepted`] spends at most on finding the chains to put back.
const MAX_CHECKS: usize = 24;

/// Safety net of the passes that change chains: `edit` with the changed `chains`, but never
/// anything `measure` likes less than `edit`. Where all of them together are worse (a
/// shortcut can leave a pour of its own net that joined two parts of it), the changes are
/// tried in halves, those on nets that lost a connection last, so only the few that do harm
/// are put back.
pub(crate) fn accepted(
    base: &Board,
    edit: &BoardEdit,
    chains: &mut [Chain],
    pass: &str,
    measure: impl Fn(&Board, &BoardEdit) -> PassQuality,
) -> BoardEdit {
    let before = measure(base, edit);
    let all = rebuild(edit, chains);
    let after = measure(base, &all);
    if !after.worse_than(&before) {
        return all;
    }
    let lost = nets_losing(base, edit, &all);
    let changed = (0..chains.len()).filter(|&k| chains[k].changed);
    let (suspects, others): (Vec<usize>, Vec<usize>) =
        changed.partition(|&k| lost.contains(&chains[k].net));
    for c in chains.iter_mut() {
        c.changed = false;
    }
    let (mut best, mut kept, mut checks) = (edit.clone(), 0usize, 0usize);
    // Groups still to try, the next one last.
    let mut groups = vec![suspects, others];
    while let Some(group) = groups.pop() {
        if group.is_empty() || checks == MAX_CHECKS {
            continue;
        }
        for &k in &group {
            chains[k].changed = true;
        }
        let cand = rebuild(edit, chains);
        checks += 1;
        if !measure(base, &cand).worse_than(&before) {
            best = cand;
            kept += group.len();
            continue;
        }
        for &k in &group {
            chains[k].changed = false;
        }
        if group.len() > 1 {
            let (a, b) = group.split_at(group.len() / 2);
            groups.push(b.to_vec());
            groups.push(a.to_vec());
        }
    }
    tracing::debug!(?before, ?after, pass, kept, checks, "some changes made the result worse");
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use ferroute_board::builder::{BoardBuilder, mm};
    use ferroute_board::{LayerId, NetId, Origin, Track, Via};
    use ferroute_drc::{DrcConfig, check, quality::acute_angles};
    use ferroute_geom::{Point, Polygon};

    const W: i64 = 250_000;

    #[allow(clippy::cast_possible_truncation)]
    fn p(x: f64, y: f64) -> Point {
        Point::new((x * 1e6).round() as i64, (y * 1e6).round() as i64)
    }

    fn trk(net: NetId, layer: u8, pts: &[Point]) -> Vec<Track> {
        pts.windows(2)
            .map(|w| Track {
                start: w[0],
                end: w[1],
                width: W,
                layer: ferroute_board::LayerId(layer),
                net,
                locked: false,
                origin: Origin::Routed,
            })
            .collect()
    }

    fn existing(tracks: Vec<Track>) -> Vec<Track> {
        tracks.into_iter().map(|t| Track { origin: Origin::Existing, ..t }).collect()
    }

    /// R1 (rotated, pad 1 on its right) at pad A = (5, 5.13); R2 pad 1 = B = (20, 7.13).
    fn two_pad_board() -> (ferroute_board::Board, NetId, NetId, Point, Point) {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N");
        let m = b.net("M");
        b.smd2("R1", p(4.2, 5.13), 180.0, n, NetId::NONE);
        b.smd2("R2", p(20.8, 7.13), 0.0, n, NetId::NONE);
        (b.build(), n, m, p(5.0, 5.13), p(20.0, 7.13))
    }

    fn dog_leg_chain(a: Point, b: Point) -> Vec<Point> {
        vec![a, p(5.6, 5.13), p(5.87, 5.40), p(17.0, 5.40), p(18.73, 7.13), b]
    }

    /// Number of direction changes at vertices shared by exactly two same-net tracks.
    fn bends(tracks: &[Track]) -> usize {
        let mut n = 0;
        for (i, t) in tracks.iter().enumerate() {
            for u in &tracks[i + 1..] {
                if t.net != u.net || t.layer != u.layer {
                    continue;
                }
                let (pt, a, b) = if t.end == u.start {
                    (t.end, t.start, u.end)
                } else if t.end == u.end {
                    (t.end, t.start, u.start)
                } else if t.start == u.start {
                    (t.start, t.end, u.end)
                } else if t.start == u.end {
                    (t.start, t.end, u.start)
                } else {
                    continue;
                };
                let (d1, d2) = (a - pt, b - pt);
                if (d1.x.signum(), d1.y.signum()) != (-d2.x.signum(), -d2.y.signum()) {
                    n += 1;
                }
            }
        }
        n
    }

    fn assert_clean(base: &ferroute_board::Board, edit: &BoardEdit) {
        let mut after = base.clone();
        after.apply(edit);
        let rep = check(&after, &DrcConfig { courtyards: false, ..DrcConfig::default() });
        let intro: Vec<_> = rep.introduced().collect();
        assert!(intro.is_empty(), "introduced violations: {intro:#?}");
        assert_eq!(rep.connectivity.connections_missing, 0, "{:?}", rep.connectivity);
        assert!(acute_angles(&after).is_empty(), "acid traps");
    }

    fn length(tracks: &[Track]) -> f64 {
        tracks.iter().map(|t| t.start.dist(t.end)).sum()
    }

    #[test]
    fn dog_leg_next_to_pad_is_removed() {
        let (base, n, _m, a, b) = two_pad_board();
        let edit =
            BoardEdit { new_tracks: trk(n, 0, &dog_leg_chain(a, b)), ..BoardEdit::default() };
        assert_clean(&base, &edit);
        let out = straighten(&base, &edit);
        assert_clean(&base, &out);
        assert!(out.new_tracks.len() <= 3, "{:#?}", out.new_tracks);
        let first =
            out.new_tracks.iter().find(|t| t.start == a || t.end == a).expect("track at pad A");
        let other = if first.start == a { first.end } else { first.start };
        assert!(other.x > a.x && other.y == a.y, "leaves A along +x, got {other:?}");
        assert!(bends(&out.new_tracks) < bends(&edit.new_tracks));
        assert!(length(&out.new_tracks) <= length(&edit.new_tracks) + 1.0);
        assert!(out.new_tracks.iter().any(|t| t.start == b || t.end == b));
        assert_eq!(out.new_vias, edit.new_vias);
        assert!(out.moves.is_empty());
    }

    /// The detour of net N touches a pour that joins its third pad; straightened, N falls
    /// apart. Only N keeps its detour for that: the same detour of net M still goes.
    #[test]
    fn a_shortcut_off_the_nets_own_pour_does_not_cost_the_others() {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let (n, m) = (b.net("N"), b.net("M"));
        for (k, (net, y)) in [(n, 5.0), (m, 14.0)].into_iter().enumerate() {
            b.smd2(&format!("R{k}"), p(4.2, y), 180.0, net, NetId::NONE);
            b.smd2(&format!("C{k}"), p(20.8, y), 0.0, net, NetId::NONE);
        }
        b.smd2("R9", p(12.0, 8.0), 0.0, n, NetId::NONE);
        let mut base = b.build();
        let pour = Polygon::new(vec![p(10.0, 6.0), p(12.0, 6.0), p(12.0, 8.5), p(10.0, 8.5)]);
        base.zones.push(ferroute_board::Zone {
            outline: pour.clone(),
            fills: vec![ferroute_board::ZoneFill { layer: LayerId(0), polys: vec![pour] }],
            ..crate::policy_tests::zone(n, 0, 1, 1, false)
        });
        let detour =
            |y: f64| [(5.0, y), (8.0, y), (9.0, y + 1.0), (15.0, y + 1.0), (16.0, y), (20.0, y)];
        let mut new_tracks = Vec::new();
        for (net, y) in [(n, 5.0), (m, 14.0)] {
            new_tracks.extend(trk(net, 0, &detour(y).map(|(x, y)| p(x, y))));
        }
        let edit = BoardEdit { new_tracks, ..BoardEdit::default() };
        assert_clean(&base, &edit);
        let out = straighten(&base, &edit);
        assert_clean(&base, &out);
        let of = |net: NetId| out.new_tracks.iter().filter(|t| t.net == net).count();
        assert_eq!((of(n), of(m)), (5, 1), "{:#?}", out.new_tracks);
    }

    #[test]
    fn obstacle_on_the_straight_candidate_keeps_the_chain_valid() {
        let (mut base, n, m, a, b) = two_pad_board();
        // A short stub of another net sitting on the straight-first line y = 5.13.
        base.tracks.extend(existing(trk(m, 0, &[p(10.0, 3.0), p(10.0, 4.9)])));
        let edit =
            BoardEdit { new_tracks: trk(n, 0, &dog_leg_chain(a, b)), ..BoardEdit::default() };
        assert_clean(&base, &edit);
        let out = straighten(&base, &edit);
        assert_clean(&base, &out);
        assert!(bends(&out.new_tracks) <= bends(&edit.new_tracks));
        let obstacle = ferroute_geom::Hull::capsule(p(10.0, 3.0), p(10.0, 4.9), W / 2);
        let clr = base.rules.class_of(&base, n).clearance;
        for t in &out.new_tracks {
            assert!(!t.hull().clearance_violated(&obstacle, clr), "{t:?} too close");
        }
    }

    #[test]
    fn blocked_everywhere_leaves_chain_unchanged() {
        let (mut base, n, m, a, b) = two_pad_board();
        for x in [8.0, 11.0, 14.0] {
            base.tracks.extend(existing(trk(m, 0, &[p(x, 3.0), p(x, 4.9)])));
            base.tracks.extend(existing(trk(m, 0, &[p(x, 6.0), p(x, 8.0)])));
        }
        // Original run: stub, jog, long run on y = 5.4, then down at x = 17.
        let chain = vec![a, p(5.6, 5.13), p(5.87, 5.40), p(17.0, 5.40), p(17.0, 7.13), b];
        let edit = BoardEdit { new_tracks: trk(n, 0, &chain), ..BoardEdit::default() };
        assert_clean(&base, &edit);
        let out = straighten(&base, &edit);
        assert_clean(&base, &out);
        assert!(bends(&out.new_tracks) <= bends(&edit.new_tracks));
    }

    #[test]
    fn pad_entry_axes_are_respected() {
        let (base, n, _m, a, b) = two_pad_board();
        // A shortcut from A to (7, 7.13) would be a pure 45° diagonal leaving the pad.
        let chain =
            vec![a, p(5.6, 5.13), p(5.6, 6.53), p(6.2, 7.13), p(7.0, 7.13), p(15.0, 7.13), b];
        let edit = BoardEdit { new_tracks: trk(n, 0, &chain), ..BoardEdit::default() };
        assert_clean(&base, &edit);
        let out = straighten(&base, &edit);
        assert_clean(&base, &out);
        for pid in base.pad_ids() {
            let c = base.pad_position(pid);
            let dirs = crate::access::entry_dirs(&base, pid);
            for t in out.new_tracks.iter().filter(|t| t.start == c || t.end == c) {
                let o = if t.start == c { t.end } else { t.start } - c;
                assert!(
                    dirs.contains(&(o.x.signum(), o.y.signum())),
                    "{pid:?} entered along {o:?}"
                );
            }
        }
        assert!(bends(&out.new_tracks) < bends(&edit.new_tracks));
    }

    #[test]
    fn vias_junctions_and_other_nets_are_untouched() {
        let (base, n, m, a, b) = two_pad_board();
        let via = p(17.0, 5.40);
        let mut tracks = trk(n, 0, &[a, p(5.6, 5.13), p(5.87, 5.40), via]);
        tracks.extend(trk(n, 1, &[via, p(18.73, 7.13), b]));
        // T junction (degree 3) at (5.87, 5.40) with a stub up.
        tracks.extend(trk(n, 0, &[p(5.87, 5.40), p(5.87, 3.0)]));
        let other = trk(m, 1, &[p(8.0, 12.0), p(12.0, 12.0)]);
        tracks.extend(other.clone());
        let vias = vec![Via {
            pos: via,
            diameter: 600_000,
            drill: 300_000,
            kind: ferroute_board::ViaKind::Through,
            layers: base.all_layers(),
            net: n,
            locked: false,
            origin: Origin::Routed,
            rings: ferroute_board::Rings::Every,
        }];
        let edit = BoardEdit { new_tracks: tracks, new_vias: vias, ..BoardEdit::default() };
        let out = straighten(&base, &edit);
        assert_eq!(out.new_vias, edit.new_vias);
        for t in &other {
            assert!(out.new_tracks.contains(t), "other-net track changed");
        }
        let has_endpoint = |q: Point| out.new_tracks.iter().any(|t| t.start == q || t.end == q);
        assert!(has_endpoint(via) && has_endpoint(p(5.87, 5.40)), "anchor vertex vanished");
        assert!(out.new_tracks.contains(&trk(n, 0, &[p(5.87, 5.40), p(5.87, 3.0)])[0]));
        assert_eq!(out, straighten(&base, &edit), "deterministic");
    }

    /// A layer change that runs straight through its via stays straight: the one-bend
    /// shortcut arriving diagonally would save a bend but jog at the via.
    #[test]
    fn shortcuts_keep_a_via_straight_through() {
        let (base, n, _m, a, b) = two_pad_board();
        let via = p(17.0, 7.13);
        let mut tracks = trk(n, 0, &[a, p(13.0, 5.13), p(15.0, 7.13), via]);
        tracks.extend(trk(n, 1, &[via, b]));
        let vias = vec![Via {
            pos: via,
            diameter: 600_000,
            drill: 300_000,
            kind: ferroute_board::ViaKind::Through,
            layers: base.all_layers(),
            net: n,
            locked: false,
            origin: Origin::Routed,
            rings: ferroute_board::Rings::Every,
        }];
        let edit = BoardEdit { new_tracks: tracks, new_vias: vias, ..BoardEdit::default() };
        let jogs = |e: &BoardEdit| {
            let mut after = base.clone();
            after.apply(e);
            ferroute_drc::quality::via_jogs(&after).len()
        };
        assert_eq!(jogs(&edit), 0);
        let out = straighten(&base, &edit);
        assert_eq!(jogs(&out), 0, "{:?}", out.new_tracks);
        // While connections are still open, space comes first: the shortcut with one bend
        // fewer is taken even though it makes the via jog.
        let open = straighten_with(&base, &edit, Opts { relaxed: false, via_lines: false });
        assert_eq!(jogs(&open), 1, "{:?}", open.new_tracks);
        assert!(bends(&open.new_tracks) < bends(&out.new_tracks));
    }

    /// A via 0.1 mm off a pad's axis: the trace from the pad turns 90° just past the via.
    /// Running straight up the axis and stepping into the via centre removes the right
    /// angle; that step is shorter than the minimum leg but lies inside the via's copper.
    #[test]
    fn a_step_inside_the_via_replaces_a_right_angle() {
        let (base, n, _m, a, b) = two_pad_board();
        let via = p(19.9, 5.63);
        let via2 = p(16.9, 2.63);
        let mut tracks = trk(n, 0, &[b, p(20.0, 6.53), p(20.4, 6.13), via]);
        tracks.extend(trk(n, 1, &[via, via2]));
        tracks.extend(trk(n, 0, &[via2, p(14.4, 5.13), a]));
        let mk = |pos| Via {
            pos,
            diameter: 600_000,
            drill: 300_000,
            kind: ferroute_board::ViaKind::Through,
            layers: base.all_layers(),
            net: n,
            locked: false,
            origin: Origin::Routed,
            rings: ferroute_board::Rings::Every,
        };
        let edit = BoardEdit {
            new_tracks: tracks,
            new_vias: vec![mk(via), mk(via2)],
            ..BoardEdit::default()
        };
        let right = |e: &BoardEdit| {
            let mut after = base.clone();
            after.apply(e);
            ferroute_drc::quality::right_angles(&after).len()
        };
        assert_eq!(right(&edit), 1);
        let out = straighten(&base, &edit);
        assert_eq!(right(&out), 0, "{:?}", out.new_tracks);
        assert_eq!(quality(&base, &out), quality(&base, &edit));
    }

    #[test]
    fn deterministic_and_idempotent() {
        let (base, n, _m, a, b) = two_pad_board();
        let edit =
            BoardEdit { new_tracks: trk(n, 0, &dog_leg_chain(a, b)), ..BoardEdit::default() };
        let o1 = straighten(&base, &edit);
        assert_eq!(o1, straighten(&base, &edit));
        let o2 = straighten(&base, &o1);
        assert!(bends(&o2.new_tracks) <= bends(&o1.new_tracks));
        assert_clean(&base, &o2);
    }

    #[test]
    fn tracks_passing_through_an_anchor_count_as_incident_copper() {
        // Regression: a branch leaving the interior of a long track at 45° is an acid trap.
        let (mut base, n, _m, _a, _b) = two_pad_board();
        base.tracks.extend(existing(trk(n, 0, &[p(10.0, 12.0), p(25.0, 12.0)])));
        let at = p(20.0, 12.0);
        let edit =
            BoardEdit { new_tracks: trk(n, 0, &[at, p(20.0, 14.0)]), ..BoardEdit::default() };
        let st = Statics::new(&base, &edit);
        let dynamic = Dynamic::default();
        let win = Window {
            net: n,
            layer: LayerId(0),
            vi: at,
            vj: at,
            replaced: &[],
            adjacent: [None; 2],
        };
        let mut dirs = st.incident(&dynamic, &win, at);
        dirs.sort();
        assert_eq!(dirs, vec![p(-10.0, 0.0), p(5.0, 0.0)]);
    }

    #[test]
    fn round_pad_is_left_diagonally_instead_of_bending_at_its_edge() {
        let mut bb = BoardBuilder::new(mm(30), mm(20), 2);
        let n = bb.net("N");
        bb.header("J1", p(10.0, 10.0), 0.0, &[n, n]);
        let base = bb.build();
        // Pin 2 (round) at (10, 12.54): out horizontally, 45° bend at its edge, then on.
        let a = p(10.0, 12.54);
        let pts = [a, p(11.1, 12.54), p(12.1, 13.54), p(20.0, 13.54), p(22.0, 15.54)];
        let edit = BoardEdit { new_tracks: trk(n, 0, &pts), ..BoardEdit::default() };
        let mut before = base.clone();
        before.apply(&edit);
        assert_eq!(ferroute_drc::quality::near_pad_bends(&before).len(), 1);
        let out = straighten(&base, &edit);
        let mut after = base;
        after.apply(&out);
        assert!(ferroute_drc::quality::near_pad_bends(&after).is_empty());
        let rep = check(&after, &DrcConfig { courtyards: false, ..DrcConfig::default() });
        assert_eq!(rep.introduced().count(), 0);
    }

    /// R14 pattern: the route leaves pad 1 down, runs under the part's own pad 2 and climbs
    /// back across the pad's edge line next to it (a dip). The climb must move away from
    /// the pad (beyond its examined radius) so the connection no longer wraps.
    #[test]
    fn dip_under_own_pad_is_not_a_wrap() {
        let mut bb = BoardBuilder::new(mm(30), mm(20), 2);
        let n = bb.net("N");
        bb.smd2("R1", p(3.0, 5.625), 0.0, n, NetId::NONE);
        bb.smd2("R2", p(14.8, 6.0), 0.0, n, NetId::NONE);
        let base = bb.build();
        let (a, b) = (p(2.2, 5.625), p(14.0, 6.0));
        let pts = [a, p(2.2, 6.5), p(2.5, 6.8), p(4.0, 6.8), p(4.8, 6.0), b];
        let edit = BoardEdit { new_tracks: trk(n, 0, &pts), ..BoardEdit::default() };
        let mut before = base.clone();
        before.apply(&edit);
        // The report no longer counts this one, since it climbs beyond the examined radius. The
        // router is stricter ([`wrap_hit`]).
        assert!(ferroute_drc::quality::wrap_hit(&before, PadId(0), &pts).is_some());
        assert_clean(&base, &edit);
        let out = straighten(&base, &edit);
        assert_clean(&base, &out);
        let mut after = base;
        after.apply(&out);
        assert!(ferroute_drc::quality::pad_wraps(&after).is_empty());
        assert!(bends(&out.new_tracks) <= bends(&edit.new_tracks));
        // INV-ROUTE-2: the first leg leaves pad 1 along its axis (straight down).
        let first = out.new_tracks.iter().find(|t| t.start == a || t.end == a).expect("at pad");
        let other = if first.start == a { first.end } else { first.start };
        assert!(other.x == a.x && other.y > a.y, "{other:?}");
    }

    /// The LED-resistor zig-zag: out of the pad, a short 45° jog one way, a short run, then
    /// a longer 45° jog back the other way — S-jog legs shorter than two trace widths.
    #[test]
    fn dejog_removes_short_zig_zag_that_plain_straighten_keeps() {
        let mut b = BoardBuilder::new(mm(30), mm(20), 2);
        let n = b.net("N");
        b.smd2("R1", p(4.2, 5.13), 180.0, n, NetId::NONE);
        b.smd2("R2", p(20.8, 5.2475), 0.0, n, NetId::NONE);
        let base = b.build();
        let (a, e) = (p(5.0, 5.13), p(20.0, 5.2475));
        let pts = [a, p(5.6801, 5.13), p(5.7901, 5.02), p(6.0101, 5.02), p(6.2376, 5.2475), e];
        let edit = BoardEdit { new_tracks: trk(n, 0, &pts), ..BoardEdit::default() };
        assert_clean(&base, &edit);
        let mut before = base.clone();
        before.apply(&edit);
        let jogs0 = crate::topology::audit(&before);
        assert!(jogs0.self_overlaps >= 1, "{jogs0:?}");
        let plain = straighten(&base, &edit);
        let out = dejog(&base, &plain);
        assert_clean(&base, &out);
        let mut after = base.clone();
        after.apply(&out);
        // The unavoidable 0.12 mm offset stays as one 45° jog; the zig-zag detour is gone.
        let au = crate::topology::audit(&after);
        assert!(au.self_overlaps < jogs0.self_overlaps, "{au:?} {jogs0:?}");
        assert!(out.new_tracks.len() <= 3, "{:?}", out.new_tracks);
        assert!(length(&out.new_tracks) < length(&plain.new_tracks));
        assert!(bends(&out.new_tracks) < bends(&edit.new_tracks));
        assert_eq!(out, dejog(&base, &plain), "deterministic");
    }

    /// G3: the route runs past its target pad, hooks over it and enters from the far side.
    #[test]
    #[ignore = "hook repair not implemented yet (task #14); the fixture path itself is not yet acid-trap free"]
    fn overshoot_hook_at_the_target_pad_is_shortcut() {
        let mut bb = BoardBuilder::new(mm(30), mm(20), 2);
        let n = bb.net("N");
        bb.smd2("R1", p(4.2, 5.13), 180.0, n, NetId::NONE);
        bb.smd2("R2", p(20.8, 5.13), 0.0, n, NetId::NONE);
        let base = bb.build();
        let (a, e) = (p(5.0, 5.13), p(20.0, 5.13));
        // East along y = 2.5 past x = 20, back down-left at 45° and up into the pad.
        let pts = [a, p(5.6, 5.13), p(8.23, 2.5), p(22.0, 2.5), p(20.0, 4.5), e];
        let edit = BoardEdit { new_tracks: trk(n, 0, &pts), ..BoardEdit::default() };
        assert_clean(&base, &edit);
        let out = dejog(&base, &straighten(&base, &edit));
        assert_clean(&base, &out);
        assert!(
            length(&out.new_tracks) + 3_000_000.0 < length(&edit.new_tracks),
            "{:?}",
            out.new_tracks
                .iter()
                .map(|t| (t.start.x, t.start.y, t.end.x, t.end.y))
                .collect::<Vec<_>>()
        );
        // No point of the new route lies beyond the pad's far edge.
        assert!(out.new_tracks.iter().all(|t| t.start.x <= 20_500_000 && t.end.x <= 20_500_000));
    }

    #[test]
    fn three_segment_paths_are_octilinear_and_connect() {
        let pts = [p(0.0, 0.0), p(1.0, 0.0), p(2.0, 1.0), p(10.0, 1.0)];
        let cands = three_segment_paths(W, &pts);
        assert!(!cands.is_empty());
        for c in cands {
            assert_eq!((c[0], c[c.len() - 1]), (pts[0], pts[3]));
            assert!(c.windows(2).all(|w| (w[1] - w[0]).is_octilinear() && w[0] != w[1]), "{c:?}");
        }
    }
}
